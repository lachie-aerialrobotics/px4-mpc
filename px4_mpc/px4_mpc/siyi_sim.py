#!/usr/bin/env python3
"""SIYI A8 mini-like gimbal for the x500_siyi Gazebo model.

Behaves like the real SIYI with SBUS straight into the gimbal (independent of PX4):
  * the camera is held level in roll, its yaw follows the vehicle heading (centred), and its pitch
    is held against the horizon;
  * the pilot steers pitch as a rate: from the Herelink's gimbal wheel when herelink_rc runs
    (SBUS2 straight from the air unit, as on the real drone; /herelink/sbus2), otherwise from an
    RC channel (PX4 manual_control_setpoint aux1 by default, e.g. a QGC joystick axis); an
    optional second channel steers yaw;
  * stabilization runs on the vehicle's true attitude at 200 Hz (Gazebo odometry), driving stiff
    velocity-controlled joints, so the footage stays steady like the real gimbal's IMU loop.

  * like the real camera, it is reachable over the network (siyi_emulator.py): the SIYI SDK on
    UDP 37260 (attitude, gimbal speed / set angles / centre) and H.265 RTSP video at
    rtsp://<host>:8554/main.264, so software written for the real SIYI runs against the sim.

Topics: Gazebo /model/<model>/siyi_odom (in), /model/<model>/command/siyi_{yaw,roll,pitch} (out),
camera_topic + /image (in, for RTSP);
ROS /herelink/sbus2 and /fmu/out/manual_control_setpoint (in), /siyi/attitude (out, geometry_msgs/Vector3 in degrees,
SIYI convention: x = roll, y = pitch (negative = down), z = yaw relative to the vehicle).
"""
import math
import os
import threading
import time

import numpy as np

os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')
from gz.transport13 import Node as GzNode  # noqa: E402
from gz.msgs10.double_pb2 import Double  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.image_pb2 import Image as GzImage  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import Vector3  # noqa: E402
from std_msgs.msg import UInt16MultiArray  # noqa: E402
from px4_msgs.msg import ManualControlSetpoint  # noqa: E402

from px4_mpc.siyi_emulator import SiyiSdkServer, RtspH265Server  # noqa: E402

PITCH_MIN, PITCH_MAX = math.radians(-25), math.radians(90)  # A8 mini: 25 deg up .. 90 deg down
YAW_LIM = math.radians(160)
ROLL_LIM = math.radians(45)


def quat_to_R(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class SiyiSim(Node):
    def __init__(self):
        super().__init__('siyi_sim')
        p = self.declare_parameter
        self.model = p('model', 'x500_siyi_0').value
        self.pitch = math.radians(p('initial_pitch_deg', 70.0).value)  # positive = down
        self.yaw_offset = 0.0
        self.max_rate = math.radians(p('max_rate_deg', 60.0).value)
        self.deadband = p('deadband', 0.05).value
        self.pitch_channel = p('pitch_channel', 'aux1').value  # '' = no pitch steering
        self.yaw_channel = p('yaw_channel', '').value  # '' = yaw stays centred
        self.invert_pitch = p('invert_pitch', False).value
        # Herelink gimbal wheel: SBUS2 channel (1-based; 0 = off), spring-centred at 1024
        self.sbus_channel = p('sbus_pitch_channel', 1).value
        self.invert_sbus = p('invert_sbus_pitch', False).value
        self.sbus_t = None  # wall time of the last SBUS2 frame (it wins over aux1 while fresh)
        self.sbus_rate = 0.0
        camera_topic = p('camera_topic', '').value.rstrip('/')
        sdk_port = p('sdk_port', 37260).value
        rtsp_port = p('rtsp_port', 8554).value
        rtsp_path = p('rtsp_path', '/main.264').value
        # RTSP H.265 encoder: auto (NVIDIA NVENC via ffmpeg if it works, else x265), nvenc or x265
        encoder = p('encoder', 'auto').value

        self.lock = threading.Lock()
        self.pitch_rate = 0.0  # from RC
        self.yaw_rate = 0.0
        self.sdk_pitch_rate = 0.0  # from SDK gimbal speed
        self.sdk_yaw_rate = 0.0
        self.target = None  # (pitch, yaw_offset) from SDK set angles / centre
        self.rates = (0.0, 0.0)  # actual (pitch, yaw) rates [rad/s]
        self.last_t = None
        self.joints = (0.0, 0.0, 0.0)

        self.att_pub = self.create_publisher(Vector3, '/siyi/attitude', 10)
        self.create_subscription(ManualControlSetpoint, '/fmu/out/manual_control_setpoint',
                                 self.rc_cb, qos_profile_sensor_data)
        if self.sbus_channel:
            self.create_subscription(UInt16MultiArray, '/herelink/sbus2', self.sbus_cb, 10)
        self.create_timer(0.02, self.publish_attitude)

        self.gz = GzNode()
        base = f'/model/{self.model}/command/siyi_'
        self.pub = {k: self.gz.advertise(base + k, Double) for k in ('yaw', 'roll', 'pitch')}
        odom = f'/model/{self.model}/siyi_odom'
        if not self.gz.subscribe(Odometry, odom, self.odom_cb):
            self.get_logger().error(f'cannot subscribe to {odom}')
        self.sdk = SiyiSdkServer(self, port=sdk_port, logger=self.get_logger())
        self.rtsp = None
        if camera_topic:
            self.rtsp = RtspH265Server(1280, 720, 25, port=rtsp_port, path=rtsp_path, encoder=encoder,
                                       logger=self.get_logger())
            self.gz.subscribe(GzImage, camera_topic + '/image', self.image_cb)
        self.get_logger().info(
            f'SIYI SDK on UDP {sdk_port}' + (f', RTSP H.265 on rtsp://<host>:{rtsp_port}{rtsp_path}'
                                              if camera_topic else ' (no camera_topic: no RTSP)'))
        self.get_logger().info(
            f'SIYI gimbal sim on {self.model}: pitch {math.degrees(self.pitch):.0f} deg down, '
            f'pitch rate from ' + (f'Herelink SBUS2 ch{self.sbus_channel}, else ' if self.sbus_channel else '') + f'{self.pitch_channel or "nothing"}, yaw from {self.yaw_channel or "nothing (centred)"}')

    def _axis(self, msg, name):
        if not name:
            return 0.0
        v = getattr(msg, name, float('nan'))
        if not math.isfinite(v) or abs(v) < self.deadband:
            return 0.0
        return max(-1.0, min(1.0, v))

    def rc_cb(self, msg):
        if not msg.valid:
            with self.lock:
                self.pitch_rate = self.yaw_rate = 0.0
            return
        up = self._axis(msg, self.pitch_channel) * (-1 if self.invert_pitch else 1)
        with self.lock:
            self.pitch_rate = -up * self.max_rate  # stick up -> camera up (less down)
            self.yaw_rate = self._axis(msg, self.yaw_channel) * self.max_rate

    def sbus_cb(self, msg):
        if len(msg.data) < self.sbus_channel:
            return
        v = (msg.data[self.sbus_channel - 1] - 1024) / 660.0  # SBUS 364..1684 -> -1..1
        v = 0.0 if abs(v) < self.deadband else max(-1.0, min(1.0, v))
        up = v * (-1 if self.invert_sbus else 1)
        with self.lock:
            self.sbus_t = time.monotonic()
            self.sbus_rate = -up * self.max_rate

    def odom_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        q = msg.pose.orientation
        Rv = quat_to_R(q.w, q.x, q.y, q.z)
        with self.lock:
            dt = 0.0 if self.last_t is None else max(0.0, min(0.1, t - self.last_t))
            self.last_t = t
            p0, y0 = self.pitch, self.yaw_offset
            # RC sticks win over SDK speed; an SDK target (set angles / centre) slews at max rate
            if self.sbus_t is not None and time.monotonic() - self.sbus_t < 0.5:
                rc_pitch = self.sbus_rate  # Herelink wheel (SBUS into the gimbal)
            else:
                rc_pitch = self.pitch_rate
            pr = rc_pitch or self.sdk_pitch_rate
            yr = self.yaw_rate or self.sdk_yaw_rate
            if (rc_pitch or self.yaw_rate) and self.target is not None:
                self.target = None
            if self.target is not None and not (pr or yr):
                step = self.max_rate * dt
                tp, ty = self.target
                self.pitch += max(-step, min(step, tp - self.pitch))
                self.yaw_offset += max(-step, min(step, ty - self.yaw_offset))
            else:
                self.pitch += pr * dt
                self.yaw_offset += yr * dt
            self.pitch = min(PITCH_MAX, max(PITCH_MIN, self.pitch))
            self.yaw_offset = min(YAW_LIM, max(-YAW_LIM, self.yaw_offset))
            if dt > 0:
                self.rates = ((self.pitch - p0) / dt, (self.yaw_offset - y0) / dt)
            pitch, yaw_offset = self.pitch, self.yaw_offset

        # Target camera attitude in the world: level, heading = vehicle heading + offset, pitched down
        heading = math.atan2(Rv[1, 0], Rv[0, 0])
        R = Rv.T @ Rz(heading + yaw_offset) @ Ry(pitch)
        # Joint chain R = Rz(yaw) Rx(roll) Ry(pitch)
        roll_j = math.asin(max(-1.0, min(1.0, R[2, 1])))
        pitch_j = math.atan2(-R[2, 0], R[2, 2])
        yaw_j = math.atan2(-R[0, 1], R[1, 1])
        roll_j = max(-ROLL_LIM, min(ROLL_LIM, roll_j))
        for k, v in (('yaw', yaw_j), ('roll', roll_j), ('pitch', pitch_j)):
            m = Double()
            m.data = v
            self.pub[k].publish(m)
        with self.lock:
            self.joints = (yaw_j, roll_j, pitch_j)

    # --- SIYI SDK interface (siyi_emulator.SiyiSdkServer), SIYI convention ---
    def attitude(self):
        with self.lock:
            pr, yr = self.rates
            return (math.degrees(self.yaw_offset), -math.degrees(self.pitch), 0.0,
                    math.degrees(yr), -math.degrees(pr), 0.0)

    def speed(self, yaw, pitch):
        with self.lock:
            self.target = None
            self.sdk_pitch_rate = -pitch / 100.0 * self.max_rate  # + = up
            self.sdk_yaw_rate = -yaw / 100.0 * self.max_rate  # + = right (reported yaw + = left)

    def set_angles(self, yaw_deg, pitch_deg):
        with self.lock:
            self.sdk_pitch_rate = self.sdk_yaw_rate = 0.0
            self.target = (min(PITCH_MAX, max(PITCH_MIN, -math.radians(pitch_deg))),
                           min(YAW_LIM, max(-YAW_LIM, math.radians(yaw_deg))))

    def center(self):
        self.set_angles(0.0, 0.0)

    def image_cb(self, msg):
        if self.rtsp is not None and self.rtsp.active and msg.width == 1280 and msg.height == 720:
            self.rtsp.push(msg.data)

    def publish_attitude(self):
        with self.lock:
            pitch, yaw = self.pitch, self.yaw_offset
        self.att_pub.publish(Vector3(x=0.0, y=-math.degrees(pitch), z=math.degrees(yaw)))


def main(args=None):
    rclpy.init(args=args)
    node = SiyiSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
