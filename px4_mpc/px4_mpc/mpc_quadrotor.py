#!/usr/bin/env python
############################################################################
#
#   Copyright (C) 2023 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

from px4_mpc.models.multirotor_rate_model import MultirotorRateModel
from px4_mpc.controllers.multirotor_rate_mpc import MultirotorRateMPC
from px4_mpc.px4_params import read_px4_params
from px4_mpc.trajectories import Hover, Circle, StickCarrot, attitude_from_acceleration

__author__ = "Jaeyoung Lim"
__contact__ = "jalim@ethz.ch"

import time

import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.clock import Clock
from rcl_interfaces.msg import ParameterDescriptor, FloatingPointRange, SetParametersResult
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import VehicleStatus
from px4_msgs.msg import VehicleAttitude
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleRatesSetpoint
from px4_msgs.msg import HoverThrustEstimate
from px4_msgs.msg import VehicleLandDetected
from px4_msgs.msg import ManualControlSetpoint

from mpc_msgs.srv import SetPose

def yaw_from_quaternion(w, x, y, z):
    """Yaw (rotation about z, rad) of a (w, x, y, z) quaternion."""
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_rotation(yaw):
    """3x3 rotation matrix about z by yaw (rad)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quaternion_multiply(q1, q2):
    """Hamilton product q1 * q2 of (w, x, y, z) quaternions."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quaternion_to_rotation(q):
    """3x3 rotation matrix of a (w, x, y, z) quaternion (body -> world)."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def vector2PoseMsg(frame_id, position, attitude):
    pose_msg = PoseStamped()
    # msg.header.stamp = Clock().now().nanoseconds / 1000
    pose_msg.header.frame_id=frame_id
    pose_msg.pose.orientation.w = attitude[0]
    pose_msg.pose.orientation.x = attitude[1]
    pose_msg.pose.orientation.y = attitude[2]
    pose_msg.pose.orientation.z = attitude[3]
    pose_msg.pose.position.x = float(position[0])
    pose_msg.pose.position.y = float(position[1])
    pose_msg.pose.position.z = float(position[2])
    return pose_msg

class QuadrotorMPC(Node):
    # Extension points (see mpc_ground_target.py): model/controller classes, trajectory modes,
    # weight slider ranges, and the hooks extra_tunables / set_mpc_params / publish_extras.
    MODEL_CLASS = MultirotorRateModel
    MPC_CLASS = MultirotorRateMPC
    TRAJECTORIES = ('hover', 'circle', 'joystick')
    WEIGHT_RANGES = {  # (min, max); defaults from MPC_CLASS.DEFAULT_WEIGHTS
        'pos': (0.0, 100.0), 'vel': (0.0, 100.0), 'tilt': (0.0, 10.0), 'yaw': (0.0, 3200.0),
        'thrust': (0.1, 100.0), 'rate': (1.0, 5000.0), 'yaw_rate': (0.1, 200.0),
        'pos_terminal': (0.0, 3000.0), 'vel_terminal': (0.0, 1000.0),
    }

    def __init__(self):
        super().__init__('minimal_publisher')
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
            durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
            depth=1
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',  # PX4 >= 1.16 versions this topic
            self.vehicle_status_callback,
            qos_profile)

        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.vehicle_attitude_callback,
            qos_profile)
        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.vehicle_local_position_callback,
            qos_profile)

        self.hover_thrust_sub = self.create_subscription(
            HoverThrustEstimate,
            '/fmu/out/hover_thrust_estimate',
            self.hover_thrust_callback,
            qos_profile)
        self.land_detected_sub = self.create_subscription(
            VehicleLandDetected,
            '/fmu/out/vehicle_land_detected',
            self.land_detected_callback,
            qos_profile)

        # Sticks (from QGC: USB joystick or on-screen joysticks, via MAVLink MANUAL_CONTROL).
        self.manual_control_sub = self.create_subscription(
            ManualControlSetpoint,
            '/fmu/out/manual_control_setpoint',
            self.manual_control_callback,
            qos_profile)
        self.sticks = None          # (roll, pitch, yaw, throttle), [-1, 1]
        self.sticks_time = None     # node clock [s] when received
        self.throttle_centred = False

        self.set_pose_srv = self.create_service(SetPose, '/set_pose', self.add_set_pos_callback)
        # TF for RViz: map -> base_link (vehicle pose, ENU / FLU) and map -> base_follow (vehicle
        # position only, axes = map's): RViz's view targets base_follow, so it follows the
        # vehicle without turning with it.
        self.tf_broadcaster = TransformBroadcaster(self)

        self.publisher_offboard_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.publisher_rates_setpoint = self.create_publisher(VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', qos_profile)
        self.predicted_path_pub = self.create_publisher(Path, '/px4_mpc/predicted_path', 10)
        self.reference_pub = self.create_publisher(Marker, "/px4_mpc/reference", 10
        )
        # The reference over the MPC horizon, and the whole trajectory (one lap of a circle).
        self.reference_path_pub = self.create_publisher(Path, '/px4_mpc/reference_path', 10)
        self.trajectory_pub = self.create_publisher(Path, '/px4_mpc/trajectory', 10)
        self.loop_count = 0

        timer_period = 0.02  # seconds
        self.timer = self.create_timer(timer_period, self.cmdloop_callback)

        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        # Create Quadrotor and controller objects
        self.model = self.MODEL_CLASS()

        self.vehicle_attitude = np.array([1.0, 0.0, 0.0, 0.0])
        self.vehicle_local_position = np.array([0.0, 0.0, 0.0])
        self.vehicle_local_velocity = np.array([0.0, 0.0, 0.0])
        self.vehicle_local_acceleration = np.array([0.0, 0.0, 0.0])  # ENU, from PX4's EKF
        self.landed = True
        # Disturbance estimate: constant acceleration (ENU world, m/s^2) the model is missing.
        self.disturbance = np.zeros(3)
        self.last_thrust = None    # normalised thrust of the last command sent (model's view)
        self.last_tilt_rate = 0.0  # |commanded roll/pitch rate| of the last command [rad/s]
        self.last_update_time = None
        self.last_status_log = 0.0
        self.loop_times = []
        self.setpoint_position = np.array([0.0, 0.0, 3.0])
        self.setpoint_yaw = 0.0  # rad, ENU (0 = facing east, counter-clockwise positive)
        self.trajectory = None     # set by update_trajectory (from apply_tunables)

        # Tunables (reads PX4's limits over MAVLink first), then the controller.
        self.declare_tunables()
        self.mpc = self.MPC_CLASS(self.model)
        self.apply_tunables()

    # PX4 parameters that bound the MPC's tunables, and the values used if PX4 doesn't answer
    # (PX4's own defaults; hover thrust as measured on the SITL x500).
    PX4_LIMITS = {
        'MPC_THR_HOVER': 0.73, 'MPC_THR_MIN': 0.12, 'MPC_THR_MAX': 1.0,
        'MC_ROLLRATE_MAX': 220.0, 'MC_PITCHRATE_MAX': 220.0, 'MC_YAWRATE_MAX': 200.0,
        'MPC_VEL_MANUAL': 10.0,  # Position mode's horizontal speed at full stick
        'MPC_ACC_HOR_MAX': 5.0,  # Position mode's horizontal acceleration limit
    }

    def declare_tunables(self):
        """Declare every tunable as a ROS parameter with a range, so rqt_reconfigure shows sliders.

        Ranges come from PX4's parameters, read once over MAVLink at startup (descriptors can't
        change after declaration). Bounds and weights are applied to the running solver on change.
        """
        self.declare_parameter('mavlink_url', 'udpin:0.0.0.0:14540', ParameterDescriptor(
            description='MAVLink link to read PX4 parameters from at startup', read_only=True))
        self.declare_parameter('px4_param_timeout', 60.0, ParameterDescriptor(
            description='seconds to wait for PX4 at startup', read_only=True))
        url = self.get_parameter('mavlink_url').value
        timeout = float(self.get_parameter('px4_param_timeout').value)

        read = read_px4_params(list(self.PX4_LIMITS), url=url, timeout=timeout, logger=self.get_logger())
        px4 = {k: read.get(k, v) for k, v in self.PX4_LIMITS.items()}
        self.get_logger().info('PX4 limits ' + ', '.join(
            f'{k}={v:g}' + ('' if k in read else ' (default)') for k, v in px4.items()))
        thr_min, thr_max = px4['MPC_THR_MIN'], px4['MPC_THR_MAX']
        rate_max = np.radians(min(px4['MC_ROLLRATE_MAX'], px4['MC_PITCHRATE_MAX']))
        yaw_rate_max = np.radians(px4['MC_YAWRATE_MAX'])

        # name: (default, min, max, description)
        floats = {
            'max_rate': (self.model.max_rate, 0.05, rate_max,
                         'roll/pitch rate limit [rad/s]; max = PX4 MC_ROLL/PITCHRATE_MAX'),
            'max_yaw_rate': (1.0, 0.05, yaw_rate_max, 'yaw rate limit [rad/s]; max = PX4 MC_YAWRATE_MAX'),
            'thrust_min': (thr_min, thr_min, thr_max, 'normalised thrust lower bound; range = PX4 MPC_THR_MIN..MAX'),
            'thrust_max': (thr_max, thr_min, thr_max, 'normalised thrust upper bound; range = PX4 MPC_THR_MIN..MAX'),
            'hover_thrust': (px4['MPC_THR_HOVER'], thr_min, thr_max,
                             'hover thrust used until PX4\'s estimate is valid, or always if '
                             'use_hover_thrust_estimate is false; default = PX4 MPC_THR_HOVER'),
            'disturbance_time_constant': (1.0, 0.0, 5.0,
                                          'disturbance estimate low-pass [s]; 0 disables (d reset to 0)'),
            'disturbance_max': (3.0, 0.0, 9.81, 'clamp on each disturbance component [m/s^2]'),
            'disturbance_freeze_rate': (0.1, 0.0, 5.0,
                                        'hold the disturbance estimate while the commanded roll/pitch '
                                        'rate exceeds this [rad/s] (manoeuvres: the model\'s instant-'
                                        'rate assumption is wrong then); 5 = never hold'),
            'thrust_scale': (1.0, 0.5, 1.5, 'TESTING ONLY: scales the thrust actually sent (hidden mismatch)'),
            'circle_radius': (2.0, 0.2, 20.0, 'circle trajectory radius [m], about the marker'),
            'circle_speed': (1.0, 0.0, 5.0, 'circle trajectory speed [m/s]'),
            'joystick_max_speed': (2.0, 0.1, px4['MPC_VEL_MANUAL'],
                                   'joystick: horizontal speed at full stick [m/s]; max = PX4 '
                                   'MPC_VEL_MANUAL (Position mode)'),
            'joystick_max_climb': (1.0, 0.1, 5.0, 'joystick: climb/descent rate at full stick [m/s]'),
            'joystick_max_yaw_rate': (0.8, 0.05, yaw_rate_max, 'joystick: yaw rate at full stick [rad/s]'),
            'joystick_max_accel': (3.0, 0.0, 10.0,
                                   'joystick: reference acceleration limit [m/s^2] (with accel '
                                   'feedforward and braking from the vehicle on release); 0 = off'),
            'joystick_deadband': (0.1, 0.0, 0.5, 'joystick: stick deadband (fraction of full deflection)'),
            'joystick_leash': (2.0, 0.2, 20.0,
                               'joystick: max distance of the setpoint from the vehicle [m]'),
            'joystick_min_altitude': (0.5, 0.0, 20.0, 'joystick: setpoint altitude floor [m]'),
        }
        for k, (lo, hi) in self.WEIGHT_RANGES.items():
            floats['weight_' + k] = (self.MPC_CLASS.DEFAULT_WEIGHTS[k], lo, hi, f'cost weight: {k}')

        self.px4_limits = px4
        extra_floats, extra_others = self.extra_tunables()
        floats.update(extra_floats)
        for name, (default, lo, hi, desc) in floats.items():
            descriptor = ParameterDescriptor(description=desc, floating_point_range=[
                FloatingPointRange(from_value=float(lo), to_value=float(hi), step=0.0)])
            self.declare_parameter(name, float(np.clip(default, lo, hi)), descriptor)
        others = {
            'use_hover_thrust_estimate': (True, 'take the hover thrust from PX4\'s online estimator'),
            'trajectory': ('hover', 'hover: hold the marker; circle: horizontal circle about the marker; '
                                    'joystick: fly with the sticks (QGC joystick / virtual joysticks)'),
            'yaw_mode': ('fixed', 'fixed: the marker\'s yaw; tangent: face the direction of travel'),
            'circle_clockwise': (False, 'circle direction, seen from above'),
        }
        others.update(extra_others)
        for name, (default, desc) in others.items():
            self.declare_parameter(name, default, ParameterDescriptor(description=desc))

        self.tunables = {name: self.get_parameter(name).value for name in list(floats) + list(others)}
        self.hover_thrust = float(self.tunables['hover_thrust'])
        self.hover_thrust_estimate = None  # latest valid PX4 estimate
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.get_logger().info('tunables: ' + ', '.join(f'{k}={v:g}' if isinstance(v, float) else f'{k}={v}' for k, v in self.tunables.items()))

    def on_set_parameters(self, params):
        new = dict(self.tunables)
        for p in params:
            if p.name in ('mavlink_url', 'px4_param_timeout'):
                return SetParametersResult(successful=False, reason='read-only (startup only)')
            if p.name in new:
                new[p.name] = p.value
        if new['thrust_min'] >= new['thrust_max'] - 0.05:
            return SetParametersResult(successful=False, reason='thrust_min must be < thrust_max - 0.05')
        if new['trajectory'] not in self.TRAJECTORIES:
            return SetParametersResult(successful=False,
                                       reason='trajectory: one of ' + ', '.join(self.TRAJECTORIES))
        if new['yaw_mode'] not in ('fixed', 'tangent'):
            return SetParametersResult(successful=False, reason="yaw_mode: 'fixed' or 'tangent'")
        self.tunables = new
        self.apply_tunables()
        return SetParametersResult(successful=True)

    def apply_tunables(self):
        t = self.tunables
        self.mpc.set_input_bounds(t['thrust_min'], t['thrust_max'], t['max_rate'], t['max_yaw_rate'])
        self.mpc.set_weights({k[len('weight_'):]: v for k, v in t.items() if k.startswith('weight_')})
        self.use_hover_thrust_estimate = bool(t['use_hover_thrust_estimate'])
        self.disturbance_tau = float(t['disturbance_time_constant'])
        self.disturbance_max = float(t['disturbance_max'])
        self.thrust_scale = float(t['thrust_scale'])
        if self.use_hover_thrust_estimate and self.hover_thrust_estimate is not None:
            self.hover_thrust = self.hover_thrust_estimate
        else:
            self.hover_thrust = float(t['hover_thrust'])
        if self.disturbance_tau <= 0.0:
            self.disturbance[:] = 0.0
        self.update_trajectory()

    def update_trajectory(self, from_set_pose=False):
        """(Re)build the reference trajectory from the tunables and the marker.

        Called on any parameter change and on /set_pose. Changes apply immediately (no
        smoothing); a running circle continues from its current phase.
        """
        t = self.tunables
        now = self.get_clock().now().nanoseconds * 1e-9
        if t['trajectory'] == 'joystick':
            if type(self.trajectory) is StickCarrot:  # (not a subclass: another mode)
                if from_set_pose:  # dragging the marker moves the carrot there
                    self.trajectory.position = self.setpoint_position.copy()
                    self.trajectory.yaw = self.setpoint_yaw
                return
            # Start from where the reference is now, so switching modes doesn't jump.
            if self.trajectory is not None:
                ref = self.trajectory.sample(np.array([now]))
                start_p, start_yaw = ref['p'][0], float(ref['yaw'][0])
            else:
                start_p, start_yaw = self.setpoint_position, self.setpoint_yaw
            self.trajectory = StickCarrot(start_p, start_yaw, now)
            self.throttle_centred = False  # ignore throttle until it has been seen centred
            self.get_logger().info('joystick mode: throttle is ignored until the stick is centred')
        elif t['trajectory'] == 'circle':
            radius = float(t['circle_radius'])
            omega = float(t['circle_speed']) / radius * (-1.0 if t['circle_clockwise'] else 1.0)
            if isinstance(self.trajectory, Circle):
                # Keep going from the current point of the circle (new speed/radius/centre apply
                # immediately).
                theta0 = float(self.trajectory.phase(np.array([now]))[0])
            else:
                # Start at the point of the circle nearest the vehicle.
                rel = self.vehicle_local_position[:2] - self.setpoint_position[:2]
                theta0 = float(np.arctan2(rel[1], rel[0])) if np.linalg.norm(rel) > 0.05 else 0.0
            self.trajectory = Circle(self.setpoint_position, radius, omega, theta0, now,
                                     t['yaw_mode'], self.setpoint_yaw)
        else:
            self.trajectory = Hover(self.setpoint_position, self.setpoint_yaw)

    def vehicle_attitude_callback(self, msg):
        # PX4 attitude (world NED, body FRD) -> world ENU, body FLU, as (qw, qx, qy, qz).
        # Same conversion as px4_offboard's visualizer, so RViz shows the MPC and the vehicle
        # in the same frame. This is q_z(+90deg) * (qw, qx, -qy, -qz): only the world frame
        # rotates, the body frame (and so the rate commands below) is unchanged.
        q = msg.q
        q_enu = np.array([q[0] + q[3], q[1] + q[2], q[1] - q[2], q[0] - q[3]])
        self.vehicle_attitude[:] = q_enu / np.linalg.norm(q_enu)

    def vehicle_local_position_callback(self, msg):
        # PX4 local position NED -> ENU (x=east, y=north, z=up), matching RViz and the visualizer.
        self.vehicle_local_position[0] = msg.y
        self.vehicle_local_position[1] = msg.x
        self.vehicle_local_position[2] = -msg.z
        self.vehicle_local_velocity[0] = msg.vy
        self.vehicle_local_velocity[1] = msg.vx
        self.vehicle_local_velocity[2] = -msg.vz
        self.vehicle_local_acceleration[0] = msg.ay
        self.vehicle_local_acceleration[1] = msg.ax
        self.vehicle_local_acceleration[2] = -msg.az

    def hover_thrust_callback(self, msg):
        if msg.valid and 0.05 < msg.hover_thrust < 0.95:
            self.hover_thrust_estimate = float(msg.hover_thrust)
            if self.use_hover_thrust_estimate:
                self.hover_thrust = self.hover_thrust_estimate

    def manual_control_callback(self, msg):
        if msg.valid:
            self.sticks = (msg.roll, msg.pitch, msg.yaw, msg.throttle)
            self.sticks_time = self.get_clock().now().nanoseconds * 1e-9

    def current_sticks(self, now):
        """Latest sticks, or None if there are none or they are over 0.5 s old (= centred)."""
        if self.sticks is None or now - self.sticks_time > 0.5:
            return None
        roll, pitch, yaw, thr = self.sticks
        if not self.throttle_centred:
            # e.g. QGC's on-screen throttle can rest at the bottom, which would mean "descend".
            if abs(thr) < 0.15:
                self.throttle_centred = True
                self.get_logger().info('joystick: throttle centred, climb/descent enabled')
            else:
                thr = 0.0
        return (roll, pitch, yaw, thr)

    def land_detected_callback(self, msg):
        self.landed = bool(msg.landed or msg.maybe_landed or msg.ground_contact)

    def update_disturbance(self):
        """Offset-free MPC: low-pass the gap between the measured acceleration and the model's.

        The model says a = R(q) [0, 0, T g / T_hover] + g + d. With d = 0 and the thrust last
        sent, the residual a_measured - a_model is whatever the model is missing (thrust or mass
        error, wind, drag), and its low-passed value is the estimate of d. Only updated in
        flight under MPC control: on the ground the ground reaction would look like a huge d.
        """
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = None if self.last_update_time is None else now - self.last_update_time
        self.last_update_time = now

        if self.landed:
            self.disturbance[:] = 0.0
            return
        if (self.disturbance_tau <= 0.0 or self.last_thrust is None or dt is None
                or self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD or not 0.0 < dt < 0.5):
            return
        if self.last_tilt_rate > self.tunables['disturbance_freeze_rate']:
            return  # manoeuvring: the residual is mostly rate-tracking lag, not a disturbance

        R = quaternion_to_rotation(self.vehicle_attitude)
        thrust_accel = self.last_thrust * self.model.g / self.hover_thrust
        a_model = (R @ np.array([0.0, 0.0, thrust_accel]) + np.array([0.0, 0.0, -self.model.g])
                   + self.model_acceleration_extra())
        residual = self.vehicle_local_acceleration - a_model
        alpha = min(1.0, dt / self.disturbance_tau)
        self.disturbance += alpha * (residual - self.disturbance)
        np.clip(self.disturbance, -self.disturbance_max, self.disturbance_max, out=self.disturbance)

    def vehicle_status_callback(self, msg):
        # print("NAV_STATUS: ", msg.nav_state)
        # print("  - offboard status: ", VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        self.nav_state = msg.nav_state
    
    def publish_reference(self, pub, reference, yaw=0.0):
        """Setpoint marker for RViz: an arrow at the setpoint pointing along the setpoint yaw."""
        msg = Marker()
        msg.action = Marker.ADD
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()  # sim time (the test reads it)
        msg.ns = "arrow"
        msg.id = 1
        msg.type = Marker.ARROW
        msg.scale.x = 1.0   # arrow length
        msg.scale.y = 0.15  # shaft diameter
        msg.scale.z = 0.25  # head diameter
        msg.color.r = 1.0
        msg.color.g = 0.0
        msg.color.b = 0.0
        msg.color.a = 1.0
        msg.pose.position.x = reference[0]
        msg.pose.position.y = reference[1]
        msg.pose.position.z = reference[2]
        msg.pose.orientation.w = float(np.cos(yaw / 2.0))
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = float(np.sin(yaw / 2.0))

        pub.publish(msg)

    def publish_paths(self, ref):
        """Reference over the horizon (10 Hz) and the whole trajectory (every 0.5 s).

        Building Path messages costs ~0.6 ms each, which matters at 4x sim speed.
        """
        self.loop_count += 1
        stamp = self.get_clock().now().to_msg()
        if self.loop_count % 5 == 0:
            msg = Path()
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp
            msg.poses = [vector2PoseMsg('map', p, np.array([1.0, 0.0, 0.0, 0.0])) for p in ref['p']]
            self.reference_path_pub.publish(msg)

        if self.loop_count % 25 == 0:
            traj = Path()
            traj.header.frame_id = 'map'
            traj.header.stamp = stamp
            if isinstance(self.trajectory, Circle):
                th = np.linspace(0.0, 2.0 * np.pi, 73)
                pts = self.trajectory.center + self.trajectory.radius * np.stack(
                    [np.cos(th), np.sin(th), np.zeros_like(th)], axis=1)
                traj.poses = [vector2PoseMsg('map', p, np.array([1.0, 0.0, 0.0, 0.0])) for p in pts]
            self.trajectory_pub.publish(traj)

    def cmdloop_callback(self):
        t_wall = time.perf_counter()
        self.control_step()
        # Wall time per control step, for the status log: at sim speed S the budget is 20/S ms.
        self.loop_times.append(time.perf_counter() - t_wall)

    def control_step(self):
        # Publish offboard control modes
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        offboard_msg.position=False
        offboard_msg.velocity=False
        offboard_msg.acceleration=False
        offboard_msg.attitude = False
        offboard_msg.body_rate = True
        self.publisher_offboard_mode.publish(offboard_msg)

        # Reference over the horizon, from the trajectory, at the MPC's shooting nodes.
        now = self.get_clock().now().nanoseconds * 1e-9
        if isinstance(self.trajectory, StickCarrot) and self.landed:
            self.trajectory.t = now  # on the ground (e.g. taking off): hold, sticks/leash inactive
        elif isinstance(self.trajectory, StickCarrot):
            t = self.tunables
            cfg = {'max_speed': t['joystick_max_speed'], 'max_climb': t['joystick_max_climb'],
                   'max_yaw_rate': t['joystick_max_yaw_rate'], 'deadband': t['joystick_deadband'],
                   'max_accel': t['joystick_max_accel'],
                   'leash': t['joystick_leash'], 'min_altitude': t['joystick_min_altitude']}
            cfg = self.carrot_config(cfg)
            self.trajectory.update(now, self.current_sticks(now), cfg, self.vehicle_local_position,
                                   self.vehicle_local_velocity)
        N, dt = self.mpc.N, self.mpc.Tf / self.mpc.N
        ref = self.trajectory.sample(now + dt * np.arange(N + 1))

        # The MPC works in a frame at the reference's *current* point, rotated by its current yaw:
        # position error relative to ref p[0], velocity and attitude relative to heading yaw[0].
        # Rotating the world frame about z leaves gravity, and so the dynamics, unchanged, and the
        # MPC's outputs (thrust and body rates) are in the body frame, so they need no rotating
        # back. (For a fixed setpoint this is exactly the original setpoint-error formulation.)
        origin, yaw0 = ref['p'][0], ref['yaw'][0]
        R_ref = yaw_rotation(yaw0)  # MPC frame -> world (ENU)
        error_position = R_ref.T @ (self.vehicle_local_position - origin)
        velocity = R_ref.T @ self.vehicle_local_velocity
        half = yaw0 / 2.0
        q_ref_inv = np.array([np.cos(half), 0.0, 0.0, -np.sin(half)])
        attitude = quaternion_multiply(q_ref_inv, self.vehicle_attitude)
        if attitude[0] < 0.0:
            attitude = -attitude  # same rotation; keep qw >= 0 so the cost takes the short way round

        x0 = self.augment_state(np.concatenate([error_position, velocity, attitude])).reshape(-1, 1)

        # Model parameters: hover thrust, and the disturbance rotated into the MPC frame.
        self.update_disturbance()
        d_frame = R_ref.T @ self.disturbance

        # Stage references. Feedforward from the reference acceleration: the vehicle must produce
        # thrust acceleration f = a_ref + [0, 0, g] - d, which sets the reference attitude (body z
        # along f, at the reference heading) and the thrust term's reference (|f| minus the
        # equilibrium g - d_z the cost measures from). Body-rate reference: the yaw rate only.
        g = self.model.g
        p_rel = (ref['p'] - origin) @ R_ref           # rows: R_ref.T @ (p - origin)
        v_rel = ref['v'] @ R_ref
        f = ref['a'] @ R_ref + np.array([0.0, 0.0, g]) - d_frame
        q_ref = attitude_from_acceleration(f, ref['yaw'] - yaw0)
        if q_ref[0, 0] < 0.0:
            q_ref = -q_ref
        thrust_excess = np.linalg.norm(f, axis=1) - (g - d_frame[2])
        yref = np.zeros((N, 14))
        yref[:, 0:3] = p_rel[:N]
        yref[:, 3:6] = v_rel[:N]
        yref[:, 6:10] = q_ref[:N]
        yref[:, 10] = thrust_excess[:N]
        yref[:, 13] = ref['yaw_rate'][:N]
        yref_e = np.concatenate([p_rel[N], v_rel[N], q_ref[N]])
        self.set_mpc_params(ref, origin, R_ref, d_frame, yref, yref_e)

        u_pred, x_pred = self.solve_mpc(x0)
        self.publish_extras(x_pred, origin, R_ref)
        if self.loop_count % 2 == 0:  # 25 Hz
            self.publish_tf()

        if self.loop_count % 5 == 0:  # 10 Hz: building the Path costs ~0.6 ms
            predicted_path_msg = Path()
            for predicted_state in x_pred:
                # Predicted positions are in the MPC frame: rotate back to the world frame.
                position = R_ref @ predicted_state[0:3] + origin
                predicted_pose_msg = vector2PoseMsg('map', position, np.array([1.0, 0.0, 0.0, 0.0]))
                predicted_path_msg.header = predicted_pose_msg.header
                predicted_path_msg.poses.append(predicted_pose_msg)
            self.predicted_path_pub.publish(predicted_path_msg)
        self.publish_reference(self.reference_pub, origin, yaw0)
        self.publish_paths(ref)

        thrust_rates = u_pred[0, :]
        # The model's thrust is already PX4's normalised thrust; body z is up (FLU) in the model
        # and down (FRD) in PX4, hence the sign. thrust_scale is 1 except in mismatch tests.
        thrust_command = -float(np.clip(thrust_rates[0] * self.thrust_scale, 0.0, 1.0))

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_status_log >= 2.0:
            self.last_status_log = now
            d = self.disturbance
            lt = np.array(self.loop_times) * 1e3 if self.loop_times else np.zeros(1)
            self.loop_times = []
            self.get_logger().info(
                f'T_hover {self.hover_thrust:.3f}  T {thrust_rates[0]:.3f}  '
                f'd_ENU [{d[0]:+.3f} {d[1]:+.3f} {d[2]:+.3f}] m/s^2  '
                f'loop {lt.mean():.2f} ms (max {lt.max():.1f}, n {len(lt)})')

        if self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.last_thrust = float(thrust_rates[0])
            self.last_tilt_rate = float(np.hypot(thrust_rates[1], thrust_rates[2]))
            setpoint_msg = VehicleRatesSetpoint()
            setpoint_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
            setpoint_msg.roll = float(thrust_rates[1])
            setpoint_msg.pitch = float(-thrust_rates[2])
            setpoint_msg.yaw = float(-thrust_rates[3])
            setpoint_msg.thrust_body[0] = 0.0
            setpoint_msg.thrust_body[1] = 0.0
            setpoint_msg.thrust_body[2] = float(thrust_command)
            self.publisher_rates_setpoint.publish(setpoint_msg)

    # --- Hooks for subclasses ------------------------------------------------------------------
    def extra_tunables(self):
        """(floats, others) to declare besides the base tunables; same formats as in
        declare_tunables. Called before the controller exists."""
        return {}, {}

    def carrot_config(self, cfg):
        """The stick reference's settings (a subclass's trajectory may need more)."""
        return cfg

    def model_acceleration_extra(self):
        """Acceleration terms a subclass's model has beyond thrust and gravity (e.g. drag), so
        the disturbance estimate only picks up what that model is missing."""
        return np.zeros(3)

    def solve_mpc(self, x0):
        """(u_pred, x_pred) for initial state x0; a subclass may guard it."""
        return self.mpc.solve(x0)

    def augment_state(self, x0):
        """The solver's initial state from the base 10 ([position error, velocity, attitude] in
        the MPC frame); a model with more states appends them here."""
        return x0

    def set_mpc_params(self, ref, origin, R_ref, d_frame, yref, yref_e):
        """Set the solver's stage parameters (ref: the sampled trajectory; origin, R_ref: the MPC
        frame in the world)."""
        self.mpc.set_stage_params(self.hover_thrust, d_frame, yref, yref_e)

    def publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        p, q = self.vehicle_local_position, self.vehicle_attitude
        tfs = []
        for child, rot in (('base_link', q), ('base_follow', (1.0, 0.0, 0.0, 0.0))):
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'map'
            t.child_frame_id = child
            t.transform.translation.x = float(p[0])
            t.transform.translation.y = float(p[1])
            t.transform.translation.z = float(p[2])
            t.transform.rotation.w = float(rot[0])
            t.transform.rotation.x = float(rot[1])
            t.transform.rotation.y = float(rot[2])
            t.transform.rotation.z = float(rot[3])
            tfs.append(t)
        self.tf_broadcaster.sendTransform(tfs)

    def publish_extras(self, x_pred, origin, R_ref):
        """Extra visualisation after each solve (x_pred in the MPC frame)."""

    def add_set_pos_callback(self, request, response):
        self.setpoint_position[0] = request.pose.position.x
        self.setpoint_position[1] = request.pose.position.y
        self.setpoint_position[2] = request.pose.position.z
        # Only the yaw of the requested orientation is used (roll/pitch are not controllable
        # independently of position on a quadrotor). An all-zero quaternion means yaw 0.
        o = request.pose.orientation
        if o.w == 0.0 and o.x == 0.0 and o.y == 0.0 and o.z == 0.0:
            self.setpoint_yaw = 0.0
        else:
            self.setpoint_yaw = float(yaw_from_quaternion(o.w, o.x, o.y, o.z))
        self.update_trajectory(from_set_pose=True)

        return response

def main(args=None):
    rclpy.init(args=args)

    quadrotor_mpc = QuadrotorMPC()

    rclpy.spin(quadrotor_mpc)

    quadrotor_mpc.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
