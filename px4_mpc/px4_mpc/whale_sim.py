#!/usr/bin/env python
"""Simulated whale detections: moving ellipses on the ground (z = 0), seen through the drone's
camera, published as a ground-plane mask.

Stands in for the real pipeline (camera -> whale segmentation -> masks projected onto the
ground). The output carries no identities or tracking: just which ground cells the camera sees
and which of them are whale, so the consumer (whale_tracker.BlobTracker) does its own
association between frames, as it must with the real detector.

Whales: ellipses 2 m x 5 m (the exposed back of a humpback) times a random scale of 1..2,
aligned with their direction of travel. Speed and turn rate wander randomly (Ornstein-
Uhlenbeck processes: speed around speed_mean, clipped to speed_min..speed_max <= 5 m/s), and
whales that stray beyond arena_radius of the origin turn back towards it.
scenario 'pass' (for tests): one whale of scale 1.4 from (pass_x, pass_y), heading east at
pass_speed, straight, once the vehicle is above pass_start_altitude (so tests are repeatable).
scenario 'wander': as 'pass', then after wander_delay s of motion it wanders, harder than the
default (speed mean 2.5 m/s, turn sigma 0.1 rad/s, tau 8 s).

Camera: pinhole, optical axis along the body line (line_angle_deg below the body x axis, as in
the ground-target MPC), horizontal field of view camera_hfov_deg, aspect camera_aspect
(width / height). Only ground cells inside the image and within camera_max_range are seen.

Gazebo (gz_whales.py, parameter gazebo, default on): the whales are also shown in Gazebo as grey
ellipsoids (the sea world, PX4_GZ_WORLD=sea, gives them a water surface). The whales then live in
the Gazebo world frame, and with the vehicle's true pose from Gazebo the masks are projected the
way the real system's would be: the true camera sees the true whales, and the mask is placed with
the EKF's pose, so GPS / height-estimate error shows up as the whale being offset (and drifting)
in the 'map' frame, as it will with the real camera. Without Gazebo (or before its pose arrives)
the EKF pose is taken as the truth, as before. Truth outputs (markers, /whale_sim/truth) are
shifted into the 'map' frame the same way, so they overlay the masks and the tests compare like
with like. Attitude-estimate error is ignored.

Topics (frame 'map', ENU):
  /whale/ground_mask  nav_msgs/OccupancyGrid  -1 unseen, 0 seen (water), 100 whale. Covers the
                                              camera footprint's bounding box.
  /whale_sim/markers  MarkerArray             true whale outlines (faint) and the footprint
  /whale_sim/truth    geometry_msgs/PoseArray true whale centres and headings (for tests)
"""

import array
import collections
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import Point, Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition

from px4_mpc.mpc_quadrotor import quaternion_to_rotation
from px4_mpc.gz_whales import GzWhales


class Whale:
    BASE_WIDTH, BASE_LENGTH = 2.0, 5.0

    def __init__(self, x, y, heading, speed, scale, rng, fixed=False):
        self.p = np.array([x, y], dtype=float)
        self.heading = float(heading)
        self.speed = float(speed)
        self.turn_rate = 0.0
        self.width = self.BASE_WIDTH * scale
        self.length = self.BASE_LENGTH * scale
        self.rng = rng
        self.fixed = fixed  # constant speed and heading

    def step(self, dt, cfg):
        if not self.fixed:
            # Ornstein-Uhlenbeck: x += (mean - x) dt / tau + sigma sqrt(2 dt / tau) N(0, 1)
            tau_v, tau_w = cfg['speed_tau'], cfg['turn_tau']
            self.speed += ((cfg['speed_mean'] - self.speed) * dt / tau_v
                           + cfg['speed_sigma'] * math.sqrt(2 * dt / tau_v) * self.rng.normal())
            self.speed = min(max(self.speed, cfg['speed_min']), cfg['speed_max'])
            w_mean = 0.0
            r = np.linalg.norm(self.p)
            if r > cfg['arena_radius']:  # turn back towards the origin
                home = math.atan2(-self.p[1], -self.p[0])
                err = math.atan2(math.sin(home - self.heading), math.cos(home - self.heading))
                w_mean = 0.1 * math.copysign(min(abs(err), 1.0), err)
            self.turn_rate += ((w_mean - self.turn_rate) * dt / tau_w
                               + cfg['turn_sigma'] * math.sqrt(2 * dt / tau_w) * self.rng.normal())
            self.heading += self.turn_rate * dt
        self.p += self.speed * dt * np.array([math.cos(self.heading), math.sin(self.heading)])

    def contains(self, x, y):
        """Boolean mask: points (arrays) inside the ellipse."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        dx, dy = x - self.p[0], y - self.p[1]
        u, v = c * dx + s * dy, -s * dx + c * dy
        return (u / (0.5 * self.length)) ** 2 + (v / (0.5 * self.width)) ** 2 <= 1.0

    def outline(self, n=48):
        th = np.linspace(0.0, 2 * np.pi, n + 1)
        c, s = math.cos(self.heading), math.sin(self.heading)
        u, v = 0.5 * self.length * np.cos(th), 0.5 * self.width * np.sin(th)
        return np.stack([self.p[0] + c * u - s * v, self.p[1] + s * u + c * v], axis=1)


class Camera:
    """Pinhole camera looking along the body line; ground footprint and visibility test."""

    def __init__(self, hfov_deg, aspect, angle_deg, max_range):
        self.tan_h = math.tan(math.radians(hfov_deg) / 2.0)
        self.tan_v = self.tan_h / aspect
        a = math.radians(angle_deg)
        self.axis_b = np.array([math.cos(a), 0.0, -math.sin(a)])  # FLU body
        self.right_b = np.array([0.0, -1.0, 0.0])
        self.up_b = np.array([math.sin(a), 0.0, math.cos(a)])
        self.max_range = max_range

    def frame(self, q):
        R = quaternion_to_rotation(q)
        return R @ self.axis_b, R @ self.right_b, R @ self.up_b

    def footprint(self, p, q, n=8):
        """Ground points (k, 2) where the image border's rays end (at the ground, or max_range
        along the ray if they miss it)."""
        d, r, u = self.frame(q)
        s = np.linspace(-1.0, 1.0, n)
        one = np.ones(n)
        border = np.concatenate([np.stack([s, -one], 1), np.stack([one, s], 1),
                                 np.stack([s[::-1], one], 1), np.stack([-one, s[::-1]], 1)])
        pts = []
        for x, y in border:
            ray = d + x * self.tan_h * r + y * self.tan_v * u
            ray /= np.linalg.norm(ray)
            t = -p[2] / ray[2] if ray[2] < -1e-3 else np.inf
            t = min(t, self.max_range)
            pts.append((p + t * ray)[:2])
        return np.array(pts)

    def sees(self, p, q, x, y):
        """Boolean mask: ground points (arrays) inside the image and within max_range."""
        d, r, u = self.frame(q)
        vx, vy, vz = x - p[0], y - p[1], -p[2]
        zc = vx * d[0] + vy * d[1] + vz * d[2]
        xc = vx * r[0] + vy * r[1] + vz * r[2]
        yc = vx * u[0] + vy * u[1] + vz * u[2]
        rng = np.sqrt(vx ** 2 + vy ** 2 + vz ** 2)
        with np.errstate(divide='ignore', invalid='ignore'):
            return ((zc > 0.1) & (np.abs(xc) <= self.tan_h * zc) & (np.abs(yc) <= self.tan_v * zc)
                    & (rng <= self.max_range))


def _point(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


class WhaleSim(Node):
    def __init__(self):
        super().__init__('whale_sim')
        params = {
            'scenario': 'random', 'num_whales': 3, 'seed': 1,
            'speed_mean': 2.0, 'speed_sigma': 1.0, 'speed_tau': 20.0,
            'speed_min': 0.3, 'speed_max': 5.0,
            'turn_sigma': 0.05, 'turn_tau': 15.0, 'arena_radius': 60.0, 'spawn_radius': 40.0,
            'scale_min': 1.0, 'scale_max': 2.0,
            'pass_x': -25.0, 'pass_y': 1.0, 'pass_speed': 1.5, 'pass_start_altitude': 6.0,
            'wander_delay': 20.0,
            'camera_hfov_deg': 80.0, 'camera_aspect': 16.0 / 9.0, 'line_angle_deg': 70.0,
            'camera_max_range': 60.0, 'resolution': 0.15, 'rate': 10.0,
            'gazebo': True, 'gazebo_rate': 20.0, 'gz_world': '', 'gz_model': 'auto',
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        P = {k: self.get_parameter(k).value for k in params}
        self.cfg = P
        rng = np.random.default_rng(int(P['seed']))
        self.moving_time = 0.0
        if P['scenario'] in ('pass', 'wander'):
            self.whales = [Whale(P['pass_x'], P['pass_y'], 0.0, P['pass_speed'], 1.4, rng, True)]
        else:
            self.whales = []
            for _ in range(int(P['num_whales'])):
                r = P['spawn_radius'] * math.sqrt(rng.uniform())
                a = rng.uniform(0.0, 2 * np.pi)
                self.whales.append(Whale(r * math.cos(a), r * math.sin(a),
                                         rng.uniform(0.0, 2 * np.pi),
                                         rng.uniform(P['speed_min'], P['speed_mean']),
                                         rng.uniform(P['scale_min'], P['scale_max']), rng))
        self.camera = Camera(P['camera_hfov_deg'], P['camera_aspect'], P['line_angle_deg'],
                             P['camera_max_range'])

        qos = QoSProfile(reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
                         durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST, depth=1)
        self.position = None
        self.attitude = None
        self.history = collections.deque(maxlen=100)  # (PX4 time [s], EKF position) for matching
        self.offset = None  # smoothed (horizontal offset, height ratio)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.att_cb, qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position',
                                 self.pos_cb, qos)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/whale/ground_mask', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/whale_sim/markers', 10)
        self.truth_pub = self.create_publisher(PoseArray, '/whale_sim/truth', 10)
        self.last_t = None
        self.create_timer(1.0 / P['rate'], self.step)
        self.gz = None
        if P['gazebo']:
            self.gz = GzWhales(P['gz_world'], P['gz_model'], self.get_logger())
            if self.gz.available:
                self.create_timer(1.0 / P['gazebo_rate'], self.gz_step)
            else:
                self.get_logger().warn('whale_sim: no gz Python bindings; whales not shown in Gazebo')
                self.gz = None
        self.get_logger().info(f"whale_sim: {len(self.whales)} whale(s), scenario {P['scenario']}, "
                               f"camera {P['camera_hfov_deg']:g} deg")

    def att_cb(self, msg):  # NED/FRD -> ENU/FLU, as mpc_quadrotor
        q = msg.q
        q_enu = np.array([q[0] + q[3], q[1] + q[2], q[1] - q[2], q[0] - q[3]])
        self.attitude = q_enu / np.linalg.norm(q_enu)

    def pos_cb(self, msg):
        self.position = np.array([msg.y, msg.x, -msg.z])
        self.history.append((msg.timestamp * 1e-6, self.position))

    def gz_step(self):
        """Mirror the whales into Gazebo, extrapolated from the last step for smooth motion."""
        t = self.get_clock().now().nanoseconds * 1e-9
        moving = self.last_t is not None and not self.held()
        ahead = min(max(t - self.last_t, 0.0), 0.2) if moving else 0.0
        self.gz.update([(w.p[0] + w.speed * ahead * math.cos(w.heading),
                         w.p[1] + w.speed * ahead * math.sin(w.heading),
                         w.heading, w.length, w.width) for w in self.whales])

    def held(self):
        return (self.cfg['scenario'] in ('pass', 'wander') and (
            self.position is None or self.position[2] < self.cfg['pass_start_altitude']))

    def estimate_error(self):
        """(offset, height ratio): EKF minus true horizontal position, and true / estimated height
        above the water. (0, 1) without Gazebo's true pose."""
        true = self.gz.vehicle_pose() if self.gz is not None else None
        if true is None or self.position is None or self.position[2] < 0.3 or true[2] < 0.3:
            return (np.zeros(2), 1.0) if self.offset is None else self.offset
        # EKF position at the truth's timestamp (PX4 runs on Gazebo's clock); the latest one if
        # the clocks don't overlap. A 40 ms mismatch at 5 m/s would read as a 0.2 m error.
        ts = np.array([h[0] for h in self.history])
        est = self.history[-1][1]
        matched = len(ts) > 1 and ts[0] <= true[4] <= ts[-1]
        if matched:
            ps = np.array([h[1] for h in self.history])
            est = np.array([np.interp(true[4], ts, ps[:, k]) for k in range(3)])
        if est[2] < 0.3:
            return (np.zeros(2), 1.0) if self.offset is None else self.offset
        offset, ratio = est[:2] - np.array(true[:2]), true[2] / est[2]
        # The estimate error changes over tens of seconds: smooth out timing jitter (tau 1 s)
        if self.offset is not None:
            a = 0.1
            offset = self.offset[0] + a * (offset - self.offset[0])
            ratio = self.offset[1] + a * (ratio - self.offset[1])
        self.offset = (offset, ratio)
        self.get_logger().info(
            f'EKF vs Gazebo truth: horizontal offset ({offset[0]:+.2f}, {offset[1]:+.2f}) m, '
            f'height ratio {ratio:.3f}' + ('' if matched else ' (timestamps not matched)'),
            throttle_duration_sec=10.0)
        return self.offset

    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t <= 0.0:
            return  # no sim clock yet
        held = self.held()
        if self.last_t is not None and not held:
            dt = min(max(t - self.last_t, 0.0), 0.5)
            self.moving_time += dt
            cfg = self.cfg
            if cfg['scenario'] == 'wander' and self.moving_time > cfg['wander_delay']:
                self.whales[0].fixed = False
                cfg = dict(cfg, speed_mean=2.5, turn_sigma=0.1, turn_tau=8.0)
            for w in self.whales:
                w.step(dt, cfg)
        self.last_t = t
        stamp = now.to_msg()
        offset, ratio = self.estimate_error()
        self.publish_truth(stamp, offset)
        if self.position is None or self.attitude is None or self.position[2] < 0.3:
            return
        p, q = self.position, self.attitude
        foot = self.camera.footprint(p, q)
        self.publish_mask(stamp, p, q, foot, offset, ratio)
        self.publish_markers(stamp, foot, offset)

    def publish_mask(self, stamp, p, q, foot, offset, ratio):
        res = float(self.cfg['resolution'])
        lo = np.floor(foot.min(axis=0) / res) * res
        hi = np.ceil(foot.max(axis=0) / res) * res
        nx, ny = int(round((hi[0] - lo[0]) / res)), int(round((hi[1] - lo[1]) / res))
        if nx <= 0 or ny <= 0 or nx * ny > 4_000_000:
            return
        xs = lo[0] + (np.arange(nx) + 0.5) * res
        ys = lo[1] + (np.arange(ny) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)  # row = y, column = x (OccupancyGrid order)
        seen = self.camera.sees(p, q, X, Y)
        grid = np.full((ny, nx), -1, dtype=np.int8)
        grid[seen] = 0
        # The image is placed with the EKF pose p; the ground point the true camera saw along the
        # same ray is true position + (cell - p) * true height / estimated height.
        Xt = p[0] - offset[0] + (X - p[0]) * ratio
        Yt = p[1] - offset[1] + (Y - p[1]) * ratio
        for w in self.whales:
            grid[seen & w.contains(Xt, Yt)] = 100
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp
        msg.info.map_load_time = stamp
        msg.info.resolution = res
        msg.info.width, msg.info.height = nx, ny
        msg.info.origin.position = _point(lo[0], lo[1], 0.0)
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', grid.tobytes())  # fast path (a list is slow)
        self.mask_pub.publish(msg)

    def publish_truth(self, stamp, offset):
        msg = PoseArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp
        for w in self.whales:
            pose = Pose()
            pose.position = _point(w.p[0] + offset[0], w.p[1] + offset[1])
            pose.orientation.z = math.sin(w.heading / 2)
            pose.orientation.w = math.cos(w.heading / 2)
            msg.poses.append(pose)
        self.truth_pub.publish(msg)

    def publish_markers(self, stamp, foot, offset):
        markers = []
        for i, w in enumerate(self.whales):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'whale_truth'
            m.id = i
            m.type = Marker.LINE_STRIP
            m.scale.x = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 0.4, 0.4, 0.5, 0.5
            m.pose.orientation.w = 1.0
            m.points = [_point(x, y, 0.01) for x, y in w.outline() + offset]
            markers.append(m)
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.ns = 'camera_footprint'
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.scale.x = 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.2, 0.3, 0.7
        m.pose.orientation.w = 1.0
        m.points = [_point(x, y, 0.02) for x, y in np.vstack([foot, foot[:1]])]
        markers.append(m)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = WhaleSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
