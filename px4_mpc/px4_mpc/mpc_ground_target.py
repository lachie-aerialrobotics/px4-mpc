#!/usr/bin/env python
"""Base MPC node + ground-target mode (trajectory 'ground_target').

A line leaves the body forward, `line_angle_deg` below the body x axis, and moves with the body.
Its hit point on the ground must stay inside a circle (radius `target_radius`), as close to the
centre as possible (MultirotorPointingMPC: cost + soft constraint).

Sticks (QGC joystick / virtual joysticks, as in joystick mode):
  right stick  moves the circle over the ground, in the circle's own frame
  yaw          turns the circle, and so the vehicle's heading (the vehicle swings round the centre)
  throttle     vehicle height (centred = hold), as usual

RViz (/px4_mpc/ground_target, MarkerArray): the line from the vehicle and its hit point (green
inside the circle, red outside), the circle and its heading arrow, and the predicted hit points
over the MPC horizon (orange).

The ground-target reference is limited to what the circle allows (GroundTarget.limits: acceleration
and yaw acceleration from the tilt the radius permits at the current height), the leash to the
radius, and if the hit point still ends up target_fallback radii out the MPC tracks the reference
position (constraint off) until it is back inside.

In the other modes (hover / circle / joystick) the constraint is off: the base cost on a model with
rate-loop lag. The line and hit point are still drawn.
"""

import math

import numpy as np
import rclpy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path

from px4_mpc.mpc_quadrotor import (QuadrotorMPC, quaternion_multiply, quaternion_to_rotation)
from px4_mpc.models.multirotor_pointing_model import MultirotorPointingModel
from px4_mpc.controllers.multirotor_pointing_mpc import MultirotorPointingMPC
from px4_mpc.trajectories import GroundTarget
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy


def line_ground_points(positions, quaternions, angle, ground_z=0.0, max_length=20.0):
    """Hit points on z = ground_z of the body line (rows: ENU positions, (w, x, y, z) FLU
    attitudes); a line that doesn't reach the ground within max_length ends there.
    Returns (points (n, 3), hits (n,) bool)."""
    d_body = np.array([math.cos(angle), 0.0, -math.sin(angle)])
    pts, hits = [], []
    for p, q in zip(positions, quaternions):
        d = quaternion_to_rotation(q) @ d_body
        t = (ground_z - p[2]) / d[2] if d[2] < -1e-3 else np.inf
        hit = 0.0 <= t <= max_length
        pts.append(p + (t if hit else max_length) * d)
        hits.append(hit)
    return np.array(pts), np.array(hits)


def _point(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


class GroundTargetMPC(QuadrotorMPC):
    TRACK_LENGTH = 1000  # 100 s at 10 Hz
    MODEL_CLASS = MultirotorPointingModel
    MPC_CLASS = MultirotorPointingMPC
    TRAJECTORIES = QuadrotorMPC.TRAJECTORIES + ('ground_target',)
    WEIGHT_RANGES = dict(QuadrotorMPC.WEIGHT_RANGES, pointing=(0.0, 1000.0),
                         pointing_terminal=(0.0, 10000.0), circle_slack=(0.0, 10000.0),
                         anchor=(0.0, 100.0), anchor_terminal=(0.0, 3000.0))

    def __init__(self):
        self.ground_target_pub = None
        self.target_stats = []  # (distance from centre / radius) of the measured hit point
        self.last_target_log = 0.0
        self.extras_count = 0
        self.body_rates = np.zeros(3)  # FLU [rad/s], from PX4's odometry
        self.hit_ratio = 0.0           # measured hit point's distance from the centre / radius
        self.fallback = False
        super().__init__()
        self.ground_target_pub = self.create_publisher(MarkerArray, '/px4_mpc/ground_target', 10)
        # Ground track of the circle centre (like px4_visualizer's vehicle_path), 10 Hz, last
        # TRACK_LENGTH points.
        self.target_track_pub = self.create_publisher(Path, '/px4_mpc/target_track', 10)
        self.target_track = Path()
        self.target_track.header.frame_id = 'map'
        qos = QoSProfile(reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
                         durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST, depth=1)
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.odometry_callback, qos)

    def odometry_callback(self, msg):
        w = msg.angular_velocity  # body FRD
        if np.all(np.isfinite(w)):
            self.body_rates[:] = (w[0], -w[1], -w[2])

    def carrot_config(self, cfg):
        return dict(cfg, target_radius=float(self.tunables['target_radius']),
                    tilt_share=float(self.tunables['target_tilt_share']))

    def augment_state(self, x0):
        # The model's rate states start from the measured body rates.
        return np.concatenate([x0, self.body_rates])

    def extra_tunables(self):
        v_manual = self.px4_limits['MPC_VEL_MANUAL']
        floats = {
            # The circle moves at PX4 Position mode's full-stick speed (the base joystick mode keeps
            # 2 m/s); its acceleration is what the circle allows (GroundTarget.limits).
            'joystick_max_speed': (v_manual, 0.1, v_manual,
                                   'joystick / ground_target: horizontal speed at full stick '
                                   '[m/s]; default and max = PX4 MPC_VEL_MANUAL (Position mode)'),
            'target_radius': (1.0, 0.1, 10.0,
                              'ground_target: radius [m] of the circle the line\'s hit point must '
                              'stay inside'),
            'line_angle_deg': (70.0, 20.0, 89.0,
                               'ground_target: line angle below the body x axis [deg]'),
            'target_tilt_share': (0.5, 0.05, 1.0,
                                  'ground_target: share of the tilt the circle allows (radius, '
                                  'height, line angle) that the stick reference may use to '
                                  'accelerate and yaw; limits joystick_max_accel'),
            'target_fallback': (2.5, 1.0, 20.0,
                                'ground_target: if the hit point gets this many radii from the '
                                'centre, track the level reference position instead (base MPC) '
                                'until it is back inside the circle'),
            'max_tilt_deg': (30.0, 5.0, 80.0, 'ground_target: tilt limit [deg] (soft constraint)'),
            'rate_lag_rp': (0.08, 0.02, 0.5,
                            'MPC model: PX4 roll/pitch rate loop time constant [s] '
                            '(fitted from SITL logs: x500 0.07, tricopter 0.085)'),
            'rate_lag_yaw': (0.5, 0.02, 2.0,
                             'MPC model: PX4 yaw rate loop time constant [s] (SITL logs: '
                             '0.5 tricopter, 0.8 x500, poor first-order fits)'),
        }
        return floats, {}

    @property
    def line_angle(self):
        return math.radians(float(self.tunables['line_angle_deg']))

    def update_trajectory(self, from_set_pose=False):
        t = self.tunables
        active = t['trajectory'] == 'ground_target'
        if active:
            now = self.get_clock().now().nanoseconds * 1e-9
            if isinstance(self.trajectory, GroundTarget):
                self.trajectory.angle = self.line_angle
                if from_set_pose:  # dragging the marker puts the circle centre (and height) there
                    self.trajectory.position = self.setpoint_position.copy()
                    self.trajectory.yaw = self.setpoint_yaw
            else:
                # Start pointing where the current reference points, so switching doesn't jump.
                if self.trajectory is not None:
                    ref = self.trajectory.sample(np.array([now]))
                    start_p, start_yaw = ref['p'][0], float(ref['yaw'][0])
                else:
                    start_p, start_yaw = self.setpoint_position, self.setpoint_yaw
                self.trajectory = GroundTarget.from_vehicle_reference(
                    np.array(start_p, dtype=float), start_yaw, now, self.line_angle)
                self.throttle_centred = False
                self.fallback = False
                self.get_logger().info('ground_target mode: throttle is ignored until the stick '
                                       'is centred')
        else:
            super().update_trajectory(from_set_pose)
        self.mpc.set_pointing(active)

    def set_mpc_params(self, ref, origin, R_ref, d_frame, yref, yref_e):
        n = self.mpc.N + 1
        t = self.tunables
        target = isinstance(self.trajectory, GroundTarget)
        if target:
            # Fallback with hysteresis: far outside, the constraint's quickest "fix" is to tilt the
            # line (which flies the vehicle the wrong way), so drop it and fly back first.
            if not self.fallback and self.hit_ratio > float(t['target_fallback']):
                self.fallback = True
                self.get_logger().warn('ground target: hit point far outside the circle, '
                                       'tracking the reference position until it is back')
            elif self.fallback and self.hit_ratio < 1.0:
                self.fallback = False
                self.get_logger().info('ground target: hit point back inside, constraint on')
            self.mpc.set_pointing(not self.fallback)
        if target and not self.fallback:
            centres = ((ref['target'] - origin) @ R_ref)[:, :2]  # MPC frame
            radius = float(t['target_radius'])
            cos_tilt = math.cos(math.radians(float(t['max_tilt_deg'])))
        else:
            centres, radius = np.zeros((n, 2)), MultirotorPointingMPC.INACTIVE_RADIUS
            cos_tilt = MultirotorPointingMPC.INACTIVE_COS_TILT
        # Ground z = 0 in the world (PX4's local origin is on the ground in SITL).
        extra = MultirotorPointingMPC.pointing_params(
            n, centres, radius, -origin[2], self.line_angle, cos_tilt,
            float(t['rate_lag_rp']), float(t['rate_lag_yaw']))
        self.mpc.set_stage_params(self.hover_thrust, d_frame, yref, yref_e, extra)

    def publish_extras(self, x_pred, origin, R_ref):
        if self.ground_target_pub is None:
            return
        angle = self.line_angle
        p_vehicle = self.vehicle_local_position.copy()
        (hit,), (hits,) = line_ground_points([p_vehicle], [self.vehicle_attitude], angle)
        target = self.trajectory if isinstance(self.trajectory, GroundTarget) else None
        radius = float(self.tunables['target_radius'])
        inside = None
        if target is not None:
            dist = np.linalg.norm(hit[:2] - target.position[:2]) if hits else np.inf
            inside = dist <= radius
            self.hit_ratio = dist / radius
            if not self.landed:
                self.target_stats.append(dist / radius)
        self.log_target_stats()

        self.extras_count += 1
        if self.extras_count % 2:  # 25 Hz
            return
        stamp = self.get_clock().now().to_msg()
        if target is not None and self.extras_count % 10 == 0:  # 10 Hz
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = stamp
            pose.pose.position = _point([target.position[0], target.position[1], 0.02])
            pose.pose.orientation.w = 1.0
            poses = self.target_track.poses
            poses.append(pose)
            if len(poses) > self.TRACK_LENGTH:
                del poses[0]
            self.target_track.header.stamp = stamp
            self.target_track_pub.publish(self.target_track)
        markers = []

        def marker(mid, mtype, rgba, scale):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'ground_target'
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            markers.append(m)
            return m

        line = marker(0, Marker.LINE_LIST, (1.0, 0.85, 0.0, 1.0), (0.03, 0.0, 0.0))
        line.points = [_point(p_vehicle), _point(hit)]
        colour = ((1.0, 0.85, 0.0, 1.0) if inside is None else
                  (0.1, 0.9, 0.1, 1.0) if inside else (1.0, 0.1, 0.1, 1.0))
        dot = marker(1, Marker.SPHERE, colour, (0.18, 0.18, 0.18))
        dot.pose.position = _point(hit)

        # Predicted hit points over the horizon (MPC frame -> world).
        half = math.atan2(R_ref[1, 0], R_ref[0, 0]) / 2.0
        q_yaw = np.array([math.cos(half), 0.0, 0.0, math.sin(half)])
        pos = x_pred[:, 0:3] @ R_ref.T + origin
        quats = [quaternion_multiply(q_yaw, q) for q in x_pred[:, 6:10]]
        pred, pred_hits = line_ground_points(pos, quats, angle)
        path = marker(2, Marker.LINE_STRIP, (1.0, 0.5, 0.0, 1.0), (0.04, 0.0, 0.0))
        path.points = [_point(p + [0.0, 0.0, 0.01]) for p, h in zip(pred, pred_hits) if h]

        circle = marker(3, Marker.LINE_STRIP, (0.0, 0.8, 1.0, 1.0), (0.05, 0.0, 0.0))
        arrow = marker(4, Marker.ARROW, (0.0, 0.8, 1.0, 1.0), (0.04, 0.1, 0.15))
        centre = marker(5, Marker.SPHERE, (0.0, 0.8, 1.0, 1.0), (0.08, 0.08, 0.08))
        if target is not None:
            c = np.array([target.position[0], target.position[1], 0.02])
            th = np.linspace(0.0, 2.0 * np.pi, 73)
            circle.points = [_point(c + radius * np.array([math.cos(a), math.sin(a), 0.0])) for a in th]
            u = np.array([math.cos(target.yaw), math.sin(target.yaw), 0.0])
            arrow.points = [_point(c), _point(c + radius * u)]
            centre.pose.position = _point(c)
        else:
            for m in (circle, arrow, centre):
                m.action = Marker.DELETE
        self.ground_target_pub.publish(MarkerArray(markers=markers))

    def log_target_stats(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_target_log < 2.0:
            return
        self.last_target_log = now
        if self.target_stats:
            r = np.array(self.target_stats)
            self.get_logger().info(
                f'ground target: hit point at {np.mean(r[np.isfinite(r)]) if np.isfinite(r).any() else np.inf:.2f} '
                f'(max {r.max():.2f}) of the radius, outside {np.mean(r > 1.0) * 100:.0f}% of the time')
        self.target_stats = []


def main(args=None):
    rclpy.init(args=args)
    node = GroundTargetMPC()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
