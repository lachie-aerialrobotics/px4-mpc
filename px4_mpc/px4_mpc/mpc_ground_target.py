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

Two stages, blended by an aggressiveness beta (GroundTarget.update):
  precise (beta 0)  sticks within precise_stick of full: circle speed ~ stick^2 up to
                    precise_speed, acceleration and yaw acceleration limited to what the circle
                    allows (GroundTarget.limits), leash = radius, circle enforced.
  fast (beta -> 1)  stick beyond precise_stick (or the circle still faster than precise_speed):
                    speed up to joystick_max_speed, acceleration up to joystick_max_accel (the base
                    joystick's), and the MPC's cost blends to the base cost (circle loosened).
beta changes at most 1 / blend_time per second and doesn't fall while the hit point is outside.
If the hit point gets target_fallback radii out, beta is forced to 1 until it is back inside.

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
from px4_mpc.whale_tracker import BlobTracker
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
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
        self.last_u0 = None            # chatter detection (solve_mpc)
        self.chatter_count = 0
        self.chattering = False
        self.fallback = False
        self.whale_tracker = BlobTracker()
        self.lock_status = ''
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
        # Whale masks on the ground (real pipeline or whale_sim): blobs only, no identities.
        self.create_subscription(OccupancyGrid, '/whale/ground_mask', self.whale_mask_callback, 10)
        self.whale_pub = self.create_publisher(MarkerArray, '/px4_mpc/whale_tracks', 10)
        self.lock_pub = self.create_publisher(String, '/px4_mpc/whale_lock', 10)

    def whale_mask_callback(self, msg):
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        origin = (info.origin.position.x, info.origin.position.y)  # axis-aligned grids only
        self.whale_tracker.update(t, grid, origin, info.resolution)

    def odometry_callback(self, msg):
        w = msg.angular_velocity  # body FRD
        if np.all(np.isfinite(w)):
            self.body_rates[:] = (w[0], -w[1], -w[2])

    def carrot_config(self, cfg):
        t = self.tunables
        if isinstance(self.trajectory, GroundTarget):
            f = self.trajectory.follow
            f.capture_time = float(t['whale_capture_time'])
            f.ramp_time = float(t['whale_ramp_time'])
            f.pull_gain = float(t['whale_pull_gain'])
            f.release_stick = float(t['whale_release_stick'])
        now = self.get_clock().now().nanoseconds * 1e-9
        whales = self.whale_tracker.estimates(now) if t['whale_follow'] else None
        return dict(cfg, whales=whales, whale_align_yaw=bool(t['whale_align_yaw']),
                    whale_beta=float(t['whale_beta']), target_radius=float(t['target_radius']),
                    tilt_share=float(t['target_tilt_share']),
                    precise_stick=float(t['precise_stick']),
                    precise_speed=float(t['precise_speed']),
                    precise_yaw_rate=float(t['precise_yaw_rate']),
                    blend_time=float(t['blend_time']))

    def model_acceleration_extra(self):
        v = self.vehicle_local_velocity
        return -float(self.tunables['drag_coefficient']) * np.array([v[0], v[1], 0.0])

    def solve_mpc(self, x0):
        """Guarded solve. A solver error, a non-finite result, or commands that keep jumping
        between opposite limits (the solver going unstable, seen before a crash) switch to
        tracking (constraint off, like the base MPC), reset the solver and solve again; if that
        fails too, hold attitude level-ish with hover thrust. Never sends garbage to PX4."""
        try:
            u, x = self.mpc.solve(x0)
            ok = np.all(np.isfinite(u)) and np.all(np.isfinite(x))
        except Exception as e:  # acados status != 0
            ok, err = False, str(e)
        else:
            err = 'non-finite solution'
        if ok:
            self.check_chatter(u[0])
            if not self.chattering:
                return u, x
            err = 'commands chattering between limits'
        self.get_logger().warn(f'MPC: {err}; tracking mode, solver reset')
        self.chattering = False
        self.chatter_count = 0
        self.fallback = True
        self.mpc.set_blend(1.0)
        if isinstance(self.trajectory, GroundTarget):
            self.trajectory.beta_force = True
        self.mpc.ocp_solver.reset()
        try:
            u, x = self.mpc.solve(x0)
            if np.all(np.isfinite(u)) and np.all(np.isfinite(x)):
                return u, x
        except Exception:
            pass
        self.get_logger().error('MPC: solve failed after reset, sending hover thrust and level')
        n, nx = self.mpc.N, self.mpc.nx
        u = np.zeros((n, 4))
        u[:, 0] = self.hover_thrust
        q = x0[6:10]  # MPC frame attitude: rate command levels it (small-angle)
        u[:, 1] = np.clip(-4.0 * q[1], -1.0, 1.0)
        u[:, 2] = np.clip(-4.0 * q[2], -1.0, 1.0)
        return u, np.tile(x0, (n + 1, 1))

    def check_chatter(self, u0):
        """Count consecutive steps whose roll or pitch command flips sign at its limit."""
        lim = float(self.tunables['max_rate']) * 0.95
        prev = self.last_u0
        self.last_u0 = np.array(u0)
        if prev is None:
            return
        flip = any(abs(u0[i]) > lim and abs(prev[i]) > lim and u0[i] * prev[i] < 0 for i in (1, 2))
        self.chatter_count = self.chatter_count + 1 if flip else 0
        self.chattering = self.chatter_count >= 4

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
            'precise_stick': (0.7, 0.1, 1.0,
                              'ground_target: stick deflection (fraction, after the deadband) up '
                              'to which the circle is enforced (precise zone); beyond it the '
                              'controller blends towards the base joystick mode at full stick'),
            'precise_speed': (3.0, 0.1, 10.0,
                              'ground_target: circle speed [m/s] at the edge of the precise zone '
                              '(speed ~ stick^2 inside it, for fine control)'),
            'precise_yaw_rate': (0.3, 0.05, 2.0,
                                 'ground_target: yaw rate [rad/s] at the edge of the precise zone'),
            'blend_time': (2.0, 0.1, 5.0,
                           'ground_target: time [s] for the aggressiveness to go from precise to '
                           'base joystick (and back); larger = gentler'),
            'target_fallback': (2.5, 1.0, 20.0,
                                'ground_target: if the hit point gets this many radii from the '
                                'centre, track the level reference position instead (base MPC) '
                                'until it is back inside the circle'),
            'whale_capture_time': (0.5, 0.0, 10.0,
                                   'whale follow: seconds a tracked whale must touch the circle '
                                   '(pilot in the precise zone) before the circle locks on'),
            'whale_ramp_time': (1.0, 0.1, 10.0,
                                'whale follow: seconds for the circle to take up the whale\'s motion'),
            'whale_pull_gain': (1.0, 0.0, 2.0,
                                'whale follow: pull [1/s] of the circle towards its point on the '
                                'whale (set at lock, moved by the sticks)'),
            'whale_beta': (0.3, 0.0, 1.0,
                           'whale follow: aggressiveness floor while locked (0 = precise limits; '
                           'more = harder acceleration, circle loosened in step)'),
            'whale_release_stick': (0.15, 0.0, 1.0,
                                    'whale follow: stick beyond the precise zone (fraction of the '
                                    'outer zone) that releases the whale'),
            'drag_coefficient': (0.0, 0.0, 1.0,
                                 'MPC model: linear horizontal drag [1/s] (rotor drag, from the '
                                 'Gazebo model: x500 0.12, tricopter_base 0.016; the launch '
                                 'scripts set it per model)'),
            'max_tilt_deg': (30.0, 5.0, 80.0, 'ground_target: tilt limit [deg] (soft constraint)'),
            'rate_lag_rp': (0.08, 0.02, 0.5,
                            'MPC model: PX4 roll/pitch rate loop time constant [s] '
                            '(fitted from SITL logs: x500 0.07, tricopter 0.085)'),
            'rate_lag_yaw': (0.5, 0.02, 2.0,
                             'MPC model: PX4 yaw rate loop time constant [s] (SITL logs: '
                             '0.5 tricopter, 0.8 x500, poor first-order fits)'),
        }
        others = {
            'whale_follow': (True, 'ground_target: lock the circle onto whales tracked in '
                                   '/whale/ground_mask'),
            'whale_align_yaw': (False, 'whale follow: also turn the heading to the whale\'s'),
        }
        return floats, others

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
            # Fallback: the hit point far outside the circle -> base MPC (blend 1) until it's back
            # inside and the vehicle has caught up with the reference's velocity.
            settled = np.linalg.norm(self.vehicle_local_velocity[:2] - ref['v'][0, :2]) < 0.5
            if not self.fallback and self.hit_ratio > float(t['target_fallback']):
                self.fallback = True
                self.get_logger().info('ground target: hit point far outside the circle, '
                                       'tracking the reference position')
            elif self.fallback and settled and self.hit_ratio < 1.0:
                self.fallback = False
                self.get_logger().info('ground target: hit point inside, blending back')
            # The aggressiveness (GroundTarget.update) doesn't fall while the hit point is
            # outside the circle: tightening the circle around an outside hit point makes tilting
            # the line its quickest "fix", which flies the vehicle the wrong way (the runaway).
            self.trajectory.beta_hold = self.hit_ratio > 1.0
            self.trajectory.beta_force = self.fallback
            blend = 1.0 if self.fallback else self.trajectory.beta
            self.mpc.set_blend(blend)
            centres = ((ref['target'] - origin) @ R_ref)[:, :2]  # MPC frame
            radius = MultirotorPointingMPC.circle_radius(float(t['target_radius']), self.mpc.blend)
            # The tilt limit stays on at every blend (manoeuvres reached 45 deg without it).
            cos_tilt = math.cos(math.radians(float(t['max_tilt_deg'])))
        else:
            centres, radius = np.zeros((n, 2)), MultirotorPointingMPC.INACTIVE_RADIUS
            cos_tilt = MultirotorPointingMPC.INACTIVE_COS_TILT
        # Ground z = 0 in the world (PX4's local origin is on the ground in SITL).
        extra = MultirotorPointingMPC.pointing_params(
            n, centres, radius, -origin[2], self.line_angle, cos_tilt,
            float(t['rate_lag_rp']), float(t['rate_lag_yaw']), float(t['drag_coefficient']))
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

        # Cyan: precise (blend 0) -> orange: base joystick (blend 1, or fallback).
        b = 1.0 if self.fallback else (target.beta if target is not None else 0.0)
        rgba = (b, 0.8 - 0.25 * b, 1.0 - b, 1.0)
        circle = marker(3, Marker.LINE_STRIP, rgba, (0.05, 0.0, 0.0))
        arrow = marker(4, Marker.ARROW, rgba, (0.03, 0.07, 0.1))  # heading (thin)
        centre = marker(5, Marker.SPHERE, rgba, (0.08, 0.08, 0.08))
        if target is not None:
            c = np.array([target.position[0], target.position[1], 0.02])
            th = np.linspace(0.0, 2.0 * np.pi, 73)
            circle.points = [_point(c + radius * np.array([math.cos(a), math.sin(a), 0.0])) for a in th]
            u = np.array([math.cos(target.yaw), math.sin(target.yaw), 0.0])
            arrow.points = [_point(c), _point(c + radius * u)]
            centre.pose.position = _point(c)
            # Stick input arrow (stick direction and deflection), scaled so it reaches the
            # circle's edge at the end of the precise zone: green inside, red beyond.
            iv = np.append(target.input_vector, 0.0)
            beyond = np.linalg.norm(iv) > radius
            inp = marker(6, Marker.ARROW, (0.9, 0.1, 0.1, 1.0) if beyond else (0.1, 0.8, 0.1, 1.0),
                         (0.08, 0.18, 0.25))
            inp.points = [_point(c + [0.0, 0.0, 0.03]), _point(c + iv + [0.0, 0.0, 0.03])]
            if np.linalg.norm(iv) < 0.02:
                inp.action = Marker.DELETE
        else:
            for m in (circle, arrow, centre):
                m.action = Marker.DELETE
            marker(6, Marker.ARROW, (0.0, 0.0, 0.0, 0.0), (0.1, 0.1, 0.1)).action = Marker.DELETE
        self.ground_target_pub.publish(MarkerArray(markers=markers))
        self.publish_whales(stamp, target)

    def publish_whales(self, stamp, target):
        """Tracked whales: outline + velocity arrow. Blue: tracked (coasting: faint), yellow:
        candidate, green: locked (with the circle's point on the whale as a sphere)."""
        now = self.get_clock().now().nanoseconds * 1e-9
        follow = target.follow if target is not None else None
        status = 'idle' if follow is None else (
            follow.state if follow.track_id is None else f'{follow.state} {follow.track_id}')
        if status != self.lock_status:
            self.get_logger().info(f'whale follow: {status}')
            self.lock_status = status
        self.lock_pub.publish(String(data=status))
        if self.extras_count % 4:  # tracks at 12.5 Hz
            return
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.action = Marker.DELETEALL
        markers = [clear]
        for w in self.whale_tracker.estimates(now):
            state = follow.state if follow is not None and follow.track_id == w.id else None
            rgba = ((0.1, 1.0, 0.2, 1.0) if state == 'locked' else
                    (1.0, 0.9, 0.0, 1.0) if state == 'candidate' else
                    (0.1, 0.4, 1.0, 0.9 if w.coasting < 0.3 else 0.4))
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'whale_tracks'
            m.id = 2 * w.id
            m.type = Marker.LINE_STRIP
            m.scale.x = 0.1 if state == 'locked' else 0.06
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.pose.orientation.w = 1.0
            th = np.linspace(0.0, 2 * np.pi, 49)
            m.points = [_point(np.append(w.world([0.5 * w.length * math.cos(a),
                                                  0.5 * w.width * math.sin(a)]), 0.04))
                        for a in th]
            markers.append(m)
            a = Marker()
            a.header = m.header
            a.ns = 'whale_tracks'
            a.id = 2 * w.id + 1
            a.type = Marker.ARROW
            a.scale.x, a.scale.y, a.scale.z = 0.08, 0.2, 0.25
            a.color = m.color
            a.pose.orientation.w = 1.0
            a.points = [_point(np.append(w.p, 0.05)), _point(np.append(w.p + w.v, 0.05))]
            markers.append(a)
        if follow is not None and follow.state == 'locked' and follow.whale is not None:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'whale_point'
            m.id = 0
            m.type = Marker.SPHERE
            m.scale.x = m.scale.y = m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.2, 1.0
            m.pose.orientation.w = 1.0
            m.pose.position = _point(np.append(follow.whale.world(follow.offset), 0.05))
            markers.append(m)
        self.whale_pub.publish(MarkerArray(markers=markers))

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
