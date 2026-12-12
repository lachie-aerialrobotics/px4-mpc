#!/usr/bin/env python
"""Simulated whale detections: moving whales at the sea surface (z = 0), seen through the drone's
camera, published as a ground-plane mask.

Stands in for the real pipeline (camera -> whale segmentation -> masks projected onto the
ground). The output carries no identities or tracking: just which ground cells the camera sees
and which of them are whale, so the consumer (whale_tracker.BlobTracker) does its own
association between frames, as it must with the real detector.

Whales (whale_shape):
  'mesh' (default when whale_model loads): a rigged 3D whale (whale_mesh.py), with a total
     length drawn uniformly from length_min..length_max (default 10..17 m; scale = length /
     whale_length), its origin cruise_depth (x scale) under the surface so about 2 m x 5 m of
     back shows at scale 1 (a whale_length = 9 m whale). The mask is whatever part of the posed mesh is
     above z = -visible_depth (default 1.5 m: shallow parts show through the water, as in the
     Gazebo sea), seen from above: an irregular blob that changes as the whale breathes and dives.
     Each whale cycles (Surfacing, seeded): cruising at the surface for surface_time_min..max s,
     with a breath every ~breath_interval s (head and blowhole lift clear); then, if dives, it
     rounds into a dive (back arches, nose down, sinks: nothing visible) for
     dive_time_min..max s, and rises back nose first. While swimming it plays the model's own
     swim cycle (Swimming: fluke strokes paced by speed and size, the spine curved into turns
     with a slight bank; swim_phases x turn_levels baked poses), so the masks flex with the tail.
  'ellipse': flat ellipses 2 m x 5 m times the scale (the original stand-in; no dives).
Whales move along their direction of travel. Speed and turn rate wander randomly (Ornstein-
Uhlenbeck processes: speed around speed_mean, clipped to speed_min..speed_max <= 5 m/s), and
whales that stray beyond arena_radius of the origin turn back towards it.
scenario 'pass' (for tests): one whale of scale 1.4 from (pass_x, pass_y), heading east at
pass_speed, straight, once the vehicle is above pass_start_altitude (so tests are repeatable);
no dives in 'pass' and 'wander'.
scenario 'wander': as 'pass', then after wander_delay s of motion it wanders, harder than the
default (speed mean 2.5 m/s, turn sigma 0.1 rad/s, tau 8 s).

Camera: pinhole, optical axis along the body line (line_angle_deg below the body x axis, as in
the ground-target MPC), horizontal field of view camera_hfov_deg, aspect camera_aspect
(width / height). Only ground cells inside the image and within camera_max_range are seen.

Gazebo (gz_whales.py, parameter gazebo, default on): the whales are also shown in Gazebo, as the
same posed meshes (or grey ellipsoids for 'ellipse'), with white water around surfaced whales and
blows at each breath (whale_effects.py; parameter effects, default on; mesh whales only; not in
the masks; wind_speed / wind_dir_deg (towards, ENU) set the blows' lean and the foam's drift); the sea world, PX4_GZ_WORLD=sea, gives
them a water surface. The whales then live in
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
  /whale_sim/markers  MarkerArray             true exposed whale outlines (faint), camera footprint
  /whale_sim/truth    geometry_msgs/PoseArray true whale centres and headings (for tests)
"""

import array
import collections
import math
import os
import tempfile

import numpy as np
import rclpy
from scipy.ndimage import binary_erosion
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import Point, Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition

from px4_mpc.mpc_quadrotor import quaternion_to_rotation
from px4_mpc.gz_whales import GzWhales
from px4_mpc.whale_mesh import WhaleMesh
from px4_mpc.whale_actor import (CLIP_DEFAULTS, clip_frames, clip_layout, clip_time, clip_tracks,
                                  turn_level, turn_value, write_actor_glb)
from px4_mpc.whale_effects import FOAM_CRUISE, Blows, Foam
from px4_mpc.darts import Darts
try:
    from mavros_msgs.msg import RCIn
except ImportError:  # no MAVROS: no trigger, no darts
    RCIn = None

DEFAULT_MODEL = os.path.expanduser(
    '~/px4_ws/PX4-remora-wt/Tools/simulation/gz/models/blue_whale/meshes/blue_whale.glb')


def _ease(s):
    return 0.5 - 0.5 * math.cos(math.pi * min(max(s, 0.0), 1.0))


class Surfacing:
    """Vertical behaviour of a mesh whale: depth of its origin, pitch (> 0 nose down) and spine
    bend (< 0 arched) over time. States: surface (with breaths) -> round -> under -> rise.
    With a leader (a calf's mother's Surfacing, updated first), it dives and rises with the
    leader and breathes on its own (breath_k times as often) at the surface."""
    ROUND, RISE, BREATH = 9.0, 6.0, 3.0

    def __init__(self, rng, cfg, scale, dives, leader=None, breath_k=1.0):
        self.rng, self.cfg, self.k, self.dives = rng, cfg, scale, dives and leader is None
        self.leader, self.breath_k = leader, breath_k
        self.cruise = -cfg['cruise_depth'] * scale
        self.deep = self.cruise - 8.0 * scale
        self.state, self.t0, self.until, self.breath, self.next_breath = 'surface', None, 0, None, 0

    def _after(self, t, lo, hi):
        return t + self.rng.uniform(lo, hi)

    def rounding(self, s):
        """(z, pitch, bend) at fraction s of the dive: the whale rises and humps its back
        (arched spine, nose going down), then slides under, tail last."""
        hump = 0.55 * self.k * math.sin(math.pi * min(s / 0.6, 1.0))
        sink = 6.0 * self.k * _ease((s - 0.35) / 0.65) ** 2
        return self.cruise + hump - sink, 0.6 * _ease(s), -0.9 * math.sin(math.pi * s)

    def foam_target(self, t):
        """White water wanted around the whale at sim time t, 0..1 (whale_effects.Foam): some
        while cruising with the back out, building up over a breath, full while it humps into a
        dive (then 0: the foam stays behind as the fluke print) and as it breaks the surface."""
        if self.t0 is None:
            return 0.0
        if self.state == 'surface':
            if self.breath is None:
                return FOAM_CRUISE
            s = min((t - self.breath) / self.BREATH, 1.0)
            return FOAM_CRUISE + (1.0 - FOAM_CRUISE) * math.sin(math.pi * s)
        if self.state == 'round':
            return 1.0 if (t - self.t0) / self.ROUND < 0.7 else 0.0
        if self.state == 'rise':
            return min(max(((t - self.t0) / self.RISE - 0.75) / 0.25, 0.0), 1.0)
        return 0.0

    def blow_age(self, t):
        """s since this breath's blow started (as the blowhole clears), or None."""
        if self.state != 'surface' or self.breath is None or self.t0 is None:
            return None
        age = t - self.breath - 0.12 * self.BREATH
        return age if age >= 0.0 else None

    def update(self, t):
        """(z, pitch, bend) at sim time t."""
        c = dict(self.cfg, breath_interval=self.cfg['breath_interval'] * self.breath_k)
        L = self.leader
        if L is not None and L.t0 is not None and L.state != 'surface':
            self.state, self.t0, self.until, self.breath = L.state, L.t0, L.until, None
        if self.t0 is None:  # first call: random phase in the surface period
            self.t0 = t
            self.until = self._after(t, 0.3 * c['surface_time_min'], c['surface_time_max'])
            self.next_breath = t + self.rng.uniform(0.2, 1.0) * c['breath_interval']
        if self.state == 'surface':
            if self.dives and t >= self.until:
                self.state, self.t0 = 'round', t
            else:
                if self.breath is None and t >= self.next_breath:
                    self.breath = t
                z, pitch = self.cruise, 0.0
                if self.breath is not None:
                    s = (t - self.breath) / self.BREATH
                    if s >= 1.0:
                        self.breath = None
                        self.next_breath = t + self.rng.uniform(0.5, 1.5) * c['breath_interval']
                    else:
                        e = math.sin(math.pi * s)
                        z, pitch = self.cruise + 0.35 * self.k * e, -0.12 * e
                return z, pitch, 0.0
        if self.state == 'round':
            s = (t - self.t0) / self.ROUND
            if s >= 1.0:
                self.state, self.until = 'under', self._after(t, c['dive_time_min'], c['dive_time_max'])
            else:
                return self.rounding(s)
        if self.state == 'under':
            if t >= self.until:
                self.state, self.t0 = 'rise', t
            else:
                return self.deep, 0.0, 0.0
        # rise
        s = (t - self.t0) / self.RISE
        if s >= 1.0:
            self.state = 'surface'
            self.until = self._after(t, c['surface_time_min'], c['surface_time_max'])
            self.next_breath = t + self.rng.uniform(0.5, 1.5) * c['breath_interval']
            return self.cruise, 0.0, 0.0
        return self.deep + (self.cruise - self.deep) * _ease(s), -0.25 * (1.0 - s), 0.0


class Swimming:
    """How a mesh whale swims: the pose whale_mesh shows for its masks (pose, roll) and the state
    its Gazebo actor plays (anim, for whale_actor.clip_time). The file's swim cycle with the
    tail beat set by speed and size, the spine curved into turns (curvature = turn rate / speed,
    smoothed) with a slight bank, the dive arch while rounding into a dive, and the pectoral fins
    in one of the whale's two fin poses (fins), changing to the other now and then (every
    fin_change s, over one stroke; only at turn levels the clip has fin changes for, holding the
    turn meanwhile; the masks keep the file's own fins). Swimming and the dive arch meet at the
    cycle's calm frame: a whale starting a dive finishes its stroke (and fin change) faster and
    straightens out first, and the arch then eases in over EASE s."""
    EASE = 1.0

    def __init__(self, mesh, rng, clip, fins, fin_change=(20.0, 60.0)):
        self.mesh, self.rng, self.clip = mesh, rng, clip
        self.cycles = rng.uniform()  # swim phase, unwrapped (cycles)
        self.turn = 0.0
        self.t = None
        self.diving, self.t_dive = False, 0.0
        self.bend, self.bend_rate = mesh.swim_bend, 0.0  # dive bend shown (eased in)
        self.rate = 0.0  # cycles per s
        self.fins, self.fin, self.change = fins, 0, None  # change: (m, start cycle)
        self.fin_change, self.next_change = fin_change, None
        self.pose, self.roll = mesh.swim(self.phase, 0.0), 0.0
        self.anim = ('swim', 0, 0.0, self.cycles, 0.0)

    @property
    def phase(self):
        return self.cycles % 1.0

    def update(self, t, speed, turn_rate, bend, scale):
        m, clip = self.mesh, self.clip
        dt = 0.0 if self.t is None else min(max(t - self.t, 0.0), 0.5)
        self.t = t
        if self.next_change is None:
            self.next_change = t + self.rng.uniform(*self.fin_change)
        length = m.length * scale
        # the animation's own pace at 2 m/s for a 13 m whale; faster when swimming faster,
        # slower for bigger whales
        rate = min(max(0.35 + 0.325 * speed, 0.45), 1.8) * math.sqrt(13.0 / length) / m.cycle
        curve = min(max(turn_rate / max(speed, 0.5) * length / 0.45, -1.0), 1.0)
        starting_dive = abs(bend) > 0.04 and not self.diving
        if starting_dive:  # straighten out too: the dive arches have no turn
            curve, tau = 0.0, 0.3
        else:
            tau = 1.0
        if self.change is None:  # (a fin change holds the turn)
            self.turn += (curve - self.turn) * (1.0 - math.exp(-dt / tau))
        calm = m.calm_phase / m.phases
        before = self.cycles
        if starting_dive:
            step = 2.5 * rate * dt
            self.rate = 2.5 * rate
            straight = abs(self.turn) < 0.5 / max(m.turns - 1, 1)
            if self.change is None and straight and (calm - self.phase) % 1.0 <= step:
                self.cycles += (calm - self.phase) % 1.0
                self.diving, self.t_dive = True, t
            else:
                self.cycles += step
        elif abs(bend) <= 0.04 and self.diving:
            self.diving = False
        elif not self.diving:
            self.cycles += rate * dt
            self.rate = rate
        # fin changes: one stroke long, starting as a stroke starts
        if self.change is not None and self.cycles >= self.change[1] + 1.0:
            self.fin, self.change = 1 - self.fin, None
            self.next_change = t + self.rng.uniform(*self.fin_change)
        elif (self.change is None and not self.diving and not starting_dive
              and t >= self.next_change and math.floor(self.cycles) > math.floor(before)):
            k = turn_level(clip, self.turn)
            if k in clip['trans_levels']:
                self.change = (clip['trans_levels'].index(k), math.floor(self.cycles))
                self.turn = turn_value(clip, k)
        if self.diving:
            # the dive arch builds on the swim poses' tail carriage (= the calm frame)
            b = min(max(m.swim_bend + bend * min((t - self.t_dive) / self.EASE, 1.0), -1.0), 1.0)
            self.bend_rate = (b - self.bend) / dt if dt > 0.0 else 0.0
            self.bend = b
            self.pose, self.roll = m.level(self.bend), 0.0
            self.anim = ('dive', self.fin, self.bend, self.bend_rate)
        else:
            self.bend, self.bend_rate = m.swim_bend, 0.0
            # banks into the turn (roll > 0 = left side up; turn > 0 = turning left): ~17 deg
            self.pose, self.roll = m.swim(self.phase, self.turn), -0.30 * self.turn
            if self.change is not None:
                self.anim = ('fin', self.fin, self.change[0], self.cycles - self.change[1],
                             self.rate)
            else:
                self.anim = ('swim', self.fin, self.turn, self.cycles, self.rate)
        return self.pose, self.roll


class Whale:
    BASE_WIDTH, BASE_LENGTH = 2.0, 5.0

    def __init__(self, x, y, heading, speed, scale, rng, fixed=False):
        self.p = np.array([x, y], dtype=float)
        self.heading = float(heading)
        self.speed = float(speed)
        self.turn_rate = 0.0
        self.width = self.BASE_WIDTH * scale
        self.length = self.BASE_LENGTH * scale
        self.scale = scale
        self.rng = rng
        self.fixed = fixed  # constant speed and heading
        self.z, self.pitch, self.bend = 0.0, 0.0, 0.0  # mesh whales: origin depth, pitch, bend
        self.surfacing = None
        self.swimming = None   # mesh whales: Swimming (pose index and roll)
        self.mother = None     # calves: the Whale it swims with, and its place beside her
        self.side, self.wander = 1.0, (0.0, 0.0)
        self.footprint = None  # mesh whales: (x0, y0, grid) of the exposed back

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

    def follow(self, dt, cfg, t):
        """Calf: swim in echelon beside the mother's flank (behind her flipper, wandering a
        little), steering towards that place."""
        mo = self.mother
        L = cfg['whale_length'] * mo.scale
        along = L * (-0.22 + 0.06 * math.sin(0.05 * t + self.wander[0]))
        side = self.side * L * (0.42 + 0.04 * math.sin(0.07 * t + self.wander[1]))
        c, s = math.cos(mo.heading), math.sin(mo.heading)
        target = mo.p + np.array([c * along - s * side, s * along + c * side])
        fwd = np.array([c, s])
        v = mo.speed * fwd + 0.5 * (target - self.p)
        # keep off her body (head to tail, flippers): push away from its nearest point
        r = self.p - mo.p
        near = mo.p + fwd * min(max(r @ fwd, -0.5 * L), 0.5 * L)
        away = self.p - near
        gap = np.linalg.norm(away)
        if 1e-6 < gap < 0.3 * L:
            v += 1.5 * (0.3 * L - gap) * away / gap
        speed = min(max(np.linalg.norm(v), cfg['speed_min']), cfg['speed_max'] + 1.0)
        aim = v + 1.0 * fwd  # face her way when there's little to correct (slow)
        want = math.atan2(aim[1], aim[0])
        err = math.atan2(math.sin(want - self.heading), math.cos(want - self.heading))
        rate = min(max(1.5 * err, -0.6), 0.6)  # rad/s
        self.turn_rate += (rate - self.turn_rate) * min(dt / 0.7, 1.0)
        self.heading += self.turn_rate * dt
        self.speed += (speed - self.speed) * min(dt / 1.0, 1.0)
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
            'scenario': 'random', 'num_whales': 4, 'seed': 1,
            'speed_mean': 2.0, 'speed_sigma': 1.0, 'speed_tau': 20.0,
            'speed_min': 0.3, 'speed_max': 5.0,
            'turn_sigma': 0.05, 'turn_tau': 15.0, 'arena_radius': 60.0, 'spawn_radius': 40.0,
            'length_min': 10.0, 'length_max': 17.0,  # total whale length [m]
            'pass_x': -25.0, 'pass_y': 1.0, 'pass_speed': 1.5, 'pass_start_altitude': 6.0,
            'wander_delay': 20.0,
            'camera_hfov_deg': 80.0, 'camera_aspect': 16.0 / 9.0, 'line_angle_deg': 70.0,
            'camera_max_range': 60.0, 'resolution': 0.15, 'rate': 10.0,
            'gazebo': True, 'gazebo_rate': 20.0, 'gz_world': '', 'gz_model': 'auto',
            # Biopsy darts (darts.py), fired by remora's trigger (RC channel, MAVROS /mavros/rc/in)
            # with the safety off (remora's red reticle); launcher as remora's launcher_tf
            # created once the whales (and effects, darts) are spawned in Gazebo: auto_fly.sh waits
            # for it, as loading the actors stalls Gazebo for seconds (bad during a takeoff)
            'spawned_file': '',
            'darts': True, 'dart_count': 10, 'dart_speed': 25.0,  # half the real 50 m/s, to be seen
            # launch angle below the body's horizontal: remora's launcher_tf says 67 deg, but it
            # aims along a straight line; 63.7 deg puts a 25 m/s dart on that line's aim point
            # from 20 m (within 0.3 m from 10-20 m). Settable live (ros2 param set).
            'dart_angle_deg': 63.7,
            'dart_offset_y': 0.1, 'dart_bounce': 4.0, 'dart_drag': 0.0,
            'dart_safety_channel': 14, 'dart_trigger_channel': 16, 'dart_threshold': 1900,
            'dart_spool_channel': 15,  # held: the tether reels in (remora's spool switch)
            # tether origin in the body frame (x fwd, y left, z up) [m]; settable live
            'tether_x': 0.0, 'tether_y': 0.30, 'tether_z': 0.0,
            'whale_shape': 'auto', 'whale_model': DEFAULT_MODEL, 'whale_length': 9.0,
            'bend_levels': 17, 'swim_phases': 20, 'turn_levels': 5, 'swim_amplitude': 0.5,
            'swim_bend': -0.3,
            'cruise_depth': 0.65, 'dives': True, 'visible_depth': 1.5,
            # Gazebo's water dims a whale the same at any viewing angle; real water hides it at
            # low angles (long path through the water, Fresnel reflection). With refraction on,
            # each whale is drawn at the depth giving that attenuation along the drone camera's
            # line of sight (render only: physics, darts and masks use the true depth).
            'refraction': True, 'refraction_back': 0.25, 'refraction_max': 10.0,
            'effects': True, 'wind_speed': 2.0, 'wind_dir_deg': 30.0, 'blow_puffs': 16,
            'puff_slots': 48,
            'calves': 2, 'calf_size_min': 0.35, 'calf_size_max': 0.45,
            'fin_change_min': 20.0, 'fin_change_max': 60.0,
            'surface_time_min': 40.0, 'surface_time_max': 120.0,
            'dive_time_min': 15.0, 'dive_time_max': 40.0, 'breath_interval': 12.0,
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
                                         rng.uniform(P['length_min'], P['length_max'])
                                         / P['whale_length'], rng))
            # calves (own draws, so the adults stay as they were): beside a mother each
            calf_rng = np.random.default_rng(int(P['seed']) + 17)
            n = min(int(P['calves']), len(self.whales))
            for j in calf_rng.choice(len(self.whales), n, replace=False):
                mo = self.whales[int(j)]
                calf = Whale(*mo.p, mo.heading, mo.speed,
                             mo.scale * calf_rng.uniform(P['calf_size_min'], P['calf_size_max']),
                             calf_rng)
                calf.mother, calf.side = mo, float(calf_rng.choice([-1.0, 1.0]))
                calf.wander = tuple(calf_rng.uniform(0.0, 2 * np.pi, 2))
                L = P['whale_length'] * mo.scale
                c, s_ = math.cos(mo.heading), math.sin(mo.heading)
                calf.p = mo.p + np.array([-0.22 * L * c - calf.side * 0.42 * L * s_,
                                          -0.22 * L * s_ + calf.side * 0.42 * L * c])
                self.whales.append(calf)
        self.camera = Camera(P['camera_hfov_deg'], P['camera_aspect'], P['line_angle_deg'],
                             P['camera_max_range'])
        self.mesh = None
        if P['whale_shape'] in ('auto', 'mesh'):
            try:
                self.mesh = WhaleMesh(P['whale_model'], P['whale_length'], P['bend_levels'],
                                      P['swim_phases'], P['turn_levels'], P['swim_amplitude'],
                                      P['swim_bend'])
            except Exception as e:  # missing file, bad format
                if P['whale_shape'] == 'mesh':
                    raise
                self.get_logger().warn(f"whale_sim: no whale mesh ({e}); using ellipses")
        if self.mesh is not None:
            dives = P['dives'] and P['scenario'] not in ('pass', 'wander')
            swim_rng = np.random.default_rng(int(P['seed']) + 11)  # keeps the whales' own draws
            fin_rng = np.random.default_rng(int(P['seed']) + 13)
            self.clip = clip_layout(self.mesh, **CLIP_DEFAULTS)
            for w in self.whales:
                if w.mother is None:
                    w.surfacing = Surfacing(rng, P, w.scale, dives)
                else:
                    w.surfacing = Surfacing(calf_rng, P, w.scale, dives, w.mother.surfacing, 0.6)
                # two fin poses per whale: its usual one (most tucked or splayed, some between)
                # and a clearly different one it changes to now and then
                f0 = fin_rng.beta(0.5, 0.5)
                f1 = fin_rng.uniform(f0 + 0.3, 1.0) if f0 < 0.5 else fin_rng.uniform(0.0, f0 - 0.3)
                w.swimming = Swimming(self.mesh, swim_rng, self.clip, (f0, f1),
                                      (P['fin_change_min'], P['fin_change_max']))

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
        wind = math.radians(P['wind_dir_deg'])  # direction the wind blows towards (ENU)
        self.foam = [Foam(i) for i in range(len(self.whales))]
        self.blows = Blows(np.random.default_rng(int(P['seed']) + 7), int(P['puff_slots']),
                           int(P['blow_puffs']),
                           (P['wind_speed'] * math.cos(wind), P['wind_speed'] * math.sin(wind)))
        self.fx_t = None
        self.darts = None
        self.dart_t = None
        self.trigger_was = None
        self.fire_pending = 0
        self.spool = False
        if P['darts'] and P['gazebo'] and RCIn is not None:
            self.darts = Darts(np.random.default_rng(int(P['seed']) + 11), int(P['dart_count']),
                               P['dart_speed'], P['dart_angle_deg'], (0.0, P['dart_offset_y'], 0.0),
                               P['dart_bounce'], P['dart_drag'], self.get_logger())
            self.darts.tether_offset = np.array([P['tether_x'], P['tether_y'], P['tether_z']], float)
            self.create_subscription(RCIn, '/mavros/rc/in', self.rc_cb, qos_profile_sensor_data)
            self.add_on_set_parameters_callback(self.dart_params)
            from std_msgs.msg import String
            self._String = String
            self.dart_pub = self.create_publisher(String, '/darts/events', 50)
        self.create_timer(1.0 / P['rate'], self.step)
        self.gz = None
        if P['gazebo']:
            self.gz = GzWhales(P['gz_world'], P['gz_model'], self.get_logger())
            if self.gz.available:
                if self.mesh is not None:
                    # one actor glb per whale: its size (Gazebo ignores an actor's skin
                    # scale) and its fin poses
                    cache = os.path.join(tempfile.gettempdir(), f'whale_sim_meshes_{os.getuid()}')
                    os.makedirs(cache, exist_ok=True)
                    frames = clip_frames(self.mesh, CLIP_DEFAULTS['keys'])
                    paths = []
                    for i, w in enumerate(self.whales):
                        paths.append(os.path.join(cache, f'whale_actor_{i}.glb'))
                        tracks = clip_tracks(self.mesh, w.swimming.fins, frames=frames,
                                             **CLIP_DEFAULTS)
                        write_actor_glb(self.mesh, paths[-1], self.mesh.length * w.scale, tracks)
                    self.gz.set_actors(paths)
                self.create_timer(1.0 / P['gazebo_rate'], self.gz_step)
            else:
                self.get_logger().warn('whale_sim: no gz Python bindings; whales not shown in Gazebo')
                self.gz = None
        self.get_logger().info(f"whale_sim: {len(self.whales)} whale(s), scenario {P['scenario']}, "
                               f"shape {'mesh' if self.mesh is not None else 'ellipse'}, "
                               f"camera {P['camera_hfov_deg']:g} deg")

    def att_cb(self, msg):  # NED/FRD -> ENU/FLU, as mpc_quadrotor
        q = msg.q
        q_enu = np.array([q[0] + q[3], q[1] + q[2], q[1] - q[2], q[0] - q[3]])
        self.attitude = q_enu / np.linalg.norm(q_enu)

    def dart_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'dart_angle_deg':
                a = math.radians(float(prm.value))
                self.darts.dir_body = np.array([math.cos(a), 0.0, -math.sin(a)])
                self.get_logger().info(f'dart launch angle now {float(prm.value):.1f} deg')
            elif prm.name == 'dart_speed':
                self.darts.speed = float(prm.value)
            elif prm.name in ('tether_x', 'tether_y', 'tether_z'):
                self.darts.tether_offset['xyz'.index(prm.name[-1])] = float(prm.value)
        return SetParametersResult(successful=True)

    def rc_cb(self, msg):
        """remora's rule (hud_node): safe while the safety channel is above the threshold; a
        trigger press (channel rising above it) with the safety off fires one dart."""
        c = self.cfg
        ch = msg.channels
        if len(ch) < max(c['dart_safety_channel'], c['dart_trigger_channel']):
            return
        safe = ch[c['dart_safety_channel'] - 1] > c['dart_threshold']
        trigger = ch[c['dart_trigger_channel'] - 1] > c['dart_threshold']
        if trigger and self.trigger_was is False:
            if safe:
                self.get_logger().info('trigger pressed with the safety on: no dart')
            else:
                self.fire_pending += 1
        self.trigger_was = trigger
        sc = c['dart_spool_channel']
        self.spool = len(ch) >= sc and ch[sc - 1] > c['dart_threshold']

    def whale_tris(self, p, radius):
        """[(whale index, world triangles)] of the mesh whales within reach of p."""
        out = []
        if self.mesh is None:
            return out
        for i, w in enumerate(self.whales):
            mp = getattr(w, 'mesh_pose', None)
            if mp is None:
                continue
            reach = radius + 0.6 * self.mesh.length * w.scale
            if math.hypot(p[0] - w.p[0], p[1] - w.p[1]) > reach or p[2] - w.z > reach:
                continue
            V = self.mesh.posed(mp[0], w.p[0], w.p[1], w.z, w.heading, w.pitch, w.scale, mp[1])
            out.append((i, V[self.mesh._all_faces]))
        return out

    def dart_step(self, t):
        if self.darts is None or self.gz is None:
            return
        dt = min(max(t - self.dart_t, 0.0), 0.2) if self.dart_t is not None else 0.0
        self.dart_t = t
        while self.fire_pending:
            self.fire_pending -= 1
            state = self.gz.vehicle_state()
            if state is None:
                self.get_logger().warn('trigger pressed, but no true vehicle pose: no dart')
                continue
            self.darts.fire(t, *state)
        if dt > 0.0:
            state = self.gz.vehicle_state()
            anchor = self.darts.anchor(state[0], state[1]) if state is not None else None
            self.darts.step(dt, self.whale_tris, anchor, self.spool)
        self.gz.update_darts(self.darts.models(), self.darts.poses())
        self.publish_dart_events(t)

    def whale_relation(self, p):
        """(index, distance [m] from p to the whale's centreline, minus its half width, 0..1
        position along it: 0 tail, 1 head, depth [m]) of the nearest whale."""
        best = None
        for i, w in enumerate(self.whales):
            L = (self.mesh.length * w.scale) if self.mesh is not None else w.length
            u = np.array([math.cos(w.heading), math.sin(w.heading)])
            rel = np.array([p[0] - w.p[0], p[1] - w.p[1]])
            s = float(np.clip(rel @ u / L + 0.5, 0.0, 1.0))
            closest = w.p + (s - 0.5) * L * u
            dist = max(0.0, float(np.hypot(*(np.array(p[:2]) - closest))) - 0.1 * L)
            depth = max(0.0, -float(getattr(w, 'z', 0.0)))
            if best is None or dist < best[1]:
                best = (i, dist, s, depth)
        return best

    def publish_dart_events(self, t):
        import json
        while self.darts.events:
            e = self.darts.events.pop(0)
            e['t'] = round(t, 2)
            if e['type'] in ('hit', 'water'):
                rel = self.whale_relation(e['p'])
                if rel is not None:
                    i, dist, s, depth = rel
                    if e['type'] == 'hit':
                        i = e['whale']
                        rel2 = self.whale_relation(e['p'])
                        s = rel2[2] if rel2 and rel2[0] == i else s
                        e['region'] = 'head' if s > 0.67 else 'tail' if s < 0.33 else 'body'
                    else:
                        e['nearest_whale'], e['miss'] = i, round(dist, 2)
                    e['whale_depth'] = round(depth, 2)
            m = self._String()
            m.data = json.dumps(e)
            self.dart_pub.publish(m)

    def pos_cb(self, msg):
        self.position = np.array([msg.y, msg.x, -msg.z])
        self.history.append((msg.timestamp * 1e-6, self.position))

    def gz_step(self):
        """Mirror the whales into Gazebo, extrapolated from the last step for smooth motion."""
        t = self.get_clock().now().nanoseconds * 1e-9
        held = self.held()
        moving = self.last_t is not None and not held
        ahead = min(max(t - self.last_t, 0.0), 0.2) if moving else 0.0
        poses = [(w.p[0] + w.speed * ahead * math.cos(w.heading),
                  w.p[1] + w.speed * ahead * math.sin(w.heading)) for w in self.whales]
        headings = [w.heading + w.turn_rate * ahead for w in self.whales]
        if self.mesh is not None:
            # Spawn once Gazebo shows the vehicle (or after 30 s), before takeoff: loading the
            # actors' clips holds the simulation for a few seconds, harmless while PX4 starts.
            if not self.gz.spawned and t < 30.0 and (not self.gz.connect()
                                                     or self.gz.vehicle_pose() is None):
                return
            foams = puffs = None
            if self.cfg['effects']:
                dt = min(max(t - self.fx_t, 0.0), 0.2) if self.fx_t is not None else 0.0
                self.fx_t = t
                foams = []
                for i, ((x, y), w) in enumerate(zip(poses, self.whales)):
                    foams.append(self.foam[i].step(t, dt, w.surfacing.foam_target(t), x, y,
                                                   w.heading, self.blows.wind))
                    age = w.surfacing.blow_age(t)
                    if age is not None:  # blowhole: ~22 % of the length ahead of the centre
                        d = 0.22 * self.cfg['whale_length'] * w.scale
                        self.blows.spray(i, age, dt, x + d * math.cos(w.heading),
                                         y + d * math.sin(w.heading), 0.3,
                                         self.cfg['whale_length'] * w.scale, w.heading)
                puffs = self.blows.step(dt)
            states = []
            cam = None
            if self.cfg['refraction']:
                vs = self.gz.vehicle_state()
                cam = None if vs is None else vs[0]
            for (x, y), yaw, w in zip(poses, headings, self.whales):
                if t > 0.0:
                    self.vertical(w, t, held)  # at this rate too, for smooth rises and dives
                sw = w.swimming
                _, roll = sw.update(t, 0.0 if not moving else w.speed, w.turn_rate, w.bend,
                                    w.scale)
                z = self.apparent_z(w, x, y, cam) if cam is not None else w.z
                states.append((x, y, z, yaw, w.pitch, roll) + clip_time(self.clip, sw.anim))
            self.gz.update_meshes(t, states, [w.scale for w in self.whales], foams, puffs,
                                  self.blows.size if self.cfg['effects'] else None)
            try:
                self.dart_step(t)
            except Exception as e:  # a dart bug must never take the whales down with it
                import traceback
                self.get_logger().error(f'darts disabled after an error: {e}\n'
                                        + traceback.format_exc())
                self.darts = None
            if self.cfg['spawned_file'] and self.gz.spawned and not getattr(self, 'told', False):
                if (not self.cfg['effects'] or self.gz.fx_ready) and (
                        self.darts is None or self.gz.darts_spawned):
                    open(os.path.expanduser(self.cfg['spawned_file']), 'w').close()
                    self.told = True
                    self.get_logger().info('whale_sim: everything spawned in Gazebo')
        else:
            self.gz.update([(x, y, w.heading, w.length, w.width)
                            for (x, y), w in zip(poses, self.whales)])

    def apparent_z(self, w, x, y, cam):
        """The depth to draw whale w at so the drone camera at cam sees it as dimmed as real
        water would: its top's depth times the path length through the water (1 / sin of the
        viewing elevation), plus the Fresnel transmission loss; a back above the water settles
        until only refraction_back m of it shows from low angles."""
        if self.mesh is None:
            return w.z
        top = getattr(self, '_whale_top', None)
        if top is None:  # height of the body's top above its origin, per unit scale
            V = self.mesh.posed(0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)
            top = self._whale_top = float(V[:, 2].max())
        z_top = w.z + top * w.scale
        horiz = math.hypot(x - cam[0], y - cam[1])
        sin_e = max(cam[2] - min(z_top, 0.0), 0.01) / math.hypot(horiz, cam[2] - min(z_top, 0.0))
        f = min(1.0 / max(sin_e, 1e-3), self.cfg['refraction_max'])
        if z_top < 0.0:  # submerged
            cos_i = sin_e                               # incidence from the vertical
            sin_t = math.sqrt(max(0.0, 1 - cos_i * cos_i)) / 1.33
            cos_t = math.sqrt(1 - sin_t * sin_t)
            rs = ((cos_i - 1.33 * cos_t) / (cos_i + 1.33 * cos_t)) ** 2
            rp = ((cos_t - 1.33 * cos_i) / (cos_t + 1.33 * cos_i)) ** 2
            T = max(1.0 - 0.5 * (rs + rp), 1e-3)        # unpolarised Fresnel transmission
            push = (f - 1.0) * (-z_top) - math.log(T) * 1.0  # ~1 m e-folding in the layers
        else:            # back out of the water: settle, keeping refraction_back m showing
            push = max(0.0, z_top - self.cfg['refraction_back']) * (1.0 - sin_e)
        return w.z - push

    def vertical(self, w, t, held):
        """Update a mesh whale's depth, pitch and dive bend for sim time t."""
        if not held:
            w.z, w.pitch, w.bend = w.surfacing.update(t)
        else:
            w.z = -self.cfg['cruise_depth'] * w.scale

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
            for w in self.whales:  # (mothers before their calves)
                if w.mother is None:
                    w.step(dt, cfg)
                else:
                    w.follow(dt, cfg, t)
        if self.mesh is not None:
            res = float(self.cfg['resolution'])
            for w in self.whales:
                self.vertical(w, t, held)
                pose, roll = w.swimming.update(t, 0.0 if held else w.speed, w.turn_rate, w.bend,
                                               w.scale)
                w.mesh_pose = (pose, roll)  # for the darts' hit test
                w.footprint = self.mesh.footprint(pose, w.p[0], w.p[1], w.z, w.heading, w.pitch,
                                                  w.scale, res, float(self.cfg['visible_depth']),
                                                  roll)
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
            if self.mesh is None:
                grid[seen & w.contains(Xt, Yt)] = 100
            elif w.footprint is not None:
                x0, y0, fp = w.footprint
                j = np.floor((Xt - x0) / res).astype(int)
                i = np.floor((Yt - y0) / res).astype(int)
                ok = seen & (i >= 0) & (j >= 0) & (i < fp.shape[0]) & (j < fp.shape[1])
                hit = np.zeros_like(ok)
                hit[ok] = fp[i[ok], j[ok]]
                grid[hit] = 100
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
            m.scale.x = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = 0.4, 0.4, 0.5, 0.5
            m.pose.orientation.w = 1.0
            if self.mesh is None:
                m.type = Marker.LINE_STRIP
                m.points = [_point(x, y, 0.01) for x, y in w.outline() + offset]
            else:  # edge cells of the exposed back (none while it is under)
                m.type = Marker.POINTS
                m.scale.y = 0.04
                if w.footprint is not None:
                    x0, y0, fp = w.footprint
                    res = float(self.cfg['resolution'])
                    edge = fp & ~binary_erosion(fp)
                    i, j = np.nonzero(edge)
                    m.points = [_point(x0 + (b + 0.5) * res + offset[0],
                                       y0 + (a + 0.5) * res + offset[1], 0.01)
                                for a, b in zip(i, j)]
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
