"""Gazebo side of whale_sim: shows the simulated whales in Gazebo and reads the vehicle's true pose.

whale_sim stays the single source of truth for the whales. This module only mirrors them into
Gazebo over gz-transport, through /world/<w>/create(_multiple), /world/<w>/set_pose_vector and
the WhaleActors Gazebo system (PX4 gz_plugins/whale_actors, loaded from PX4's server.config).
Nothing collides, so the vehicle can't hit the whales.
  - mesh whales (update_meshes): one Gazebo actor per whale, whale_<i>, skinned with the glb
    whale_actor.write_actor_glb wrote for its size (set_actors), all spawned in one
    create_multiple call the first time. Each update publishes every whale's pose and clip time
    (whale_actor.clip_time: base, offset, period, rate) on ACTOR_TOPIC; WhaleActors interpolates
    the poses and advances the clip times every simulation step, so the whales move and swim
    smoothly.
  - ellipsoid whales (update): one grey ellipsoid per whale, sunk so that its waterline ellipse
    is the whale's exposed back (the ellipse whale_sim uses for the masks);
  - whale effects (update_meshes' foams and puffs, from whale_effects.py): white water (foam
    quads around the exposed back, one model per whale, level and boil phase) and blows (a pool
    of spray puffs, one model per slot and level), textured from the whale_effects model; all
    spawned in one create_multiple call the first time, then posed or parked (PARK);
  - subscribes /world/<w>/dynamic_pose/info (moving entities only, so small) for the vehicle
    model's true pose (Gazebo world = ENU), which whale_sim needs to project masks the way a
    real camera would: from the true pose, expressed in the EKF's (drifting) frame.

Everything is optional: without the gz Python bindings or a running world, whale_sim works
exactly as before (masks from the EKF pose, nothing in Gazebo).
"""

import math
import os
import re
import threading
import time

import numpy as np

from px4_mpc.whale_effects import FOAM_LEVELS, FOAM_PHASES, PUFF_GROW, PUFF_LEVELS

# gz-msgs10's Python code needs the pure-Python protobuf backend with the newer protobuf in
# ~/.local (see gz_clock_bridge.py). Must be set before anything imports protobuf.
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

try:
    from gz.transport13 import Node as GzNode, SubscribeOptions
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    HAVE_GZ = True
except Exception:  # ImportError, or protobuf version trouble
    HAVE_GZ = False

# Whale body: ellipsoid whose waterline cut is the exposed ellipse. WATERLINE = waterline semi-axis
# / ellipsoid semi-axis; the centre then sits DEPTH = sqrt(1 - WATERLINE^2) vertical semi-axes deep.
WATERLINE = 0.8
DEPTH = math.sqrt(1.0 - WATERLINE ** 2)
HEIGHT_PER_WIDTH = 0.5  # vertical semi-axis per exposed width (2 m wide -> 1 m, 0.4 m above water)

WHALE_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="body">
      <visual name="body">
        <cast_shadows>false</cast_shadows>
        <geometry><ellipsoid><radii>{a:.3f} {b:.3f} {c:.3f}</radii></ellipsoid></geometry>
        <material>
          <ambient>0.10 0.11 0.12 1</ambient>
          <diffuse>0.14 0.15 0.17 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


# White water and blows (whale_effects model; see its generate.py and whale_effects.py). Gazebo
# uses texture alpha as a cutout, so both are dithered clumps; the slight self-glow keeps them
# white like real foam.
SDF_WRAP = '<?xml version="1.0"?>\n<sdf version="1.9">\n  {}\n</sdf>'
FOAM_SDF = """<model name="{name}">
    <static>true</static>
    <pose>2e4 2e4 -100 0 0 0</pose>
    <link name="l">
      <visual name="foam">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://whale_effects/meshes/foam.obj</uri><scale>{s:.4f} {s:.4f} 1</scale></mesh></geometry>
        <material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><emissive>0.5 0.5 0.5 1</emissive>
          <pbr><metal><albedo_map>model://whale_effects/materials/textures/foam_{k}_{p}.png</albedo_map>
            <roughness>0.9</roughness></metal></pbr></material>
      </visual>
    </link>
  </model>"""
PUFF_SDF = """<model name="{name}">
    <static>true</static>
    <pose>2e4 2e4 -100 0 0 0</pose>
    <link name="l">
      <visual name="puff">
        <cast_shadows>false</cast_shadows>
        <transparency>0.2</transparency>
        <geometry><mesh><uri>model://whale_effects/meshes/puff.obj</uri><scale>{s:.3f} {s:.3f} {s:.3f}</scale></mesh></geometry>
        <material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><emissive>0.45 0.45 0.45 1</emissive>
          <double_sided>true</double_sided>
          <pbr><metal><albedo_map>model://whale_effects/materials/textures/puff_{k}.png</albedo_map>
            <roughness>1</roughness></metal></pbr></material>
      </visual>
    </link>
  </model>"""

PARK = (2.0e4, 2.0e4, -100.0)  # where unshown models wait: beyond every camera's far clip

ACTOR_TOPIC = '/whale_sim/actors'  # WhaleActors' default topic
ACTOR_SDF = """<actor name="{name}">
    <pose>2e4 2e4 -100 0 0 0</pose>
    <skin><filename>{glb}</filename></skin>
    <animation name="swim"><filename>{glb}</filename><interpolate_x>false</interpolate_x></animation>
    <script><loop>true</loop><auto_start>true</auto_start></script>
  </actor>"""


class GzWhales:
    def __init__(self, world='', model='auto', logger=None):
        self.world = world
        self.model_re = re.compile(r'^(x500|tricopter)\w*_\d+$' if model in ('', 'auto')
                                   else '^' + re.escape(model) + '$')
        self.log = logger
        self.node = GzNode() if HAVE_GZ else None
        self.spawned = set()
        self.depth = {}  # whale index -> centre depth below the surface
        self.lock = threading.Lock()
        self.vehicle = None  # (x, y, z, yaw, sim time, wall time) true pose, ENU
        self.vehicle_q = None  # (w, x, y, z) true attitude, body FLU -> world ENU
        self.vehicle_v = np.zeros(3)  # true velocity (smoothed differences), ENU
        self.darts_spawned = False
        self.subscribed = False
        self.next_try = 0.0
        self.actors = []      # whale index -> actor glb path (mesh whales)
        self.actor_pub = None
        self.fx_ready = False
        self.fx_shown = {}       # ('foam', whale) / ('puff', slot) -> model name currently posed

    @property
    def available(self):
        return self.node is not None

    def _info(self, text):
        if self.log:
            self.log.info(text)

    def connect(self):
        """Find the world and subscribe its poses; retried until Gazebo is up. True when ready."""
        if not self.available:
            return False
        if self.subscribed:
            return True
        if time.monotonic() < self.next_try:
            return False
        self.next_try = time.monotonic() + 2.0
        if not self.world:
            for topic in self.node.topic_list():
                m = re.match(r'^/world/([^/]+)/clock$', topic)
                if m:
                    self.world = m.group(1)
                    break
            if not self.world:
                return False
        # Throttled: every message is parsed by pure-Python protobuf (slow), and Gazebo sends one
        # per physics step.
        opts = SubscribeOptions()
        opts.msgs_per_sec = 25
        self.subscribed = self.node.subscribe(Pose_V, f'/world/{self.world}/dynamic_pose/info',
                                              self._pose_cb, opts)
        if self.subscribed:
            self._info(f'whale_sim: Gazebo world "{self.world}" found; whales shown in Gazebo')
        return self.subscribed

    def _pose_cb(self, msg):
        for pose in msg.pose:
            if self.model_re.match(pose.name):
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    first = self.vehicle is None
                    stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
                    old = self.vehicle
                    self.vehicle = (pose.position.x, pose.position.y, pose.position.z, yaw,
                                    stamp, time.monotonic())
                    self.vehicle_q = (q.w, q.x, q.y, q.z)
                    if old is not None and stamp - old[4] > 1e-3:
                        v = (np.array(self.vehicle[:3]) - np.array(old[:3])) / (stamp - old[4])
                        self.vehicle_v += 0.5 * (v - self.vehicle_v)
                if first:
                    self._info(f'whale_sim: true vehicle pose from Gazebo model "{pose.name}"')
                return

    def vehicle_pose(self, max_age=1.0):
        """True vehicle (x, y, z, yaw, sim time) in the Gazebo world (ENU), or None if stale."""
        with self.lock:
            v = self.vehicle
        if v is None or time.monotonic() - v[5] > max_age:
            return None
        return v[:5]

    def vehicle_state(self, max_age=1.0):
        """True (position, body FLU -> ENU rotation matrix, velocity), or None if stale."""
        with self.lock:
            v, q, vel = self.vehicle, self.vehicle_q, self.vehicle_v.copy()
        if v is None or q is None or time.monotonic() - v[5] > max_age:
            return None
        w, x, y, z = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        return np.array(v[:3]), R, vel

    # -- darts (darts.py) ----------------------------------------------------------------------
    def update_darts(self, names_sdf, poses):
        """names_sdf: [(name, sdf)] of the dart pool (spawned parked, once); poses: darts.poses()."""
        if not self.connect():
            return
        if not self.darts_spawned:
            req = EntityFactory_V()
            for name, sdf in names_sdf:
                f = req.data.add()
                f.name, f.sdf, f.allow_renaming = name, SDF_WRAP.format(sdf), False
            self.node.request(f'/world/{self.world}/create_multiple', req, EntityFactory_V,
                              Boolean, 5000)
            self.darts_spawned = True
        if not poses:
            return
        req = Pose_V()
        for name, x, y, z, yaw, pitch, roll in poses:
            if x is None:
                x, y, z = PARK
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            cr, sr = math.cos(roll / 2), math.sin(roll / 2)
            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            p.orientation.w = cr * cp * cy + sr * sp * sy
            p.orientation.x = sr * cp * cy - cr * sp * sy
            p.orientation.y = cr * sp * cy + sr * cp * sy
            p.orientation.z = cr * cp * sy - sr * sp * cy
        self.node.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)

    def _spawn(self, i, length, width):
        a, b = 0.5 * length / WATERLINE, 0.5 * width / WATERLINE
        c = HEIGHT_PER_WIDTH * width
        name = f'whale_{i}'
        req = EntityFactory()
        req.sdf = WHALE_SDF.format(name=name, a=a, b=b, c=c)
        req.name = name
        req.allow_renaming = False
        ok, _ = self.node.request(f'/world/{self.world}/create', req, EntityFactory, Boolean, 2000)
        # A failure is usually a whale left from an earlier whale_sim in the same Gazebo: reuse it
        self.spawned.add(i)
        self.depth[i] = DEPTH * c
        return ok

    def update(self, whales):
        """whales: list of (x, y, heading, length, width) in the Gazebo world frame."""
        if not self.connect():
            return
        for i, (_, _, _, length, width) in enumerate(whales):
            if i not in self.spawned:
                self._spawn(i, length, width)
        req = Pose_V()
        for i, (x, y, heading, _, _) in enumerate(whales):
            p = req.pose.add()
            p.name = f'whale_{i}'
            p.position.x, p.position.y, p.position.z = x, y, -self.depth[i]
            p.orientation.z, p.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        self.node.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)

    # -- mesh whales ---------------------------------------------------------------------------
    def set_actors(self, glb_paths):
        self.actors = list(glb_paths)

    def _spawn_actors(self):
        """Every whale's actor, parked until WhaleActors poses it, in one call."""
        req = EntityFactory_V()
        for i, path in enumerate(self.actors):
            f = req.data.add()
            f.name = f'whale_{i}'
            f.sdf = SDF_WRAP.format(ACTOR_SDF.format(name=f.name, glb=path))
            f.allow_renaming = False
            self.spawned.add(i)
        ok, _ = self.node.request(f'/world/{self.world}/create_multiple', req, EntityFactory_V,
                                  Boolean, 20000)
        self._info(f'whales: {len(req.data)} actors spawned' if ok else
                   'whales: spawning the actors failed')
        self.actor_pub = self.node.advertise(ACTOR_TOPIC, Pose_V)

    def _spawn_fx(self, scales, puff_sizes):
        """All effect models, parked, in one call: foam_<whale>_<level>_<phase> and
        puff_<slot>_<level>."""
        req = EntityFactory_V()
        for i, scale in enumerate(scales):
            for k in range(1, FOAM_LEVELS + 1):
                for p in range(FOAM_PHASES):
                    f = req.data.add()
                    f.name = f'foam_{i}_{k}_{p}'
                    f.sdf = SDF_WRAP.format(FOAM_SDF.format(name=f.name, s=scale, k=k, p=p))
                    f.allow_renaming = False
        for j, size in enumerate(puff_sizes):
            for k in range(PUFF_LEVELS):
                f = req.data.add()
                f.name = f'puff_{j}_{k}'
                f.sdf = SDF_WRAP.format(PUFF_SDF.format(name=f.name, s=size * PUFF_GROW[k], k=k))
                f.allow_renaming = False
        ok, _ = self.node.request(f'/world/{self.world}/create_multiple', req, EntityFactory_V,
                                  Boolean, 5000)
        self._info(f'whale effects: {len(req.data)} models spawned' if ok else
                   'whale effects: spawning failed, none shown')
        self.fx_ready = True

    def update_meshes(self, t, whales, scales, foams=None, puffs=None, puff_sizes=None):
        """t: sim time of the states; whales: list of (x, y, z, yaw, pitch, roll, base, offset,
        period, rate), Gazebo world frame (the last four: whale_actor.clip_time); scales:
        per whale (fixed). Effects (whale_effects.py), optional: foams, per whale None |
        (x, y, yaw, level, phase); puffs, per pool slot None | (x, y, z, level); puff_sizes, per
        slot (fixed)."""
        if not self.actors or not self.connect():
            return
        req = Pose_V()

        def add(name, x, y, z, yaw, pitch, roll=0.0):
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            cr, sr = math.cos(roll / 2), math.sin(roll / 2)
            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            p.orientation.w = cr * cp * cy + sr * sp * sy
            p.orientation.x = sr * cp * cy - cr * sp * sy
            p.orientation.y = cr * sp * cy + sr * cp * sy
            p.orientation.z = cr * cp * sy - sr * sp * cy
        if not self.spawned:
            self._spawn_actors()
        for i, (x, y, z, yaw, pitch, roll, base, offset, period, rate) in enumerate(whales):
            add(f'whale_{i}', x, y, z, yaw, pitch, roll)
            d = req.pose[-1].header.data.add()
            d.key = 's'
            d.value.extend([f'{base:.5f}', f'{offset:.5f}', f'{period:.5f}', f'{rate:.5f}'])
        req.header.stamp.sec = int(t)
        req.header.stamp.nsec = int(round((t - int(t)) * 1e9))
        self.actor_pub.publish(req)
        req = Pose_V()
        if foams is not None and puffs is not None:
            if not self.fx_ready:
                self._spawn_fx(scales, puff_sizes)
            items = [(('foam', i), None if f is None else
                      (f'foam_{i}_{f[3]}_{f[4]}', f[0], f[1], 0.03, f[2])) for i, f in enumerate(foams)]
            items += [(('puff', j), None if q is None else (f'puff_{j}_{q[3]}', q[0], q[1], q[2], 0.0))
                      for j, q in enumerate(puffs)]
            for key, show in items:
                old = self.fx_shown.get(key)
                if show is not None:
                    add(show[0], show[1], show[2], show[3], show[4], 0.0)
                if old is not None and (show is None or old != show[0]):
                    add(old, *PARK, 0.0, 0.0)
                self.fx_shown[key] = None if show is None else show[0]
        if req.pose:
            self.node.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)
