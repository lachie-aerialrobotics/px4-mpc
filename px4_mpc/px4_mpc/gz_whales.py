"""Gazebo side of whale_sim: shows the simulated whales in Gazebo and reads the vehicle's true pose.

whale_sim stays the single source of truth for the whales. This module only mirrors them into
Gazebo over gz-transport (no Gazebo plugin), through /world/<w>/create and one
/world/<w>/set_pose_vector call per update. All models are static with no collision, so the
vehicle can't hit them.
  - mesh whales (update_meshes): one model per whale and baked pose (swim phases x turn bends,
    and dive bends), whale_<i>_<k>, showing the pose_<k>.obj written by
    whale_mesh.WhaleMesh.write_obj (set_meshes), all spawned in one create_multiple call the
    first time; the whale's current pose is posed, the others are parked out of sight (PARK, far
    outside every camera's view, so they aren't even drawn). (Gazebo can't deform a static mesh,
    and its skeletal actors crashed Ogre.)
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

MESH_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>{x:.3f} {y:.3f} {z:.3f} 0 {pitch:.4f} {yaw:.4f}</pose>
    <link name="body">
      <visual name="body">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>{uri}</uri><scale>{s:.4f} {s:.4f} {s:.4f}</scale></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>"""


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
        self.subscribed = False
        self.next_try = 0.0
        self.meshes = []      # bend level -> OBJ path (mesh whales)
        self.shown = {}       # whale index -> bend level currently posed
        self.levels = {}      # whale index -> set of spawned bend levels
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
                    self.vehicle = (pose.position.x, pose.position.y, pose.position.z, yaw,
                                    stamp, time.monotonic())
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
    def set_meshes(self, obj_paths):
        self.meshes = list(obj_paths)

    def _spawn_meshes(self, scales):
        """Every pose of every whale, parked, in one call (lazily spawning them one by one while
        flying made Gazebo stutter on each new mesh)."""
        req = EntityFactory_V()
        for i, scale in enumerate(scales):
            for k, path in enumerate(self.meshes):
                f = req.data.add()
                f.name = f'whale_{i}_{k:02d}'
                f.sdf = MESH_SDF.format(name=f.name, uri='file://' + path, s=scale, x=PARK[0],
                                        y=PARK[1], z=PARK[2], yaw=0.0, pitch=0.0)
                f.allow_renaming = False
            self.levels[i] = set(range(len(self.meshes)))
            self.spawned.add(i)
        t0 = time.time()
        ok, _ = self.node.request(f'/world/{self.world}/create_multiple', req, EntityFactory_V,
                                  Boolean, 20000)
        self._info(f'whales: {len(req.data)} pose models spawned in {time.time() - t0:.1f} s'
                   if ok else 'whales: spawning the pose models failed')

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

    def update_meshes(self, whales, foams=None, puffs=None, puff_sizes=None):
        """whales: list of (x, y, z, yaw, pitch, pose index, scale[, roll]), Gazebo world frame.
        Effects (whale_effects.py), optional: foams, per whale None | (x, y, yaw, level, phase);
        puffs, per pool slot None | (x, y, z, level); puff_sizes, per slot (fixed)."""
        if not self.meshes or not self.connect():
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
            self._spawn_meshes([w[6] for w in whales])
        for i, w in enumerate(whales):
            x, y, z, yaw, pitch, k = w[:6]
            add(f'whale_{i}_{k:02d}', x, y, z, yaw, pitch, w[7] if len(w) > 7 else 0.0)
            old = self.shown.get(i)
            if old is not None and old != k:
                add(f'whale_{i}_{old:02d}', *PARK, 0.0, 0.0)
            self.shown[i] = k
        if foams is not None and puffs is not None:
            if not self.fx_ready:
                self._spawn_fx([w[6] for w in whales], puff_sizes)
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
        self.node.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)
