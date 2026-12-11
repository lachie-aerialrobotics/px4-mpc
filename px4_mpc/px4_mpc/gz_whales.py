"""Gazebo side of whale_sim: shows the simulated whales in Gazebo and reads the vehicle's true pose.

whale_sim stays the single source of truth for the whales. This module only mirrors them into
Gazebo over gz-transport (no Gazebo plugin), through /world/<w>/create and one
/world/<w>/set_pose_vector call per update. All models are static with no collision, so the
vehicle can't hit them.
  - mesh whales (update_meshes): one model per whale and bend level, whale_<i>_<k>, showing the
    bend_<k>.obj written by whale_mesh.WhaleMesh.write_obj (set_meshes), spawned the first time
    that level is needed; the whale's current level is posed, the others are parked 100 m under
    the surface. (Gazebo can't deform a static mesh, and its skeletal actors crashed Ogre.)
  - ellipsoid whales (update): one grey ellipsoid per whale, sunk so that its waterline ellipse
    is the whale's exposed back (the ellipse whale_sim uses for the masks);
  - whale effects (update_meshes' effects): white water (a foam quad around the exposed back,
    light or heavy) and blows (a spray column at the blowhole, in 3 stages that rise and thin out),
    textured models from the whale_effects model, spawned when first needed and parked under the
    sea floor when not shown, like the bend levels;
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

# gz-msgs10's Python code needs the pure-Python protobuf backend with the newer protobuf in
# ~/.local (see gz_clock_bridge.py). Must be set before anything imports protobuf.
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

try:
    from gz.transport13 import Node as GzNode, SubscribeOptions
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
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


# White water and blows (whale_effects model; see its generate.py). Gazebo uses texture alpha as
# a cutout, so both are dithered clumps; the slight self-glow keeps them white like real foam.
FOAM_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>0 0 -100 0 0 0</pose>
    <link name="l">
      <visual name="foam">
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://whale_effects/meshes/foam.obj</uri><scale>{s:.4f} {s:.4f} 1</scale></mesh></geometry>
        <material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><emissive>0.5 0.5 0.5 1</emissive>
          <pbr><metal><albedo_map>model://whale_effects/materials/textures/foam_{kind}.png</albedo_map>
            <roughness>0.9</roughness></metal></pbr></material>
      </visual>
    </link>
  </model>
</sdf>"""
BLOW_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>0 0 -100 0 0 0</pose>
    <link name="l">
      <visual name="blow">
        <cast_shadows>false</cast_shadows>
        <transparency>{tr:.2f}</transparency>
        <geometry><mesh><uri>model://whale_effects/meshes/blow.obj</uri><scale>{s:.4f} {s:.4f} {s:.4f}</scale></mesh></geometry>
        <material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><emissive>0.45 0.45 0.45 1</emissive>
          <double_sided>true</double_sided>
          <pbr><metal><albedo_map>model://whale_effects/materials/textures/blow.png</albedo_map>
            <roughness>1</roughness></metal></pbr></material>
      </visual>
    </link>
  </model>
</sdf>"""
# blow stages: (transparency, lift [m], size factor): dense column, then rising and thinning out
BLOW_STAGES = ((0.3, 0.0, 1.0), (0.55, 0.9, 1.15), (0.78, 1.8, 1.3))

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
        self.fx_spawned = set()  # effect model names
        self.fx_shown = {}       # whale index -> set of effect model names currently posed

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

    def _spawn_mesh(self, i, k, scale, pose):
        name = f'whale_{i}_{k:02d}'
        x, y, z, yaw, pitch = pose
        req = EntityFactory()
        req.sdf = MESH_SDF.format(name=name, uri='file://' + self.meshes[k], s=scale,
                                  x=x, y=y, z=z, yaw=yaw, pitch=pitch)
        req.name = name
        req.allow_renaming = False
        self.node.request(f'/world/{self.world}/create', req, EntityFactory, Boolean, 2000)
        self.levels.setdefault(i, set()).add(k)
        self.spawned.add(i)

    def _spawn_fx(self, name, sdf):
        req = EntityFactory()
        req.sdf = sdf
        req.name = name
        req.allow_renaming = False
        self.node.request(f'/world/{self.world}/create', req, EntityFactory, Boolean, 2000)
        self.fx_spawned.add(name)

    def update_meshes(self, whales, effects=None):
        """whales: list of (x, y, z, yaw, pitch, bend level, scale), Gazebo world frame.
        effects (optional, per whale): (foam, blow): foam None | 'light' | 'heavy', posed at the
        whale's x, y, yaw on the water; blow None | (stage 0..2, x, y, z, size) at the blowhole."""
        if not self.meshes or not self.connect():
            return
        req = Pose_V()

        def add(name, x, y, z, yaw, pitch):
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
            p.orientation.w, p.orientation.x = cy * cp, -sy * sp
            p.orientation.y, p.orientation.z = cy * sp, sy * cp
        for i, (x, y, z, yaw, pitch, k, scale) in enumerate(whales):
            if k not in self.levels.get(i, ()):
                self._spawn_mesh(i, k, scale, (x, y, z, yaw, pitch))
            add(f'whale_{i}_{k:02d}', x, y, z, yaw, pitch)
            old = self.shown.get(i)
            if old is not None and old != k:
                add(f'whale_{i}_{old:02d}', x, y, -100.0, yaw, 0.0)
            self.shown[i] = k
        for i, fx in enumerate(effects or ()):
            x, y, _, yaw, _, _, scale = whales[i]
            foam, blow = fx
            show = set()
            if foam:
                name = f'foam_{i}_{foam}'
                if name not in self.fx_spawned:
                    self._spawn_fx(name, FOAM_SDF.format(name=name, s=scale, kind=foam))
                add(name, x, y, 0.03, yaw, 0.0)
                show.add(name)
            if blow:
                stage, bx, by, bz, size = blow
                name = f'blow_{i}_{stage}'
                tr, lift, grow = BLOW_STAGES[stage]
                if name not in self.fx_spawned:
                    self._spawn_fx(name, BLOW_SDF.format(name=name, s=size * grow, tr=tr))
                add(name, bx, by, bz + lift, 0.0, 0.0)
                show.add(name)
            for name in self.fx_shown.get(i, set()) - show:
                add(name, x, y, -100.0, 0.0, 0.0)
            self.fx_shown[i] = show
        self.node.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)
