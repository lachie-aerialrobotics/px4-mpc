"""Gazebo side of whale_sim: shows the simulated whales in Gazebo and reads the vehicle's true pose.

whale_sim stays the single source of truth for the whales. This module only mirrors them into
Gazebo over gz-transport (no Gazebo plugin):
  - spawns one model per whale through /world/<w>/create: a grey ellipsoid with no collision, so
    the vehicle can't hit it, sunk so that its waterline ellipse is the whale's exposed back
    (the length x width ellipse whale_sim uses for the masks);
  - moves them all with one /world/<w>/set_pose_vector call per update;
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
