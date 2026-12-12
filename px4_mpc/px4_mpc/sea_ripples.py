#!/usr/bin/env python
"""Moving ripples on the sea world's surface.

Gazebo can't animate a texture, so, as for the foam and blows (whale_effects), the animation is
a set of pre-made frames swapped in turn: `frames` copies of the sea's water surface, each with
its own ripple normal map, all spawned once and parked out of sight; one at a time is moved
into place, cycling at frames / period per second. The static surface (model sea_water) is
parked once the frames are in.

The frames are one loop of a real wind-ripple field: a spectrum of waves 0.25-4 m long (mostly
downwind, some across), each moving at its own speed (capillary-gravity dispersion, so short
ripples run faster than long ones), its frequency rounded so the loop closes after `period` s.
Same tile (20 m, 1024 px) and mean slope (11 deg) as the static map, so the glitter path looks
as before, but it now moves. Frames are generated once (a few seconds) into cache_dir, keyed by
the settings.

ready_file, if set, is created once the frames are spawned (auto_fly.sh waits for it: loading
the textures stalls Gazebo's rendering briefly).
"""
import hashlib
import math
import os
import time

os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402

from gz.transport13 import Node as GzNode  # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory  # noqa: E402
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V  # noqa: E402
from gz.msgs10.pose_pb2 import Pose  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402

PARK = (2e4, 2e4, -100.0)

FRAME_SDF = """<sdf version="1.9"><model name="{name}">
  <static>true</static>
  <pose>{x} {y} {z} 0 0 0</pose>
  <link name="link">
    <visual name="water">
      <cast_shadows>false</cast_shadows>
      <transparency>0.35</transparency>
      <geometry><mesh><uri>model://sea_surface/meshes/sea.obj</uri></mesh></geometry>
      <material>
        <ambient>0.6 0.7 0.8 1</ambient>
        <diffuse>0.9 0.95 1 1</diffuse>
        <specular>0.3 0.3 0.3 1</specular>
        <pbr><metal>
          <albedo_map>model://sea_surface/materials/textures/water.png</albedo_map>
          <normal_map>{normal}</normal_map>
          <roughness>0.15</roughness>
          <metalness>0.0</metalness>
        </metal></pbr>
      </material>
    </visual>
  </link>
</model></sdf>"""


def ripple_frames(frames, period, n=1024, tile=20.0, slope_deg=11.2, wind_deg=0.0, seed=3,
                  lmin=0.25, lmax=4.0):
    """Yield (n, n, 3) uint8 tangent-space normal maps, one loop of a moving ripple field."""
    rng = np.random.default_rng(seed)
    k1 = 2 * np.pi * np.fft.fftfreq(n, d=tile / n)
    kx, ky = np.meshgrid(k1, k1)
    k = np.hypot(kx, ky)
    k[0, 0] = 1e-9
    band = np.exp(-((2 * np.pi / lmax) / k) ** 4) * np.exp(-(k / (2 * np.pi / lmin)) ** 4)
    w = math.radians(wind_deg)
    c = (kx * math.cos(w) + ky * math.sin(w)) / k
    spread = np.where(c > 0, c ** 2, 0.15 * c ** 2) + 0.05   # mostly downwind, some across/back
    amp = np.sqrt(band * spread * k ** -3.5)
    h0 = amp * (rng.normal(size=k.shape) + 1j * rng.normal(size=k.shape))
    omega = np.sqrt(9.81 * k + 7.4e-5 * k ** 3)               # capillary-gravity dispersion
    omega = 2 * np.pi * np.maximum(1, np.round(omega * period / (2 * np.pi))) / period
    h0[0, 0] = 0
    # each wave travels along +k: h(x, t) = Re sum h0 e^{i(k.x - w t)}
    scale = None
    for f in range(frames):
        t = period * f / frames
        hk = h0 * np.exp(-1j * omega * t)
        sx = np.real(np.fft.ifft2(1j * kx * hk))
        sy = np.real(np.fft.ifft2(1j * ky * hk))
        if scale is None:  # the same slope scale for every frame: mean slope = slope_deg
            s = np.hypot(sx, sy)
            lo, hi = 0.0, 10.0 / max(s.mean(), 1e-12)
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if np.degrees(np.arctan(mid * s)).mean() < slope_deg:
                    lo = mid
                else:
                    hi = mid
            scale = 0.5 * (lo + hi)
        nx, ny = -scale * sx, -scale * sy
        norm = np.sqrt(nx * nx + ny * ny + 1)
        img = np.stack([nx / norm, ny / norm, 1 / norm], axis=-1)
        # rows top-down = v from 1 to 0 (image convention): flip y so the map isn't mirrored
        yield np.clip((img[::-1] + 1) * 127.5, 0, 255).astype(np.uint8)


class SeaRipples(Node):
    def __init__(self):
        super().__init__('sea_ripples')
        P = {
            'world': 'sea', 'frames': 36, 'period': 3.0, 'resolution': 1024, 'tile': 20.0,
            'slope_deg': 11.2, 'wind_deg': 30.0, 'seed': 3, 'static_model': 'sea_water',
            'cache_dir': '~/px4_ws/.cache/sea_ripples', 'ready_file': '',
        }
        for k, v in P.items():
            P[k] = self.declare_parameter(k, v).value
        self.P = P
        self.gz = GzNode()
        self.paths = self.generate()
        self.names = [f'sea_ripple_{i}' for i in range(len(self.paths))]
        self.shown = None
        self.spawned = False
        self.t0 = time.monotonic()
        self.create_timer(P['period'] / P['frames'], self.tick)

    def generate(self):
        P = self.P
        key = hashlib.sha1(repr((P['frames'], P['period'], P['resolution'], P['tile'],
                                 P['slope_deg'], P['wind_deg'], P['seed'], 2)).encode()
                           ).hexdigest()[:10]
        d = os.path.join(os.path.expanduser(P['cache_dir']), key)
        paths = [os.path.join(d, f'ripple_{i:02d}.png') for i in range(P['frames'])]
        if all(os.path.exists(p) for p in paths):
            return paths
        from PIL import Image
        os.makedirs(d, exist_ok=True)
        t = time.monotonic()
        self.get_logger().info(f'generating {P["frames"]} ripple frames into {d}...')
        for p, img in zip(paths, ripple_frames(P['frames'], P['period'], P['resolution'],
                                              P['tile'], P['slope_deg'], P['wind_deg'],
                                              P['seed'])):
            Image.fromarray(img).save(p + '.tmp.png', compress_level=1)
            os.replace(p + '.tmp.png', p)
        self.get_logger().info(f'ripple frames ready ({time.monotonic() - t:.0f} s)')
        return paths

    def spawn(self):
        req = EntityFactory_V()
        for i, (name, path) in enumerate(zip(self.names, self.paths)):
            f = req.data.add()
            x, y, z = (0.0, 0.0, 0.0) if i == 0 else PARK
            f.name, f.allow_renaming = name, False
            f.sdf = FRAME_SDF.format(name=name, normal=path, x=x, y=y, z=z)
        ok, rep = self.gz.request(f'/world/{self.P["world"]}/create_multiple', req,
                                  EntityFactory_V, Boolean, 20000)
        if not (ok and rep.data):
            self.get_logger().warn('could not spawn the ripple frames yet; retrying')
            return False
        self.shown = 0
        # the static surface goes once the frames are in (they load in a moment)
        time.sleep(2.0)
        self.set_poses([(self.P['static_model'], PARK)])
        self.get_logger().info(f'{len(self.names)} ripple frames spawned: the sea moves')
        if self.P['ready_file']:
            open(os.path.expanduser(self.P['ready_file']), 'w').close()
        return True

    def set_poses(self, items):
        req = Pose_V()
        for name, (x, y, z) in items:
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.w = 1.0
        self.gz.request(f'/world/{self.P["world"]}/set_pose_vector', req, Pose_V, Boolean, 1000)

    def tick(self):
        if not self.spawned:
            self.spawned = self.spawn()
            return
        n = len(self.names)
        i = int((time.monotonic() - self.t0) * n / self.P['period']) % n
        if i == self.shown:
            return
        self.set_poses([(self.names[self.shown], PARK), (self.names[i], (0.0, 0.0, 0.0))])
        self.shown = i


def main(args=None):
    rclpy.init(args=args)
    node = SeaRipples()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
