#!/usr/bin/env python
"""Lighting for the sea world: a random sun and sky per run, constant during it.

Sets the world's directional light (sunUTC) through Gazebo's /world/<w>/light_config service
(no plugin) once at startup, then leaves it alone (changing it while running made the lighting
flicker):
  * sun: elevation drawn in sun_elevation_min..max deg, azimuth in sun_azimuth_deg +/-
    sun_azimuth_sweep_deg / 2; the light warms (more red / yellow) when the sun is low;
  * cloud cover c drawn in cloud_min..cloud_max: cloud dims the sun (intensity x (1 - 0.75 c))
    and kills the glare (the sun's specular term, which makes the glitter path on the rippled sea
    surface, goes as (1 - c)^2). Clear sky + sun in front of the camera = strong glare.
seed < 0 (default): different lighting every run (logged, to reproduce it with seed:=N).
The light is sent until Gazebo takes it, and once more `resend` s later (in case the scene was
still loading), then the node idles.
"""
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
from gz.msgs10.light_pb2 import Light  # noqa: E402


class SeaLighting(Node):
    def __init__(self):
        super().__init__('sea_lighting')
        defaults = {
            'world': 'sea', 'light': 'sunUTC', 'seed': -1, 'resend': 10.0,
            'sun_elevation_min': 30.0, 'sun_elevation_max': 70.0,
            'sun_azimuth_deg': 90.0, 'sun_azimuth_sweep_deg': 140.0,
            'intensity': 1.5, 'cloud_min': 0.0, 'cloud_max': 0.7,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        P = self.P = {k: self.get_parameter(k).value for k in defaults}
        seed = int(P['seed']) if int(P['seed']) >= 0 else int(time.time() * 1000) % 100000
        rng = np.random.default_rng(seed)
        self.el = math.radians(rng.uniform(P['sun_elevation_min'], P['sun_elevation_max']))
        self.az = math.radians(P['sun_azimuth_deg'] + P['sun_azimuth_sweep_deg'] * (rng.uniform() - 0.5))
        self.cloud = rng.uniform(P['cloud_min'], P['cloud_max'])
        self.gz = GzNode()
        self.service = f"/world/{P['world']}/light_config"
        self.sent_at = None
        self.timer = self.create_timer(1.0, self.step)
        self.get_logger().info(
            f"sea lighting (seed {seed}): sun at elevation {math.degrees(self.el):.0f} deg, "
            f"azimuth {math.degrees(self.az):.0f} deg, cloud cover {self.cloud:.2f}")

    def light(self):
        P, el, az, c = self.P, self.el, self.az, self.cloud
        warm = min(1.0, math.degrees(el) / 40.0)  # 0 at the horizon .. 1 above 40 deg
        L = Light()
        L.name = P['light']
        L.type = Light.DIRECTIONAL
        L.cast_shadows = True
        L.pose.position.z = 500.0
        # direction the light travels: from the sun (azimuth az from +x, counter-clockwise) downwards
        L.direction.x = -math.cos(el) * math.cos(az)
        L.direction.y = -math.cos(el) * math.sin(az)
        L.direction.z = -math.sin(el)
        L.intensity = P['intensity'] * (1.0 - 0.75 * c) * (0.6 + 0.4 * warm)
        L.diffuse.r, L.diffuse.g, L.diffuse.b, L.diffuse.a = 1.0, 0.82 + 0.16 * warm, 0.65 + 0.33 * warm, 1
        g = (1.0 - c) ** 2
        L.specular.r, L.specular.g, L.specular.b, L.specular.a = g, g * (0.85 + 0.15 * warm), g * (0.7 + 0.3 * warm), 1
        L.range = 2000.0
        L.attenuation_constant = 1.0
        return L

    def step(self):
        now = time.monotonic()
        if self.sent_at is not None and now - self.sent_at < self.P['resend']:
            return
        ok, _ = self.gz.request(self.service, self.light(), Light, Boolean, 1000)
        if not ok:
            return
        if self.sent_at is None:
            self.sent_at = now
            self.get_logger().info('sun light set in Gazebo')
        else:
            self.timer.cancel()  # set twice: done


def main(args=None):
    rclpy.init(args=args)
    node = SeaLighting()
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
