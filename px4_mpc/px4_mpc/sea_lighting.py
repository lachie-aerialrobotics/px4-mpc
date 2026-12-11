#!/usr/bin/env python
"""Variable lighting for the sea world: the sun moves and clouds come and go.

Drives the world's directional light (sunUTC) through Gazebo's /world/<w>/light_config service
(no plugin; costs nothing in rendering):
  * sun: travels along an arc and back over sun_period s (azimuth sun_azimuth_deg +/-
    sun_azimuth_sweep_deg / 2, elevation sun_elevation_min at the ends .. max mid-arc), from a
    seeded random phase;
    sun_period 0 holds it at sun_elevation_max / sun_azimuth_deg. The light warms (more red /
    yellow) when the sun is low;
  * clouds: cloud cover c in 0..1 wanders randomly (Ornstein-Uhlenbeck around cloud_mean, time
    constant cloud_tau s, sigma cloud_sigma). Cloud dims the sun (intensity x (1 - 0.75 c)) and
    kills the glare: the sun's specular term, which makes the glitter path on the rippled sea
    surface, goes as (1 - c)^2. Clear sky + sun in front of the camera = strong glare.

Parameters: world (default sea), light (sunUTC), rate (2 Hz), seed, and the ones above.
"""
import math
import os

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
            'world': 'sea', 'light': 'sunUTC', 'rate': 2.0, 'seed': 1,
            'sun_period': 1200.0, 'sun_elevation_min': 30.0, 'sun_elevation_max': 70.0,
            'sun_azimuth_deg': 90.0, 'sun_azimuth_sweep_deg': 140.0,
            'intensity': 1.5, 'cloud_mean': 0.3, 'cloud_sigma': 0.35, 'cloud_tau': 45.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.P = {k: self.get_parameter(k).value for k in defaults}
        self.rng = np.random.default_rng(int(self.P['seed']))
        self.phase = self.rng.uniform(0.0, 1.0)
        self.cloud = float(np.clip(self.P['cloud_mean'] + self.rng.normal(0, 0.2), 0, 1))
        self.gz = GzNode()
        self.service = f"/world/{self.P['world']}/light_config"
        self.t_last = None
        self.ok_once = False
        self.create_timer(1.0 / self.P['rate'], self.step)
        self.get_logger().info(
            f"sea lighting on {self.P['world']}/{self.P['light']}: sun arc over "
            f"{self.P['sun_period']:.0f} s, cloud mean {self.P['cloud_mean']:.2f}")

    def sun(self, t):
        """(elevation, azimuth) [rad]: the sun travels along its arc and back over sun_period s
        (azimuth across the sweep, elevation rising from min to max mid-arc)."""
        P = self.P
        if P['sun_period'] <= 0:
            return math.radians(P['sun_elevation_max']), math.radians(P['sun_azimuth_deg'])
        s = (self.phase + t / P['sun_period']) % 1.0
        a = 2.0 * s if s < 0.5 else 2.0 - 2.0 * s  # position along the arc: 0 -> 1 -> 0
        el = P['sun_elevation_min'] + (P['sun_elevation_max'] - P['sun_elevation_min']) * math.sin(math.pi * a)
        az = P['sun_azimuth_deg'] + P['sun_azimuth_sweep_deg'] * (a - 0.5)
        return math.radians(el), math.radians(az)

    def step(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.t_last is None else max(0.0, min(2.0, t - self.t_last))
        self.t_last = t
        P = self.P
        if dt > 0:  # Ornstein-Uhlenbeck cloud cover, reflected into 0..1
            a = math.exp(-dt / P['cloud_tau'])
            self.cloud = P['cloud_mean'] + (self.cloud - P['cloud_mean']) * a + \
                P['cloud_sigma'] * math.sqrt(1 - a * a) * self.rng.normal()
            self.cloud = abs(self.cloud) if self.cloud < 0 else (2 - self.cloud if self.cloud > 1 else self.cloud)
        el, az = self.sun(t)
        c = self.cloud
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
        ok, _ = self.gz.request(self.service, L, Light, Boolean, 500)
        if ok and not self.ok_once:
            self.ok_once = True
            self.get_logger().info('sun light updated in Gazebo')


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
