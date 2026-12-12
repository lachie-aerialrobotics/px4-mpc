"""Biopsy darts for the whale sim: fired from the drone's launcher, they fly, bounce off a whale or
plunge into the sea, then float. Kinematic (no Gazebo physics): whale_sim steps them, tests them
against the whales' posed meshes and poses their Gazebo models.

Launcher: remora's `launcher` frame (remora_sim_launch.py's launcher_tf): 0.1 m left of the body
origin, pointing forward and 67 deg below the body's horizontal, so a dart lands where remora's
reticle aims. Darts leave the muzzle (0.25 m along the launcher) at the launch speed plus the
drone's velocity, then follow gravity (straight-line drag optional, default none).

A whale hit sends the dart back up (apex 2.5-4 m above the hit), tumbling, then it floats; a sea
hit floats it at once (no bounce). Floating darts lie flat and bob. The pool is reused oldest
first.

Tether: the newest dart trails a neon-yellow tether (TETHER_MAX = 12 m) from the muzzle. It is a
chain of TETHER_SEG links, simulated with position-based dynamics (Verlet integration plus
distance constraints: unconditionally stable, ~1 ms per frame). Links are paid out at the muzzle
as the dart flies; at full length the tether is taut and the dart is caught on it, then hangs,
swings or is towed. Tether and dart float on the water; the tether passes through whales (no
collision). Holding the spool button reels it in at TETHER_REEL m/s; at the muzzle the dart is
stowed. Firing again cuts the previous tether (that dart keeps floating).

"""
import math

import numpy as np

G = np.array([0.0, 0.0, -9.81])
DART_RADIUS = 0.020   # 40 mm wide (twice the real 20 mm, to be seen on the video)
DART_LENGTH = 0.300   # 300 mm long (twice the real 150 mm)
MUZZLE = 0.25         # launcher tube length [m]
LAUNCHER_DEG = 67.0   # remora's launcher_tf pitch: the reticle's straight line
WATER_DRAG = 2.5      # [1/m] quadratic drag under water: dv/dt = -k |v| v
BUOYANCY = 3.0        # [m/s^2] net upward acceleration under water (the dart floats)
TETHER_MAX = 12.0     # [m]
TETHER_SEG = 0.25     # link length [m]
TETHER_REEL = 1.0     # spool speed [m/s]
TETHER_RADIUS = 0.006

DART_SDF = """<model name="{name}">
    <static>true</static>
    <pose>2e4 2e4 -100 0 0 0</pose>
    <link name="link">
      <visual name="visual">
        <pose>0 0 0 0 1.5707963 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><cylinder><radius>{r}</radius><length>{l}</length></cylinder></geometry>
        <material>
          <ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular><emissive>0.35 0.12 0 1</emissive>
        </material>
      </visual>
    </link>
  </model>""".replace('{r}', str(DART_RADIUS)).replace('{l}', str(DART_LENGTH))

TETHER_SDF = """<model name="{name}">
    <static>true</static>
    <pose>2e4 2e4 -100 0 0 0</pose>
    <link name="link">
      <visual name="visual">
        <pose>0 0 0 0 1.5707963 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><cylinder><radius>{r}</radius><length>{l}</length></cylinder></geometry>
        <material>
          <ambient>0.85 1 0 1</ambient><diffuse>0.85 1 0 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular><emissive>0.45 0.55 0 1</emissive>
        </material>
      </visual>
    </link>
  </model>""".replace('{r}', str(TETHER_RADIUS)).replace('{l}', str(TETHER_SEG))


def segment_hits(a, b, tris):
    """First crossing of segment a->b with any triangle in tris (n, 3, 3): (s in [0, 1], index)
    or None. Moller-Trumbore, vectorised."""
    d = b - a
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    h = np.cross(d, e2)
    det = (e1 * h).sum(1)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = a - tris[:, 0]
    u = (s * h).sum(1) * inv
    q = np.cross(s, e1)
    v = (q * d).sum(1) * inv
    t = (e2 * q).sum(1) * inv
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)
    if not hit.any():
        return None
    k = np.flatnonzero(hit)[np.argmin(t[hit])]
    return float(t[k]), int(k)


class Dart:
    def __init__(self, name):
        self.name = name
        self.state = 'parked'   # flight | bounce | float | hang (on the tether) | parked
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.rpy = np.zeros(3)  # Gazebo roll, pitch (> 0 nose down), yaw
        self.spin = np.zeros(3)
        self.t = 0.0            # time in the current state
        self.bob = 0.0
        self.fired = 0.0        # sim time fired (pool order)


class Tether:
    """Position-based-dynamics chain: node 0 = the dart, node n = the muzzle (pinned). Every link
    is TETHER_SEG long except the last (at the muzzle), which takes the remainder of `length`.
    Stepped at a fixed H (Verlet jitters when its step varies), the pinned end and a flying dart
    moved smoothly across the frame's substeps; drawn from xs, x low-passed over SMOOTH s, which
    hides any residual tremor without changing the physics."""
    H, ITER = 1.0 / 120.0, 10
    DRAG = 0.985    # velocity kept per H step (air)
    SMOOTH = 0.05   # [s] display low-pass

    def __init__(self):
        self.active = False
        self.length = 0.0
        self.acc = 0.0
        self.prev_muzzle = None
        self.prev_dart = None
        self.xs = None

    def attach(self, dart_p, muzzle):
        self.active = True
        self.length = max(float(np.linalg.norm(dart_p - muzzle)), 0.01)
        self.x = np.array([dart_p, muzzle], float)
        self.xp = self.x.copy()
        self.acc = 0.0
        self.prev_muzzle = np.array(muzzle, float)
        self.prev_dart = None
        self.xs = None
        self.resize(muzzle)

    @property
    def n(self):
        return len(self.x) - 1

    def resize(self, muzzle):
        """Links to match `length`: added or removed at the muzzle end."""
        want = max(1, int(math.ceil(self.length / TETHER_SEG - 1e-9)))
        while self.n < want:  # a new node at the muzzle
            self.x = np.insert(self.x, self.n, muzzle, axis=0)
            self.xp = np.insert(self.xp, self.n, muzzle, axis=0)
        while self.n > want:
            self.x = np.delete(self.x, self.n - 1, axis=0)
            self.xp = np.delete(self.xp, self.n - 1, axis=0)

    def rest(self):
        r = np.full(self.n, TETHER_SEG)
        r[-1] = max(self.length - (self.n - 1) * TETHER_SEG, 0.01)
        return r

    def step(self, dt, muzzle, dart_p=None, dart_v=None):
        """dart_p: the dart's position while it moves by itself (kinematic), else None (the dart
        is node 0, a heavy end of the chain)."""
        muzzle = np.asarray(muzzle, float)
        self.resize(muzzle)
        rest = self.rest()
        w = np.ones(self.n + 1)
        w[-1] = 0.0                                  # muzzle: pinned
        w[0] = 0.0 if dart_p is not None else 0.1    # the dart is heavier than a link
        h = self.H
        self.acc = min(self.acc + dt, 0.25)
        steps = int(self.acc / h)
        self.acc -= steps * h
        m0 = self.prev_muzzle if self.prev_muzzle is not None else muzzle
        d0 = self.prev_dart if (self.prev_dart is not None and dart_p is not None) else dart_p
        for k in range(steps):
            f = (k + 1) / steps
            m = m0 + f * (muzzle - m0)
            v = (self.x - self.xp) * self.DRAG
            self.xp = self.x.copy()
            self.x = self.x + v + G * h * h
            if dart_p is not None:
                dp = d0 + f * (dart_p - d0)
                self.x[0] = dp
                self.xp[0] = dp - (dart_v if dart_v is not None else 0.0) * h
            self.x[-1] = m
            self.xp[-1] = m
            wet = self.x[:, 2] < 0.0                 # floats: on the surface, with water drag
            if dart_p is not None:
                wet[0] = False
            if wet.any():
                self.x[wet, 2] = 0.0
                self.xp[wet, 2] = 0.0
                self.xp[wet, :2] = self.x[wet, :2] - 0.8 * (self.x[wet, :2] - self.xp[wet, :2])
            for _ in range(self.ITER):
                for par in (0, 1):                   # even, then odd links (Gauss-Seidel-like)
                    i = np.arange(par, self.n, 2)
                    d = self.x[i + 1] - self.x[i]
                    dist = np.linalg.norm(d, axis=1) + 1e-9
                    wi, wj = w[i], w[i + 1]
                    ws = wi + wj
                    k_ = np.where(ws > 0, (dist - rest[i]) / (dist * np.where(ws > 0, ws, 1.0)), 0.0)
                    corr = d * k_[:, None]
                    self.x[i] += corr * wi[:, None]
                    self.x[i + 1] -= corr * wj[:, None]
            under = self.x[:, 2] < 0.0
            if dart_p is not None:
                under[0] = False                     # a plunging dart is under the surface
                self.x[0] = dp
            self.x[under, 2] = 0.0
        self.prev_muzzle = muzzle.copy()
        self.prev_dart = None if dart_p is None else np.asarray(dart_p, float).copy()
        # display copy: low-passed; the ends follow exactly (no lag at the drone or the dart)
        if self.xs is None or self.xs.shape != self.x.shape:
            self.xs = self.x.copy()
        else:
            a = 1.0 - math.exp(-dt / self.SMOOTH) if dt > 0 else 1.0
            self.xs += a * (self.x - self.xs)
            self.xs[-1] = self.x[-1]
            if dart_p is not None:
                self.xs[0] = self.x[0]

    def poses(self):
        out = []
        for i in range(self.n):
            X = self.xs if self.xs is not None and self.xs.shape == self.x.shape else self.x
            a, b = X[i], X[i + 1]
            d = b - a
            L = float(np.linalg.norm(d))
            if L < 1e-6:
                continue
            u = d / L
            # the last (partial) link ends at the muzzle; its full-length visual overlaps the
            # previous one instead of poking into the drone
            c = b - u * (0.5 * TETHER_SEG) if i == self.n - 1 else 0.5 * (a + b)
            out.append((f'tether_{i}', c[0], c[1], c[2], math.atan2(u[1], u[0]),
                        math.atan2(-u[2], math.hypot(u[0], u[1])), 0.0))
        return out


class Darts:
    def __init__(self, rng, count=10, speed=25.0, angle_deg=67.0, offset=(0.0, 0.1, 0.0),
                 bounce_height=4.0, drag=0.0, logger=None):
        self.rng = rng
        self.darts = [Dart(f'dart_{k}') for k in range(count)]
        self.speed = speed
        a = math.radians(angle_deg)
        self.dir_body = np.array([math.cos(a), 0.0, -math.sin(a)])  # FLU
        self.offset = np.array(offset, float)
        self.bounce_height = bounce_height
        self.drag = drag  # [1/m]: dv/dt = -drag |v| v
        self.log = logger
        self.shown = set()
        self.tether = Tether()
        self.tethered = None  # the dart on the tether
        # events for the status display / log, drained by the caller: dicts with 'type' (fired,
        # hit, water, taut, stowed), 'dart', 'p' (world position) and, for hit, 'whale'
        self.events = []

    def _event(self, kind, d, p, **extra):
        e = dict(type=kind, dart=d.name, p=[float(v) for v in p], **extra)
        aim = getattr(d, 'aim', None)
        if kind in ('hit', 'water') and aim is not None:
            e['aim_err'] = float(math.hypot(p[0] - aim[0], p[1] - aim[1]))
        self.events.append(e)

    def models(self):
        """[(name, sdf)] of every model to pre-spawn (parked): darts and tether links."""
        out = [(d.name, DART_SDF.format(name=d.name)) for d in self.darts]
        n = int(math.ceil(TETHER_MAX / TETHER_SEG)) + 1
        out += [(f'tether_{i}', TETHER_SDF.format(name=f'tether_{i}')) for i in range(n)]
        return out

    def muzzle(self, p, R):
        return p + R @ self.offset + MUZZLE * (R @ self.dir_body)

    # where the tether leaves the drone (body FLU): left of the launcher's breech, so on the video
    # it comes in from off-screen left rather than from the visible muzzle
    tether_offset = np.array([0.0, 0.30, 0.0])

    def anchor(self, p, R):
        return p + R @ self.tether_offset

    def fire(self, t, p, R, v_vehicle):
        """p: vehicle position, R: body (FLU) -> world (ENU) rotation, v_vehicle: its velocity."""
        self._cut()
        d = min(self.darts, key=lambda d: (d.state != 'parked', d.fired))
        d.state, d.t, d.fired = 'flight', 0.0, t
        u = R @ self.dir_body
        d.p = self.muzzle(p, R)
        d.v = v_vehicle + self.speed * u
        d.spin[:] = 0.0
        self._align(d)
        self.tethered = d
        self.tether.attach(d.p, d.p.copy())
        # where remora's reticle pointed: the launcher's axis (launcher_tf, 67 deg) straight down to
        # the sea, as projectile_node draws it
        a = math.radians(LAUNCHER_DEG)
        ax = R @ np.array([math.cos(a), 0.0, -math.sin(a)])
        aim = None
        if ax[2] < -1e-3 and d.p[2] > 0:
            aim = [float(v) for v in d.p + ax * (d.p[2] / -ax[2])]
        d.aim = aim
        self._event('fired', d, d.p, v=[float(x) for x in d.v], aim=aim)
        if self.log:
            self.log.info(f'dart fired ({d.name}) from ({d.p[0]:.1f}, {d.p[1]:.1f}, {d.p[2]:.1f})')
        return d

    def _cut(self):
        """Free the tethered dart (a new shot): it falls or floats on by itself."""
        d = self.tethered
        self.tethered = None
        self.tether.active = False
        if d is not None and d.state == 'hang':
            if d.p[2] <= 0.05:
                self._float(d, d.p)
            else:
                d.state, d.spin = 'bounce', np.zeros(3)  # falls (ballistic) until the water

    @staticmethod
    def _align(d):
        h = math.hypot(d.v[0], d.v[1])
        d.rpy[:] = (0.0, math.atan2(-d.v[2], h), math.atan2(d.v[1], d.v[0]))

    def _ballistic(self, d, dt):
        a = G - self.drag * np.linalg.norm(d.v) * d.v
        p0 = d.p.copy()
        d.p = d.p + d.v * dt + 0.5 * a * dt * dt
        d.v = d.v + a * dt
        return p0

    def _enter_water(self, d, where):
        """Water entry (nothing solid hit): the dart goes under, slowed hard by the water, then
        rises nose first and floats (_plunge_step)."""
        d.state, d.t = 'plunge', 0.0
        d.p = np.array(where, float)
        d.p[2] = min(d.p[2], -0.01)

    def _plunge_step(self, d, dt, on_tether):
        n = max(1, int(math.ceil(dt / 0.005)))
        h = dt / n
        for _ in range(n):
            a = -WATER_DRAG * np.linalg.norm(d.v) * d.v + np.array([0.0, 0.0, BUOYANCY])
            d.p = d.p + d.v * h
            d.v = d.v + a * h
            if d.p[2] >= 0.0 and d.v[2] > 0.0:  # back at the surface: floats
                self._float(d, d.p)
                if on_tether:
                    d.state = 'hang'
                return
        if np.linalg.norm(d.v) > 0.05:
            self._align(d)

    def _float(self, d, where):
        d.state, d.t = 'float', 0.0
        d.p = np.array([where[0], where[1], 0.0])
        d.v[:] = 0.0
        d.bob = self.rng.uniform(0.0, 2 * math.pi)
        d.rpy[:] = (0.0, 0.0, d.rpy[2])  # lies flat, keeps its heading

    def step(self, dt, whale_tris, muzzle=None, spool=False):
        """Advance by dt. whale_tris(p, radius) -> list of (whale index, triangles (n, 3, 3)) near
        p, for the flight's hit test. muzzle: the launcher muzzle now (None: tether frozen);
        spool: the spool button is held."""
        for d in self.darts:
            if d.state == 'parked':
                continue
            d.t += dt
            on_tether = d is self.tethered and muzzle is not None
            if d.state == 'float' and on_tether:
                d.state = 'hang'
                d.v[:] = 0.0
            if d.state == 'hang':
                continue  # moved with the tether below
            if d.state == 'plunge':
                self._plunge_step(d, dt, on_tether)
                continue
            if d.state == 'float':
                ph = 2 * math.pi * d.t / 2.7 + d.bob
                d.p[2] = 0.004 * math.sin(ph)
                d.rpy[0] = 0.08 * math.sin(ph + 1.0)
                d.rpy[1] = 0.05 * math.sin(0.7 * ph)
                continue
            n = max(1, int(math.ceil(dt / 0.01)))
            for _ in range(n):
                h = dt / n
                p0 = self._ballistic(d, h)
                if on_tether and np.linalg.norm(d.p - muzzle) > TETHER_MAX:
                    d.state = 'hang'  # taut: caught on the tether, which takes it from here
                    self.tether.snap = True
                    self._event('taut', d, d.p)
                    if self.log:
                        self.log.info(f'dart {d.name}: tether taut at {TETHER_MAX:g} m')
                    break
                if d.state == 'flight':
                    reach = np.linalg.norm(d.p - p0) + 1.0
                    best = None
                    for i, tris in whale_tris(0.5 * (p0 + d.p), reach):
                        r = segment_hits(p0, d.p, tris)
                        if r is not None and (best is None or r[0] < best[0]):
                            best = (r[0], i)
                    if best is not None:
                        hit = p0 + best[0] * (d.p - p0)
                        self._bounce(d, hit, best[1])
                        continue
                    self._align(d)
                else:  # bounce: tumbling
                    d.rpy += d.spin * h
                if d.p[2] <= 0.0:
                    s = p0[2] / max(p0[2] - d.p[2], 1e-9)
                    where = p0 + min(max(s, 0.0), 1.0) * (d.p - p0)
                    if d.state == 'flight':
                        self._event('water', d, where)
                        if self.log:
                            self.log.info(f'dart {d.name} hit the water at ({where[0]:.1f}, '
                                          f'{where[1]:.1f})')
                    self._enter_water(d, where)
                    break
        self._step_tether(dt, muzzle, spool)

    def _bounce(self, d, hit, whale):
        self._event('hit', d, hit, whale=int(whale), v=[float(x) for x in d.v])
        if self.log:
            self.log.info(f'dart {d.name} hit whale {whale} at ({hit[0]:.1f}, {hit[1]:.1f}, '
                          f'{hit[2]:.2f})')
        apex = self.bounce_height * self.rng.uniform(0.6, 1.0)
        vz = math.sqrt(2 * 9.81 * apex)
        horiz = 0.12 * d.v[:2] + self.rng.normal(0.0, 0.8, 2)
        d.state, d.t = 'bounce', 0.0
        d.p = hit + np.array([0.0, 0.0, 0.05])
        d.v = np.array([horiz[0], horiz[1], vz])
        d.spin = self.rng.normal(0.0, 1.0, 3) * np.array([6.0, 15.0, 4.0])

    def _step_tether(self, dt, muzzle, spool):
        d = self.tethered
        if d is None or muzzle is None or not self.tether.active:
            return
        tt = self.tether
        if d.state == 'hang':
            if getattr(tt, 'snap', False):  # the jerk as it goes taut soaks up the dart's speed
                tt.xp = tt.x.copy()
                tt.snap = False
            if spool:
                tt.length = max(tt.length - TETHER_REEL * dt, 0.0)
            elif d.p[2] < 0.03 and np.linalg.norm(tt.x[0] - muzzle) > tt.length - 0.1:
                tt.length = min(TETHER_MAX, tt.length + 2.0 * dt)  # towed: the spool pays out
            tt.step(dt, muzzle)
            d.p = tt.xs[0].copy()
            if tt.length < 0.3 and np.linalg.norm(d.p - muzzle) < 0.6:
                self._event('stowed', d, d.p)
                if self.log:
                    self.log.info(f'dart {d.name} reeled in and stowed')
                d.state = 'parked'
                self.tethered = None
                tt.active = False
                return
            # nose away from the tether; flat on the water
            u = tt.x[0] - tt.x[1]
            yaw = math.atan2(u[1], u[0]) if np.linalg.norm(u[:2]) > 1e-4 else d.rpy[2]
            pitch = 0.0 if d.p[2] < 0.03 else math.atan2(-u[2], math.hypot(u[0], u[1]))
            d.rpy[:] = (0.0, pitch, yaw)
        else:  # flying or bouncing: paid out behind it
            tt.length = min(TETHER_MAX, max(tt.length, float(np.linalg.norm(d.p - muzzle))))
            tt.step(dt, muzzle, d.p, d.v)

    def poses(self):
        """[(name, x, y, z, yaw, pitch, roll)] of the darts and tether links to show, plus the
        ones to park (x None)."""
        show, out = set(), []
        for d in self.darts:
            if d.state != 'parked':
                show.add(d.name)
                out.append((d.name, d.p[0], d.p[1], d.p[2], d.rpy[2], d.rpy[1], d.rpy[0]))
        if self.tether.active:
            for item in self.tether.poses():
                show.add(item[0])
                out.append(item)
        for name in self.shown - show:
            out.append((name, None, None, None, 0.0, 0.0, 0.0))
        self.shown = show
        return out
