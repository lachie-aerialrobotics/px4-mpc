"""White water and blows of the simulated whales, for Gazebo (drawn by gz_whales.py with the
whale_effects model's assets; regenerate those with its generate.py).

Gazebo uses texture alpha as a cutout and can't change a visual's transparency at runtime, so
everything that fades does it by swapping between nested dither levels (each level adds
speckles to the one below), with models spawned up front so nothing is created mid-flight.

- Foam (one per whale): a smoothed intensity (builds up in ~0.5 s, dies away in ~1.2 s) shown as
  one of FOAM_LEVELS levels, each in FOAM_PHASES "boil" phases cycled at FOAM_BOIL_HZ, so it
  shimmers. When the whale dives, its foam stays where it went under (a fluke print), drifts with
  the wind and dissolves over a few seconds; it rejoins the whale when it surfaces again.
- Blows (a pool of puff slots shared by all whales): each breath launches blow_puffs puffs from
  the blowholes over BLOW_EMIT s. A humpback's blow is "heart shaped": its two blowholes send two
  jets that lean apart sideways (BLOW_SPLAY), so the puffs alternate between them. A puff shoots
  up and out and slows (drag), drifts downwind, settles, and gets bigger and sparser as it ages
  (PUFF_LEVELS levels), so the V forms, leans downwind and thins out instead of switching
  between fixed shapes. The blow's height scales with the whale's length (small for calves).
"""
import math

FOAM_LEVELS, FOAM_PHASES = 7, 3   # keep in step with whale_effects/generate.py
PUFF_LEVELS = 4
PUFF_GROW = (1.0, 1.3, 1.65, 2.0)  # puff size per level
FOAM_BOIL_HZ = 4.0
FOAM_CRUISE = 0.45  # foam intensity of a whale cruising with its back out
BLOW_EMIT = 0.8     # s over which a blow's puffs leave the blowhole
PUFF_TAU = 0.5      # s, drag time constant of a puff's launch speed
BLOW_SPLAY = 0.45   # sideways spread of each jet per unit of height (~24 deg from vertical)


class Foam:
    def __init__(self, index):
        self.level = 0.0
        self.pose = None   # (x, y, yaw) of the foam
        self.frozen = False
        self.offset = 1.7 * index  # boil phase offset, so whales don't boil in step

    def step(self, t, dt, target, x, y, yaw, wind):
        """target: intensity 0..1 wanted around the whale at (x, y, yaw). Returns None or
        (x, y, yaw, level 1..FOAM_LEVELS, phase)."""
        if target > 0.0 and (not self.frozen or self.level < 0.05):
            self.frozen = False
            self.pose = (x, y, yaw)
        elif target <= 0.0 and self.level > 0.0 and not self.frozen:
            self.frozen = True  # the whale slid under: the foam stays here
        if self.frozen and self.pose is not None:
            px, py, pyaw = self.pose
            self.pose = (px + 0.1 * wind[0] * dt, py + 0.1 * wind[1] * dt, pyaw)
        tau = 0.5 if target > self.level else (1.6 if self.frozen else 1.2)
        self.level += (target - self.level) * (1.0 - math.exp(-dt / tau))
        k = int(round(self.level * FOAM_LEVELS))
        if k <= 0 or self.pose is None:
            return None
        phase = (0, 1, 2, 1)[int(t * FOAM_BOIL_HZ + self.offset) % 4] % FOAM_PHASES
        return self.pose + (min(k, FOAM_LEVELS), phase)


class Blows:
    def __init__(self, rng, slots=32, puffs_per_blow=14, wind=(0.0, 0.0)):
        self.rng = rng
        self.slots = [None] * slots
        self.rate = puffs_per_blow / BLOW_EMIT
        self.wind = wind
        self.acc = {}
        # each slot's own puff size (radius at level 0, m), baked into its models
        self.size = [0.6 + 0.35 * rng.uniform() for _ in range(slots)]

    def spray(self, key, age, dt, x, y, z, length, heading):
        """While a blow is on (age = s since it started): launch puffs from the blowholes at
        (x, y, z) of a whale `length` m long heading `heading` (rad). key tells the whales
        apart."""
        if age > BLOW_EMIT:
            self.acc.pop(key, None)
            self.acc.pop(('side', key), None)
            return
        self.acc[key] = self.acc.get(key, 0.0) + self.rate * dt
        height = 1.0 + 0.32 * length  # ~4-6.5 m for 10-17 m whales, ~2.5 m for a calf
        sx, sy = -math.sin(heading), math.cos(heading)  # the whale's left
        while self.acc[key] >= 1.0:
            self.acc[key] -= 1.0
            try:
                j = self.slots.index(None)
            except ValueError:
                return  # pool full: skip the puff
            r = self.rng
            frac = min(age / BLOW_EMIT, 1.0)  # later puffs stay lower: the V forms
            side = 1.0 if self.acc.get(('side', key), 0) else -1.0  # alternate the two jets
            self.acc[('side', key)] = 0 if side > 0 else 1
            h = height * (1.0 - 0.55 * frac) * r.uniform(0.8, 1.1)
            out = side * h * BLOW_SPLAY * r.uniform(0.8, 1.2) / PUFF_TAU  # launch speed sideways
            hole = side * 0.02 * length  # the blowholes sit side by side
            self.slots[j] = dict(
                t0=None, a=0.0, x0=x + hole * sx + r.normal(0, 0.08),
                y0=y + hole * sy + r.normal(0, 0.08), z0=z, h=h,
                u=out * sx + r.normal(0, 0.25), v=out * sy + r.normal(0, 0.25),
                life=r.uniform(2.4, 3.4))

    def step(self, dt):
        """Advance the puffs; returns per slot None or (x, y, z, level)."""
        out = []
        wx, wy = self.wind
        for j, p in enumerate(self.slots):
            if p is None:
                out.append(None)
                continue
            p['a'] += dt
            a = p['a']
            if a >= p['life']:
                self.slots[j] = None
                out.append(None)
                continue
            e = 1.0 - math.exp(-a / PUFF_TAU)
            drift = a - PUFF_TAU * e  # wind takes over as the launch speed dies away
            x = p['x0'] + p['u'] * PUFF_TAU * e + wx * drift
            y = p['y0'] + p['v'] * PUFF_TAU * e + wy * drift
            z = p['z0'] + p['h'] * e - 0.12 * a * a
            out.append((x, y, z, min(PUFF_LEVELS - 1, int(PUFF_LEVELS * a / p['life']))))
        return out
