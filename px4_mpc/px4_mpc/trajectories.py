"""Reference trajectories for the MPC, in ENU world coordinates and sim time.

Each trajectory's sample(t) takes an array of times [s] and returns a dict of arrays:
    p (n, 3) position, v (n, 3) velocity, a (n, 3) acceleration,
    yaw (n,) heading [rad, ENU, continuous: not wrapped], yaw_rate (n,) [rad/s]
The node samples it at the MPC's shooting nodes (now + k * Tf / N) every control step.
"""

import math

import numpy as np

from px4_mpc.whale_tracker import WhaleFollow


class Hover:
    """A fixed setpoint (the RViz marker / /set_pose)."""

    def __init__(self, position, yaw):
        self.position = np.array(position, dtype=float)
        self.yaw = float(yaw)

    def sample(self, t):
        n = len(t)
        return {'p': np.tile(self.position, (n, 1)), 'v': np.zeros((n, 3)), 'a': np.zeros((n, 3)),
                'yaw': np.full(n, self.yaw), 'yaw_rate': np.zeros(n)}


class Circle:
    """Horizontal circle about `center`, at the center's altitude, at constant speed.

    The phase theta (angle from east, counter-clockwise) is theta0 at time t0 and advances at
    omega (positive = counter-clockwise). No smoothing: starting, or changing speed or radius,
    is an immediate change of the reference.
    yaw_mode: 'fixed' keeps yaw_fixed; 'tangent' faces the direction of travel.
    """

    def __init__(self, center, radius, omega, theta0, t0, yaw_mode='fixed', yaw_fixed=0.0):
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)
        self.omega = float(omega)
        self.theta0 = float(theta0)
        self.t0 = float(t0)
        self.yaw_mode = yaw_mode
        self.yaw_fixed = float(yaw_fixed)

    def phase(self, t):
        """theta at times t (array)."""
        return self.theta0 + self.omega * (np.asarray(t, dtype=float) - self.t0)

    def sample(self, t):
        th = self.phase(t)
        r, w = self.radius, self.omega
        c, s = np.cos(th), np.sin(th)
        radial = np.stack([c, s, np.zeros_like(c)], axis=1)
        tangent = np.stack([-s, c, np.zeros_like(c)], axis=1)
        p = self.center + r * radial
        v = (r * w) * tangent
        a = -(r * w ** 2) * radial
        if self.yaw_mode == 'tangent':
            # Direction of travel: +90 deg from the radius when counter-clockwise, -90 when not.
            yaw = th + math.copysign(math.pi / 2.0, w if w != 0 else 1.0)
            yaw_rate = np.full(len(th), w)
        else:
            yaw = np.full(len(th), self.yaw_fixed)
            yaw_rate = np.zeros(len(th))
        return {'p': p, 'v': v, 'a': a, 'yaw': yaw, 'yaw_rate': yaw_rate}


def attitude_from_acceleration(f, yaw):
    """Quaternions (n, 4) (w, x, y, z) whose body z axis is along f (n, 3), with heading yaw (n,).

    f is the thrust acceleration the vehicle must produce (a_ref + [0, 0, g] - d): the attitude
    a multirotor needs to follow the reference, used as the MPC's attitude reference.
    Vectorised (this runs every control step: a Python loop over the horizon cost ~2 ms).
    """
    zb = f / np.linalg.norm(f, axis=1, keepdims=True)
    xc = np.stack([np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)], axis=1)
    yb = np.cross(zb, xc)
    yb /= np.linalg.norm(yb, axis=1, keepdims=True)
    xb = np.cross(yb, zb)
    # R = [xb yb zb] (columns). Trace method; it is well conditioned for rotations under ~120 deg,
    # which covers any sensible tilt with the heading taken relative to the horizon's start.
    tr = xb[:, 0] + yb[:, 1] + zb[:, 2]
    q = np.empty((len(yaw), 4))
    good = tr > -0.5
    sq = 2.0 * np.sqrt(np.maximum(tr[good] + 1.0, 1e-12))
    q[good, 0] = 0.25 * sq
    q[good, 1] = (yb[good, 2] - zb[good, 1]) / sq   # (R21 - R12) / s
    q[good, 2] = (zb[good, 0] - xb[good, 2]) / sq   # (R02 - R20) / s
    q[good, 3] = (xb[good, 1] - yb[good, 0]) / sq   # (R10 - R01) / s
    for k in np.nonzero(~good)[0]:
        q[k] = rotation_to_quaternion(np.column_stack([xb[k], yb[k], zb[k]]))
    # Keep the sign continuous along the horizon.
    flip = np.cumsum(np.concatenate([[0], (np.sum(q[1:] * q[:-1], axis=1) < 0.0).astype(int)])) % 2 == 1
    q[flip] = -q[flip]
    return q


def rotation_to_quaternion(R):
    """(w, x, y, z) of a rotation matrix (Shepperd's method)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        return np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    if R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        return np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s])
    s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
    return np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s])


class StickCarrot:
    """Joystick reference, like PX4's Position mode: the sticks command a velocity (in the heading
    frame) and a yaw rate, which move a setpoint (the "carrot"); centred sticks hold it.

    Sticks (PX4 manual_control_setpoint, [-1, 1]): pitch + forward, roll + right,
    throttle + up (centred = hold altitude), yaw + clockwise.

    With max_accel > 0 the carrot's velocity moves toward the stick's target velocity at most at
    max_accel (horizontal and vertical separately), and sample() gives the MPC that acceleration
    over its horizon, so the attitude/thrust feedforward acts from the first step. When the sticks
    are released (target goes to zero) the carrot restarts from the vehicle's own position and
    velocity and brakes from there, so the reference stops where the vehicle actually can stop
    instead of where the carrot happened to be. max_accel = 0: velocity steps, no braking reset.
    """

    # Leash reached: True = stop (velocity 0) and wait for the vehicle; False = hold position but
    # keep the velocity (GroundTarget: a zeroed velocity would look like a big stick change).
    LEASH_STOPS = True

    def __init__(self, position, yaw, t):
        self.position = np.array(position, dtype=float)
        self.yaw = float(yaw)
        self.t = float(t)
        self.velocity = np.zeros(3)      # reference velocity (a state when acceleration-limited)
        self.target = np.zeros(3)        # stick target velocity
        self.max_accel = 0.0
        self.yaw_rate = 0.0
        self.min_altitude = -np.inf

    def update(self, t, sticks, cfg, vehicle_position, vehicle_velocity):
        """Advance to time t. sticks = (roll, pitch, yaw, throttle) or None (no input: hold).

        cfg: max_speed, max_climb, max_yaw_rate, max_accel, deadband, leash, min_altitude.
        """
        dt = max(0.0, min(float(t) - self.t, 0.5))
        self.t = float(t)
        self.min_altitude = cfg['min_altitude']
        self.max_accel = cfg['max_accel']
        target, self.yaw_rate = self.stick_targets(sticks, cfg)

        if self.max_accel > 0.0:
            # Release (horizontal / vertical separately): brake from the vehicle's actual state.
            if np.linalg.norm(self.target[:2]) > 0.0 and np.linalg.norm(target[:2]) == 0.0:
                self.position[:2] = vehicle_position[:2]
                self.velocity[:2] = vehicle_velocity[:2]
            if self.target[2] != 0.0 and target[2] == 0.0:
                self.position[2] = vehicle_position[2]
                self.velocity[2] = vehicle_velocity[2]
        self.target = target

        old_velocity = self.velocity.copy()
        self.velocity = self._approach(self.velocity, target, dt)
        step = 0.5 * (old_velocity + self.velocity) * dt

        # Leash: the sticks can't push the carrot further than `leash` from the vehicle (if the
        # vehicle can't keep up, the carrot waits). Only stick motion is limited: a marker drag
        # (/set_pose) can still put the carrot anywhere.
        old_dist = np.linalg.norm(self.position - vehicle_position)
        new_position = self.position + step
        new_dist = np.linalg.norm(new_position - vehicle_position)
        if new_dist <= max(cfg['leash'], old_dist):
            self.position = new_position
        elif self.LEASH_STOPS:
            self.velocity = np.zeros(3)  # waiting for the vehicle
        self.yaw += self.yaw_rate * dt
        if self.position[2] < self.min_altitude:
            self.position[2] = self.min_altitude
            self.velocity[2] = max(self.velocity[2], 0.0)

    def stick_targets(self, sticks, cfg):
        """(target velocity (3,) ENU, target yaw rate) the sticks command."""
        if sticks is None:
            roll = pitch = yaw = thr = 0.0
        else:
            roll, pitch, yaw, thr = (_deadband(s, cfg['deadband']) for s in sticks)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        forward, right = np.array([c, s, 0.0]), np.array([s, -c, 0.0])
        horizontal = pitch * forward + roll * right
        n = np.linalg.norm(horizontal)
        if n > 1.0:
            horizontal /= n  # diagonal stick: no faster than max_speed
        target = cfg['max_speed'] * horizontal + np.array([0.0, 0.0, cfg['max_climb'] * thr])
        return target, -cfg['max_yaw_rate'] * yaw  # ENU yaw is counter-clockwise positive

    def _approach(self, v, target, dt):
        """Velocity after dt moving toward target at max_accel (horizontal, vertical separately)."""
        if self.max_accel <= 0.0:
            return target.copy()
        v = v.copy()
        for idx in (slice(0, 2), slice(2, 3)):
            d = target[idx] - v[idx]
            n = np.linalg.norm(d)
            if n <= self.max_accel * dt:
                v[idx] = target[idx]
            else:
                v[idx] += d * (self.max_accel * dt / n)
        return v

    def sample(self, t):
        """Reference over the horizon: constant acceleration toward the target velocity until it
        is reached (per axis group), then constant velocity."""
        tau = np.maximum(np.asarray(t, dtype=float) - self.t, 0.0)
        n = len(tau)
        p = np.tile(self.position, (n, 1))
        v = np.zeros((n, 3))
        a = np.zeros((n, 3))
        for idx in (slice(0, 2), slice(2, 3)):
            v0, vt = self.velocity[idx], self.target[idx]
            d = vt - v0
            dn = np.linalg.norm(d)
            if self.max_accel <= 0.0 or dn < 1e-9:
                v[:, idx] = v0
                p[:, idx] += tau[:, None] * v0
                continue
            acc = d / dn * self.max_accel
            t_r = dn / self.max_accel
            tc = np.minimum(tau, t_r)[:, None]
            v[:, idx] = v0 + acc * tc
            p[:, idx] += v0 * tc + 0.5 * acc * tc ** 2 + (tau[:, None] - tc) * vt
            a[:, idx] = np.where((tau < t_r)[:, None], acc, 0.0)
        p[:, 2] = np.maximum(p[:, 2], self.min_altitude)
        return {'p': p, 'v': v, 'a': a,
                'yaw': self.yaw + self.yaw_rate * tau, 'yaw_rate': np.full(n, self.yaw_rate)}


def _deadband(x, db):
    """Zero within +/- db, rescaled to reach +/-1 at full deflection."""
    x = max(-1.0, min(1.0, float(x)))
    if abs(x) <= db:
        return 0.0
    return math.copysign((abs(x) - db) / (1.0 - db), x)


class GroundTarget(StickCarrot):
    """Joystick-driven target circle on the ground (z = 0), for a body-fixed line that points
    forward and `angle` below the body x axis (see MultirotorPointingModel).

    The carrot (StickCarrot) is the circle: its x, y are the circle centre on the ground, its z is
    the vehicle's height (left stick, as usual) and its yaw the circle's orientation, which is also
    the vehicle's heading. Right stick moves the centre in that frame, yaw stick turns it (the
    vehicle swings round the centre, since its line keeps hitting it).

    sample() gives the matching *vehicle* reference: level, at the carrot's height, a distance
    L = z / tan(angle) behind the centre along the heading, so that its line hits the centre, with
    velocity and acceleration differentiated through L and the heading. The MPC then trades that
    reference against the line's actual hit point (which moves with tilt) and the circle constraint.
    """

    def __init__(self, centre, height, yaw, t, angle):
        super().__init__(np.array([centre[0], centre[1], height], dtype=float), yaw, t)
        self.angle = float(angle)
        # Aggressiveness, 0 = precise (circle enforced, geometric limits) .. 1 = base joystick
        # (circle off, joystick limits); see update(). beta_hold / beta_force are set by the node
        # from the measured hit point (no lowering while outside / fallback).
        self.beta = 0.0
        self.beta_hold = False
        self.beta_force = False
        # Shaped stick input, for display: horizontal vector, radius x stick / precise_stick, so
        # the circle's edge is where the precise zone ends (see update()).
        self.input_vector = np.zeros(2)
        self._stick_mag = (0.0, 0.0)  # (horizontal, yaw) stick magnitude after the deadband
        self.fast_brake = False  # slowing down from above precise_speed (see update())
        self.follow = WhaleFollow()  # lock onto a tracked whale (cfg['whales'], see update())

    @classmethod
    def from_vehicle_reference(cls, position, yaw, t, angle):
        """Circle centred where a level vehicle at `position`, heading `yaw`, points."""
        L = max(position[2], 0.0) / math.tan(angle)
        centre = position[:2] + L * np.array([math.cos(yaw), math.sin(yaw)])
        return cls(centre, position[2], yaw, t, angle)

    G = 9.81
    LEASH_STOPS = False
    YAW_ACC_FAST = 4.0  # [rad/s^2] yaw acceleration at beta = 1 (about a step, like the base)

    def limits(self, height, radius, tilt_share):
        """(max acceleration [m/s^2], max yaw acceleration [rad/s^2]) the circle allows.

        Tilting by theta moves the hit point by about h theta / sin^2(angle), so keeping it in a
        circle of radius r allows theta ~ r sin^2(angle) / h: 17 deg at 3 m for r = 1 m and 70 deg,
        6 deg at 8 m. tilt_share of that is given to acceleration (the rest is margin for
        tracking errors); acceleration a needs tilt atan(a / g). Yaw swings the vehicle round the
        centre at radius L = h / tan(angle), so yaw acceleration is limited to that divided by L.
        """
        h = max(height, 0.5)
        theta = tilt_share * radius * math.sin(self.angle) ** 2 / h
        a_max = self.G * math.tan(min(theta, math.radians(45.0)))
        L = max(h / math.tan(self.angle), 0.3)
        return a_max, a_max / L

    @staticmethod
    def shape(m, m_p, v_p, v_max):
        """Stick magnitude m (0..1, after the deadband) -> (speed, beta_stick). Precise zone
        m <= m_p: v_p (m / m_p)^2 (fine control near centre), beta 0. Beyond: speed linear to
        v_max at full stick, beta quadratic 0 -> 1."""
        m = min(max(m, 0.0), 1.0)
        if m <= m_p:
            return v_p * (m / m_p) ** 2, 0.0
        b = (m - m_p) / max(1.0 - m_p, 1e-6)
        # beta ~ b^2: a gentle start just past the precise zone (a little extra stick to keep up
        # with a moving target hardly loosens the circle).
        return v_p + b * (max(v_max, v_p) - v_p), b * b

    def stick_targets(self, sticks, cfg, with_drift=True):
        """As StickCarrot.stick_targets with shaped horizontal speed and yaw rate (shape()),
        plus the whale lock's drift (velocity and yaw rate) unless with_drift is False."""
        if sticks is None:
            roll = pitch = yaw = thr = 0.0
        else:
            roll, pitch, yaw, thr = (_deadband(s, cfg['deadband']) for s in sticks)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        forward, right = np.array([c, s, 0.0]), np.array([s, -c, 0.0])
        horizontal = pitch * forward + roll * right
        m = np.linalg.norm(horizontal)
        m_p = cfg['precise_stick']
        speed, _ = self.shape(m, m_p, cfg['precise_speed'], cfg['max_speed'])
        target = np.array([0.0, 0.0, cfg['max_climb'] * thr])
        if m > 1e-9:
            target += speed * horizontal / m
        rate, _ = self.shape(abs(yaw), m_p, cfg['precise_yaw_rate'], cfg['max_yaw_rate'])
        self._stick_mag = (min(m, 1.0), abs(yaw))
        yaw_rate = -math.copysign(rate, yaw)  # ENU yaw is counter-clockwise positive
        if with_drift:
            target[:2] += self.follow.drift
            yaw_rate += self.follow.drift_yaw_rate
        return target, yaw_rate

    def update(self, t, sticks, cfg, vehicle_position, vehicle_velocity):
        """As StickCarrot.update, blended by the aggressiveness beta (0 .. 1).

        cfg also holds target_radius, tilt_share, precise_stick, precise_speed,
        precise_yaw_rate and blend_time.

        beta's target is the largest of: how far the sticks are beyond the precise zone
        (precise_stick .. full), how far the circle's speed is above precise_speed (towards
        max_speed), and, while slowing down from above precise_speed, sqrt(speed still to shed /
        max_speed), so letting go at speed brakes firmly all the way to the stop. beta moves towards it at most
        1 / blend_time per second; it doesn't fall while beta_hold (hit point outside the
        circle) and is 1 while beta_force (fallback).

        beta scales: acceleration from the circle's geometric limit (limits()) to max_accel (the
        base joystick's), yaw acceleration from geometric to YAW_ACC_FAST, the leash from the
        radius to the joystick leash. The node blends the MPC with the same beta.
        """
        dt = max(0.0, min(float(t) - self.t, 0.5))
        target, _ = self.stick_targets(sticks, cfg, with_drift=False)
        m_h, m_y = self._stick_mag
        m_p = cfg['precise_stick']
        outer = max(m_h - m_p, m_y - m_p, 0.0) / max(1.0 - m_p, 1e-6)  # 0..1 beyond the zone
        b_stick = outer * outer  # as shape()
        self.follow.update(t, dt, cfg.get('whales'), self.position[:2], cfg['target_radius'],
                           self.yaw, target[:2], outer, self.velocity[:2],
                           align_yaw=cfg.get('whale_align_yaw', False),
                           max_yaw_rate=cfg['precise_yaw_rate'])
        v_p, v_max = cfg['precise_speed'], max(cfg['max_speed'], cfg['precise_speed'] + 1e-3)
        # Speeds relative to the locked whale's drift: following a fast whale isn't "fast".
        speed = np.linalg.norm(self.velocity[:2] - self.follow.drift)
        b_speed = min(max((speed - v_p) / (v_max - v_p), 0.0), 1.0)
        # Slowing down from above precise_speed: keep braking firmly to the end (sqrt: still 0.3
        # of the way to the joystick's braking at a tenth of max speed left), not at the gentle
        # precise limit for the last precise_speed. Brakes from within the precise zone stay
        # precise.
        excess = speed - np.linalg.norm(target[:2])
        if speed > v_p and excess > 0.1:
            self.fast_brake = True
        elif excess < 0.05:
            self.fast_brake = False
        b_brake = math.sqrt(min(max(excess, 0.0) / v_max, 1.0)) if self.fast_brake else 0.0
        goal = max(b_stick, b_speed, b_brake)
        if self.follow.state == 'locked':
            # Following a whale: a floor on the aggressiveness (harder acceleration, circle and
            # MPC loosened in step; extra acceleration alone, with the circle fully enforced,
            # brought back the line-tilting runaway).
            goal = max(goal, self.follow.alpha * cfg.get('whale_beta', 0.0))
        if self.beta_force:
            goal = 1.0
        elif self.beta_hold:
            goal = max(goal, self.beta)
        step = dt / max(cfg['blend_time'], 1e-3)
        self.beta += max(-step, min(step, goal - self.beta))
        if self.beta_force:
            self.beta = 1.0
        beta = self.beta

        # Display: the stick (horizontal, or yaw sideways if larger), circle edge = precise_stick.
        if m_h >= m_y and m_h > 0.0:
            direction = target[:2] / max(np.linalg.norm(target[:2]), 1e-9)
            mag = m_h
        else:
            side = math.copysign(1.0, -(sticks[2] if sticks is not None else 0.0))
            direction = side * np.array([-math.sin(self.yaw), math.cos(self.yaw)])
            mag = m_y
        self.input_vector = cfg['target_radius'] * mag / m_p * direction

        a_geo, yaw_acc_geo = self.limits(self.position[2], cfg['target_radius'], cfg['tilt_share'])
        a_fast = cfg['max_accel'] if cfg['max_accel'] > 0.0 else a_geo
        a_geo = min(a_geo, a_fast)
        cfg = dict(cfg)
        cfg['max_accel'] = a_geo + beta * (a_fast - a_geo)
        yaw_acc_max = yaw_acc_geo + beta * max(self.YAW_ACC_FAST - yaw_acc_geo, 0.0)
        r = cfg['target_radius']
        cfg['leash'] = r + beta * max(cfg['leash'] - r, 0.0)
        # The carrot is compared with (leash) and reset to (brake on release) where a level
        # vehicle at the vehicle's position and the circle's heading would point.
        L = max(vehicle_position[2], 0.0) / math.tan(self.angle)
        pointed = np.array(vehicle_position, dtype=float)
        pointed[:2] += L * np.array([math.cos(self.yaw), math.sin(self.yaw)])
        yaw0, rate0 = self.yaw, self.yaw_rate
        super().update(t, sticks, cfg, pointed, vehicle_velocity)
        # Redo the yaw step with the yaw rate acceleration-limited.
        step = yaw_acc_max * dt
        self.yaw_rate = rate0 + max(-step, min(step, self.yaw_rate - rate0))
        self.yaw = yaw0 + self.yaw_rate * dt

    def sample(self, t):
        s = super().sample(t)
        cot = 1.0 / math.tan(self.angle)
        z, vz, az = s['p'][:, 2], s['v'][:, 2], s['a'][:, 2]
        yaw, w = s['yaw'], s['yaw_rate']
        u = np.stack([np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)], axis=1)
        u_perp = np.stack([-np.sin(yaw), np.cos(yaw), np.zeros_like(yaw)], axis=1)
        L, Ld, Ldd = (z * cot)[:, None], (vz * cot)[:, None], (az * cot)[:, None]
        w = w[:, None]
        centre = s['p'].copy()
        centre[:, 2] = 0.0
        # vehicle = centre - L u;  d/dt u = w u_perp,  d/dt u_perp = -w u  (constant yaw rate)
        p = s['p'] - L * u
        v = s['v'] - Ld * u - L * w * u_perp
        a = s['a'] - Ldd * u - 2.0 * Ld * w * u_perp + L * w ** 2 * u
        return {'p': p, 'v': v, 'a': a, 'yaw': yaw, 'yaw_rate': s['yaw_rate'], 'target': centre}
