"""Reference trajectories for the MPC, in ENU world coordinates and sim time.

Each trajectory's sample(t) takes an array of times [s] and returns a dict of arrays:
    p (n, 3) position, v (n, 3) velocity, a (n, 3) acceleration,
    yaw (n,) heading [rad, ENU, continuous: not wrapped], yaw_rate (n,) [rad/s]
The node samples it at the MPC's shooting nodes (now + k * Tf / N) every control step.
"""

import math

import numpy as np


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
