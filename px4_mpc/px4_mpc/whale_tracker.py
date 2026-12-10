"""Whale tracking from ground-plane masks, and the ground target's lock onto a whale.

BlobTracker: the input is only a ground mask per frame (nav_msgs/OccupancyGrid layout: -1 unseen,
0 seen, 100 whale), e.g. a segmentation model's masks projected onto the ground. No identities
are assumed between frames: blobs (connected whale cells) are associated with tracks here
(nearest neighbour, gated), each track a constant-velocity Kalman filter on the blob centroid,
with length, width and body axis from the blob's second moments. A blob that touches the edge
of the camera's view is "truncated": its centroid and size are biased, so it counts with a
large measurement noise and doesn't update the size. Two whales whose masks touch are one blob
(one track follows it, the other coasts).

WhaleFollow: GroundTarget's lock state machine (see its docstring).
"""

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass
class Detection:
    p: np.ndarray        # centroid (2,)
    axis: float          # body axis angle [rad] (mod pi)
    length: float
    width: float
    area: float
    truncated: bool


@dataclass
class WhaleEstimate:
    id: int
    p: np.ndarray        # centre (2,), predicted to the requested time
    v: np.ndarray        # velocity (2,)
    heading: float       # [rad], body axis pointed along the motion when it is clear
    length: float
    width: float
    coasting: float      # seconds since last seen

    def local(self, point):
        """point (2,) in this whale's frame (x along the heading)."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        d = np.asarray(point, dtype=float) - self.p
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])

    def world(self, local):
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.p + np.array([c * local[0] - s * local[1], s * local[0] + c * local[1]])

    def overlaps_circle(self, centre, radius):
        """Does a circle touch the whale's ellipse (approximately: ellipse grown by radius)."""
        u, v = self.local(centre)
        a, b = 0.5 * self.length + radius, 0.5 * self.width + radius
        return (u / a) ** 2 + (v / b) ** 2 <= 1.0


class Track:
    def __init__(self, tid, det, t, meas_std):
        self.id = tid
        self.x = np.array([det.p[0], det.p[1], 0.0, 0.0])
        self.P = np.diag([meas_std ** 2, meas_std ** 2, 4.0, 4.0])
        self.t = t
        self.last_seen = t
        self.hits = 1
        self.length, self.width = det.length, det.width
        self.sized = not det.truncated
        self.axis2 = np.array([math.cos(2 * det.axis), math.sin(2 * det.axis)])
        self.heading = det.axis

    def predict(self, t, accel_noise):
        dt = t - self.t
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[0.5 * dt ** 2, 0], [0, 0.5 * dt ** 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + accel_noise ** 2 * G @ G.T
        self.t = t

    def correct(self, det, std, t):
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        S = H @ self.P @ H.T + std ** 2 * np.eye(2)
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (det.p - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P
        self.last_seen = t
        self.hits += 1
        if not det.truncated:
            k = 1.0 if not self.sized else 0.2
            self.length += k * (det.length - self.length)
            self.width += k * (det.width - self.width)
            self.sized = True
            a2 = np.array([math.cos(2 * det.axis), math.sin(2 * det.axis)])
            self.axis2 = self.axis2 + 0.3 * (a2 - self.axis2)
        self._resolve_heading()

    def _resolve_heading(self):
        axis = 0.5 * math.atan2(self.axis2[1], self.axis2[0])
        v = self.x[2:]
        ref = math.atan2(v[1], v[0]) if np.linalg.norm(v) > 0.3 else self.heading
        # the axis direction (axis or axis + pi) nearest the motion (or the previous heading)
        if math.cos(axis - ref) < 0.0:
            axis += math.pi
        self.heading = math.atan2(math.sin(axis), math.cos(axis))


class BlobTracker:
    def __init__(self, min_area=1.0, gate=4.0, max_coast=3.0, confirm_hits=3, accel_noise=1.0,
                 meas_std=0.3, meas_std_truncated=1.5):
        self.min_area = min_area
        self.gate = gate
        self.max_coast = max_coast
        self.confirm_hits = confirm_hits
        self.accel_noise = accel_noise
        self.meas_std = meas_std
        self.meas_std_truncated = meas_std_truncated
        self.tracks = []
        self.next_id = 1
        self.last_t = None

    @staticmethod
    def detect(grid, origin, res, min_area=1.0):
        """Blobs in a mask (rows = y, columns = x; origin = (x, y) of cell (0, 0)'s corner)."""
        whale = grid == 100
        labels, n = ndimage.label(whale, structure=np.ones((3, 3)))
        dets = []
        for i, sl in enumerate(ndimage.find_objects(labels), start=1):
            if sl is None:
                continue
            # one cell of margin, for the truncation test
            r0, r1 = max(sl[0].start - 1, 0), min(sl[0].stop + 1, grid.shape[0])
            c0, c1 = max(sl[1].start - 1, 0), min(sl[1].stop + 1, grid.shape[1])
            blob = labels[r0:r1, c0:c1] == i
            n_cells = int(blob.sum())
            area = n_cells * res * res
            if area < min_area:
                continue
            rows, cols = np.nonzero(blob)
            x = origin[0] + (cols + c0 + 0.5) * res
            y = origin[1] + (rows + r0 + 0.5) * res
            p = np.array([x.mean(), y.mean()])
            cov = np.cov(np.stack([x, y])) if n_cells > 2 else np.eye(2) * res ** 2
            evals, evecs = np.linalg.eigh(cov)
            major = evecs[:, 1]
            axis = math.atan2(major[1], major[0])
            length = 4.0 * math.sqrt(max(evals[1], 0.0))  # uniform ellipse: var = (L/2)^2 / 4
            width = 4.0 * math.sqrt(max(evals[0], 0.0))
            ring = ndimage.binary_dilation(blob) & ~blob
            sub = grid[r0:r1, c0:c1]
            touches_edge = (sl[0].start == 0 or sl[1].start == 0 or sl[0].stop == grid.shape[0]
                            or sl[1].stop == grid.shape[1])
            truncated = bool(np.any(sub[ring] == -1)) or touches_edge
            dets.append(Detection(p, axis, length, width, area, truncated))
        return dets

    def update(self, t, grid, origin, res):
        dets = self.detect(grid, origin, res, self.min_area)
        for tr in self.tracks:
            tr.predict(t, self.accel_noise)
        # greedy nearest-neighbour association within the gate
        pairs = []
        for i, tr in enumerate(self.tracks):
            gate = max(self.gate, 0.6 * tr.length)
            for j, d in enumerate(dets):
                dist = np.linalg.norm(d.p - tr.x[:2])
                if dist <= gate:
                    pairs.append((dist, i, j))
        used_t, used_d = set(), set()
        for dist, i, j in sorted(pairs):
            if i in used_t or j in used_d:
                continue
            used_t.add(i)
            used_d.add(j)
            d = dets[j]
            self.tracks[i].correct(d, self.meas_std_truncated if d.truncated else self.meas_std, t)
        for j, d in enumerate(dets):
            if j not in used_d:
                self.tracks.append(Track(self.next_id, d, t, self.meas_std))
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last_seen <= self.max_coast]
        self.last_t = t
        return dets

    def estimates(self, t):
        """Confirmed tracks, predicted (constant velocity) to time t."""
        out = []
        for tr in self.tracks:
            if tr.hits < self.confirm_hits:
                continue
            dt = max(t - tr.t, 0.0)
            out.append(WhaleEstimate(tr.id, tr.x[:2] + dt * tr.x[2:], tr.x[2:].copy(),
                                     tr.heading, tr.length, tr.width, max(t - tr.last_seen, 0.0)))
        return out


class WhaleFollow:
    """Lock the ground target's circle onto a whale, gently.

    idle -> candidate: a tracked whale touches the circle while the pilot is in the precise zone
            (no stick beyond it, aggressiveness ~0). Several: the nearest.
    candidate -> locked: the same whale for capture_time seconds.
    (While locked, GroundTarget also keeps its aggressiveness beta at least alpha x whale_beta.)
    locked: the circle moves with the whale: drift velocity = alpha (v_whale + pull), pull =
            pull_gain x (whale point - circle centre), at most max_pull. The whale point is an
            offset in the whale's frame, set at lock to where the circle already is (clamped into
            the whale, so the pull starts small), then moved by the pilot's stick (relative
            steering). alpha ramps 0 -> 1 over ramp_time.
    locked -> idle (released): the pilot pushes beyond the precise zone (stick fraction of the
            outer zone > release_stick); that whale is then ignored until the circle has left it.
            Or the tracker drops the whale (unseen for its max_coast): no block.
    Optional: align_yaw turns the heading towards the whale's at up to max_yaw_rate.
    """

    def __init__(self, capture_time=0.5, ramp_time=1.0, pull_gain=1.0, max_pull=3.0,
                 release_stick=0.15, offset_fill=0.4):
        self.capture_time = capture_time
        self.ramp_time = ramp_time
        self.pull_gain = pull_gain
        self.max_pull = max_pull
        self.release_stick = release_stick
        self.offset_fill = offset_fill  # the whale point stays within this fraction of the ellipse
        self.reset()

    def reset(self):
        self.state = 'idle'
        self.track_id = None      # candidate or locked whale
        self.since = None
        self.alpha = 0.0
        self.offset = np.zeros(2)  # whale frame
        self.blocked = None
        self.whale = None          # the locked / candidate whale's estimate
        self.drift = np.zeros(2)
        self.drift_yaw_rate = 0.0

    def clamp(self, local, whale):
        a = max(self.offset_fill * 0.5 * whale.length, 1e-3)
        b = max(self.offset_fill * 0.5 * whale.width, 1e-3)
        k = math.sqrt((local[0] / a) ** 2 + (local[1] / b) ** 2)
        return local / k if k > 1.0 else local

    def update(self, t, dt, whales, centre, radius, yaw, stick_velocity, stick_beyond, beta,
               align_yaw=False, max_yaw_rate=0.3):
        """whales: WhaleEstimate list (None: feature off). stick_velocity (2,): the pilot's
        commanded horizontal velocity; stick_beyond: 0..1 how far beyond the precise zone."""
        if whales is None:
            self.reset()
            return
        by_id = {w.id: w for w in whales}
        if self.blocked is not None:
            w = by_id.get(self.blocked)
            if w is None or not w.overlaps_circle(centre, radius):
                self.blocked = None

        if self.state == 'locked':
            w = by_id.get(self.track_id)
            if w is None or stick_beyond > self.release_stick:
                if w is not None:
                    self.blocked = self.track_id
                self.state, self.track_id, self.whale, self.alpha = 'idle', None, None, 0.0
            else:
                self.whale = w
                self.alpha = min(1.0, self.alpha + dt / self.ramp_time)
                c, s = math.cos(-w.heading), math.sin(-w.heading)
                sv = np.array([c * stick_velocity[0] - s * stick_velocity[1],
                               s * stick_velocity[0] + c * stick_velocity[1]])
                self.offset = self.clamp(self.offset + sv * dt, w)
                err = w.world(self.offset) - centre
                pull = self.pull_gain * err
                n = np.linalg.norm(pull)
                if n > self.max_pull:
                    pull *= self.max_pull / n
                self.drift = self.alpha * (w.v + pull)
                if align_yaw:
                    e = math.atan2(math.sin(w.heading - yaw), math.cos(w.heading - yaw))
                    self.drift_yaw_rate = self.alpha * max(-max_yaw_rate,
                                                           min(max_yaw_rate, 0.5 * e))
                else:
                    self.drift_yaw_rate = 0.0
                return

        self.drift = np.zeros(2)
        self.drift_yaw_rate = 0.0
        quiet = stick_beyond <= 0.0 and beta < 0.05
        touching = [w for w in whales
                    if w.id != self.blocked and w.overlaps_circle(centre, radius)]
        if not quiet or not touching:
            self.state, self.track_id, self.whale, self.since = 'idle', None, None, None
            return
        w = min(touching, key=lambda w: np.linalg.norm(w.p - centre))
        if self.state != 'candidate' or self.track_id != w.id:
            self.state, self.track_id, self.since = 'candidate', w.id, t
        self.whale = w
        if t - self.since >= self.capture_time:
            self.state = 'locked'
            self.alpha = 0.0
            self.offset = self.clamp(w.local(centre), w)
