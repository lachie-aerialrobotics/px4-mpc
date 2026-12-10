"""Whale tracking from ground-plane masks, and the ground target's lock onto a whale.

BlobTracker: the input is only a ground mask per frame (nav_msgs/OccupancyGrid layout: -1 unseen,
0 seen, 100 whale), e.g. a segmentation model's masks projected onto the ground. No identities
are assumed between frames, and **no shape is fitted or assumed**: real masks are amorphous
(the simulator's ellipses are just a convenient source of masks).

Each track keeps a template, the blob's own cells in a body frame attached to the whale (origin
at the blob's centroid when the track started, arbitrary initial orientation). Each frame, a blob
is matched to a track (gated by centroid distance, or by cell overlap for a cut-off blob) and
registered against its template with point-to-plane 2D ICP (see icp) on the blob's *outline*:
whale cells next to seen water. (Registering all the cells doesn't work: inside a dense grid
every cell has an exact match at zero shift, so a moving blob looks still.) Cells next to unseen
ground or the grid's edge are not outline (the camera's view cuts the whale there), so a partly
seen whale registers on the part of its outline that is real. This gives the rigid motion
(x, y, rotation) that overlays them. A constant-velocity Kalman filter on (x, y, rotation)
smooths the motion and predicts between frames; a cut-off blob counts for less (its rotation a
quarter as much: a partial outline, e.g. only the rounded head end, shows it poorly). The
template is replaced by the new cells (placed with the raw ICP pose, so filter lag can't shift
the body frame) when the blob is fully in view, or when the old template was itself cut off and
the new blob is bigger.

Spots on the whale are body-frame points: they move and turn with it (WhaleEstimate.world /
point_velocity). Two whales whose masks touch are one blob (one track follows it, the other
coasts).

WhaleFollow: GroundTarget's lock state machine (see its docstring).
"""

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree


def _rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Blob:
    cells: np.ndarray    # (n, 2) world coordinates of the blob's cells (subsampled)
    edges: np.ndarray    # (m, 2) its outline cells: next to seen water (not unseen ground)
    centroid: np.ndarray
    area: float
    truncated: bool      # touches unseen cells or the grid's edge


def _subsample(pts, n_max):
    if len(pts) <= n_max:
        return pts
    return pts[np.linspace(0, len(pts) - 1, n_max).astype(int)]


def outline_normals(pts, k=7):
    """Unit normals of outline points (n, 2): the least-spread direction of each point's k
    nearest outline neighbours (local geometry only, no shape model)."""
    if len(pts) < 3:
        return np.tile([1.0, 0.0], (len(pts), 1))
    _, idx = cKDTree(pts).query(pts, k=min(k, len(pts)))
    nb = pts[idx] - pts[idx].mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', nb, nb)
    _, vecs = np.linalg.eigh(cov)
    return vecs[:, :, 0]


def icp(template, normals, tree, obs, pose, iters=20, max_match=2.0, min_match=0.45,
        rotate=True):
    """Rigid pose (x, y, th) placing template outline points (body frame, with unit normals)
    onto observed outline points obs (world): point-to-plane ICP, each observed point matched
    to its nearest template point and only its distance across the outline (along the normal)
    counted, so sliding along a straight stretch of outline costs nothing either way. (Point-
    to-point on grid cells under-estimates motion along long sides badly.) Directions the view
    doesn't constrain stay at the initial pose (damped least squares). The match distance
    tightens as it converges (max_match -> min_match), so outline the template hasn't seen
    stops pulling. rotate=False: translation only. Returns (pose, mean |distance| across the
    outline of the matched points, matched fraction)."""
    x, y, th = pose
    ncol = 3 if rotate else 2
    for it in range(iters):
        R = _rot(th)
        body = (obs - np.array([x, y])) @ R  # world -> body
        dist, idx = tree.query(body)
        keep = dist <= max(min_match, max_match * 0.6 ** it)
        if keep.sum() < 5:
            break
        q = template[idx[keep]] @ R.T + np.array([x, y])    # matched template points, world
        n = normals[idx[keep]] @ R.T                        # their normals, world
        b = np.einsum('ij,ij->i', n, obs[keep] - q)
        rel = q - np.array([x, y])
        A = np.zeros((len(b), ncol))
        A[:, 0:2] = n
        if rotate:
            A[:, 2] = n[:, 0] * -rel[:, 1] + n[:, 1] * rel[:, 0]
        lam = 1e-2 * len(b)
        d = np.linalg.solve(A.T @ A + lam * np.eye(ncol), A.T @ b)
        x, y = x + d[0], y + d[1]
        if rotate:
            # rotate about the pose origin: template points move by d_th x (q - t)
            th += d[2]
        if np.linalg.norm(d) < 1e-4:
            break
    R = _rot(th)
    dist, idx = tree.query((obs - np.array([x, y])) @ R)
    good = dist <= 0.5
    if not good.any():
        return (x, y, th), np.inf, 0.0
    q = template[idx[good]] @ R.T + np.array([x, y])
    n = normals[idx[good]] @ R.T
    across = np.abs(np.einsum('ij,ij->i', n, obs[good] - q))
    return (x, y, th), float(across.mean()), float(good.mean())


@dataclass
class WhaleEstimate:
    """A tracked whale at some time: body-frame pose, its rates, and the template."""
    id: int
    p: np.ndarray        # body frame origin (2,), world
    v: np.ndarray        # its velocity (2,)
    theta: float         # body frame rotation [rad]
    omega: float         # its rate [rad/s]
    points: np.ndarray   # template (n, 2), body frame
    tree: cKDTree        # on points
    snap: float          # spots further than this from a template cell snap onto it [m]
    coasting: float      # seconds since last seen

    def local(self, point):
        return (np.asarray(point, dtype=float) - self.p) @ _rot(self.theta)

    def world(self, local):
        return self.p + _rot(self.theta) @ np.asarray(local, dtype=float)

    def point_velocity(self, local):
        """World velocity of a body-frame point (translation + rotation)."""
        r = _rot(self.theta) @ np.asarray(local, dtype=float)
        return self.v + self.omega * np.array([-r[1], r[0]])

    def touches(self, centre, radius):
        """Is any whale cell within radius of centre?"""
        d, _ = self.tree.query(self.local(centre))
        return d <= radius

    def clamp(self, local):
        """A body-frame spot, snapped onto the nearest whale cell if it is off the whale."""
        d, i = self.tree.query(local)
        return np.array(local, dtype=float) if d <= self.snap else self.points[i].copy()

    @property
    def heading(self):
        """Direction of travel (no shape is used), or the body frame's if nearly still."""
        if np.linalg.norm(self.v) > 0.3:
            return math.atan2(self.v[1], self.v[0])
        return self.theta

    def outline_points(self, n_max=300):
        """Template cells in the world (for display)."""
        return (_subsample(self.points, n_max) @ _rot(self.theta).T) + self.p


class Track:
    MAX_TEMPLATE = 800

    def __init__(self, tid, blob, t, cfg):
        self.id = tid
        self.cfg = cfg
        self.s = np.array([blob.centroid[0], blob.centroid[1], 0.0, 0.0, 0.0, 0.0])  # x y th vx vy w
        p_std = cfg['meas_std']
        self.P = np.diag([p_std ** 2, p_std ** 2, 0.01, 4.0, 4.0, 0.04])
        self.t = t
        self.last_seen = t
        self.hits = 1
        self.set_template(blob, (blob.centroid[0], blob.centroid[1], 0.0))

    def set_template(self, blob, pose):
        x, y, th = pose
        self.template = _subsample((blob.cells - np.array([x, y])) @ _rot(th), self.MAX_TEMPLATE)
        self.tree = cKDTree(self.template)
        self.edges = (blob.edges - np.array([x, y])) @ _rot(th)
        self.edge_tree = cKDTree(self.edges) if len(self.edges) else None
        self.normals = outline_normals(self.edges)
        self.template_truncated = blob.truncated
        self.template_area = blob.area

    def predict(self, t):
        dt = t - self.t
        if dt <= 0.0:
            return
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        q_a, q_w = self.cfg['accel_noise'], self.cfg['rot_accel_noise']
        G = np.zeros((6, 3))
        G[0, 0] = G[1, 1] = G[2, 2] = 0.5 * dt ** 2
        G[3, 0] = G[4, 1] = G[5, 2] = dt
        Q = G @ np.diag([q_a ** 2, q_a ** 2, q_w ** 2]) @ G.T
        self.s = F @ self.s
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def correct(self, pose, truncated, t):
        """truncated (blob cut off by the camera's view): position trusted half, rotation a
        quarter as much (a partial outline, e.g. only the rounded head end, shows it poorly)."""
        H = np.zeros((3, 6))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        kp, kr = (2.0, 4.0) if truncated else (1.0, 1.0)
        Rm = np.diag([(kp * self.cfg['meas_std']) ** 2] * 2 + [(kr * self.cfg['meas_std_rot']) ** 2])
        innov = np.array(pose, dtype=float) - H @ self.s
        innov[2] = _wrap(innov[2])
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ innov
        self.s[2] = _wrap(self.s[2])
        self.P = (np.eye(6) - K @ H) @ self.P
        self.last_seen = t
        self.hits += 1

    def predicted_pose(self, t):
        dt = max(t - self.t, 0.0)
        return (self.s[0] + dt * self.s[3], self.s[1] + dt * self.s[4],
                _wrap(self.s[2] + dt * self.s[5]))

    def centroid_world(self, pose):
        return np.array(pose[:2]) + _rot(pose[2]) @ self.template.mean(axis=0)


class BlobTracker:
    def __init__(self, min_area=1.0, gate=4.0, max_coast=3.0, confirm_hits=3, accel_noise=1.0,
                 rot_accel_noise=0.2, meas_std=0.2, meas_std_rot=0.05, max_cells=1500,
                 max_residual=0.5, min_matched=0.5):
        self.cfg = dict(accel_noise=accel_noise, rot_accel_noise=rot_accel_noise,
                        meas_std=meas_std, meas_std_rot=meas_std_rot)
        self.min_area = min_area
        self.gate = gate
        self.max_coast = max_coast
        self.confirm_hits = confirm_hits
        self.max_cells = max_cells
        self.max_residual = max_residual
        self.min_matched = min_matched
        self.tracks = []
        self.next_id = 1
        self.res = 0.15

    def detect(self, grid, origin, res):
        """Blobs (connected whale cells) in a mask: rows = y, columns = x, origin = (x, y) of
        cell (0, 0)'s corner."""
        whale = grid == 100
        labels, _ = ndimage.label(whale, structure=np.ones((3, 3)))
        blobs = []
        for i, sl in enumerate(ndimage.find_objects(labels), start=1):
            if sl is None:
                continue
            r0, r1 = max(sl[0].start - 1, 0), min(sl[0].stop + 1, grid.shape[0])
            c0, c1 = max(sl[1].start - 1, 0), min(sl[1].stop + 1, grid.shape[1])
            blob = labels[r0:r1, c0:c1] == i
            area = float(blob.sum()) * res * res
            if area < self.min_area:
                continue
            rows, cols = np.nonzero(blob)
            cells = np.stack([origin[0] + (cols + c0 + 0.5) * res,
                              origin[1] + (rows + r0 + 0.5) * res], axis=1)
            ring = ndimage.binary_dilation(blob) & ~blob
            touches_edge = (sl[0].start == 0 or sl[1].start == 0 or sl[0].stop == grid.shape[0]
                            or sl[1].stop == grid.shape[1])
            sub = grid[r0:r1, c0:c1]
            truncated = bool(np.any(sub[ring] == -1)) or touches_edge
            # outline: whale cells with seen water among their 4 neighbours
            edge = blob & ndimage.binary_dilation(sub == 0)
            er, ec = np.nonzero(edge)
            edges = np.stack([origin[0] + (ec + c0 + 0.5) * res,
                              origin[1] + (er + r0 + 0.5) * res], axis=1)
            blobs.append(Blob(_subsample(cells, self.max_cells), edges, cells.mean(axis=0), area,
                              truncated))
        return blobs

    def update(self, t, grid, origin, res):
        self.res = res
        blobs = self.detect(grid, origin, res)
        for tr in self.tracks:
            tr.predict(t)
        pairs = []
        for i, tr in enumerate(self.tracks):
            pose = tr.predicted_pose(t)
            c = tr.centroid_world(pose)
            extent = float(np.max(np.linalg.norm(tr.template - tr.template.mean(axis=0), axis=1)))
            gate = max(self.gate, 0.6 * extent)
            for j, b in enumerate(blobs):
                d = float(np.linalg.norm(b.centroid - c))
                if d > gate:
                    # a cut-off blob's centroid is off the whale's: also accept by cell overlap
                    d_cells, _ = tr.tree.query((b.cells[::10] - np.array(pose[:2])) @ _rot(pose[2]))
                    if np.median(d_cells) > 1.0:
                        continue
                pairs.append((d, i, j))
        used_t, used_b = set(), set()
        for d, i, j in sorted(pairs):
            if i in used_t or j in used_b:
                continue
            tr, b = self.tracks[i], blobs[j]
            used_t.add(i)
            used_b.add(j)
            if tr.edge_tree is None or len(b.edges) < 10:
                tr.last_seen = t  # seen, but no outline to register: coast on the prediction
                continue
            pose, resid, matched = icp(tr.edges, tr.normals, tr.edge_tree, b.edges,
                                       tr.predicted_pose(t))
            if resid > self.max_residual or matched < self.min_matched:
                tr.last_seen = t  # seen but not registered (e.g. a new part of the outline)
                continue
            tr.correct(pose, b.truncated, t)
            if not b.truncated or (tr.template_truncated and b.area > tr.template_area):
                tr.set_template(b, pose)
        for j, b in enumerate(blobs):
            if j not in used_b:
                self.tracks.append(Track(self.next_id, b, t, self.cfg))
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last_seen <= self.max_coast]
        return blobs

    def estimates(self, t):
        """Confirmed tracks, predicted (constant velocity) to time t."""
        out = []
        for tr in self.tracks:
            if tr.hits < self.confirm_hits:
                continue
            x, y, th = tr.predicted_pose(t)
            out.append(WhaleEstimate(tr.id, np.array([x, y]), tr.s[3:5].copy(), th,
                                     float(tr.s[5]), tr.template, tr.tree, 1.5 * self.res,
                                     max(t - tr.last_seen, 0.0)))
        return out


class WhaleFollow:
    """Lock the ground target's circle onto a whale, gently.

    idle -> candidate: a tracked whale is under the circle (a whale cell within the radius) while
            the pilot's sticks are within the precise zone and the circle moves less than
            max_capture_speed relative to the whale. Several: the nearest. (No condition on the
            aggressiveness: after manoeuvring it stays high for seconds, and waiting for it made
            locking on very hard in flight.)
    candidate -> locked: the same whale for capture_time seconds.
    locked: the circle holds the spot on the whale where the pilot left it: a body-frame point
            (moves and turns with the whale), set at lock to the circle's centre (snapped onto the
            nearest whale cell if just off it), then moved by the pilot's sticks (relative
            steering). drift velocity = alpha (spot velocity + pull), pull = pull_gain x (spot -
            circle centre), at most max_pull; alpha ramps 0 -> 1 over ramp_time. (GroundTarget
            also keeps its aggressiveness at least alpha x whale_beta.)
    locked -> idle (released): the pilot pushes beyond the precise zone (stick fraction of the
            outer zone > release_stick); that whale is then ignored until the circle has left it,
            or the sticks have stayed in the precise zone for unblock_time (an accidental
            release over the whale recovers by itself). Or the tracker drops the whale (unseen
            for its max_coast): no block.
    Optional: align_yaw turns the heading towards the whale's direction of travel.
    """

    def __init__(self, capture_time=0.5, ramp_time=1.0, pull_gain=1.0, max_pull=3.0,
                 release_stick=0.15, max_capture_speed=3.0, unblock_time=2.0):
        self.capture_time = capture_time
        self.ramp_time = ramp_time
        self.pull_gain = pull_gain
        self.max_pull = max_pull
        self.release_stick = release_stick
        self.max_capture_speed = max_capture_speed
        self.unblock_time = unblock_time
        self.reset()

    def reset(self):
        self.state = 'idle'
        self.track_id = None      # candidate or locked whale
        self.since = None
        self.alpha = 0.0
        self.offset = np.zeros(2)  # the spot, whale body frame
        self.blocked = None
        self.quiet_since = None    # sticks within the precise zone since
        self.whale = None          # the locked / candidate whale's estimate
        self.drift = np.zeros(2)
        self.drift_yaw_rate = 0.0

    def update(self, t, dt, whales, centre, radius, yaw, stick_velocity, stick_beyond,
               circle_velocity, align_yaw=False, max_yaw_rate=0.3):
        """whales: WhaleEstimate list (None: feature off). stick_velocity (2,): the pilot's
        commanded horizontal velocity; stick_beyond: 0..1 how far beyond the precise zone;
        circle_velocity (2,): the circle's current velocity."""
        if whales is None:
            self.reset()
            return
        quiet = stick_beyond <= 0.0
        if not quiet:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = t
        by_id = {w.id: w for w in whales}
        if self.blocked is not None:
            w = by_id.get(self.blocked)
            if (w is None or not w.touches(centre, radius)
                    or (quiet and t - self.quiet_since >= self.unblock_time)):
                self.blocked = None

        if self.state == 'locked':
            w = by_id.get(self.track_id)
            if w is None or stick_beyond > self.release_stick:
                if w is not None:
                    self.blocked = self.track_id
                    self.quiet_since = None
                self.state, self.track_id, self.whale, self.alpha = 'idle', None, None, 0.0
            else:
                self.whale = w
                self.alpha = min(1.0, self.alpha + dt / self.ramp_time)
                sv = np.asarray(stick_velocity, dtype=float) @ _rot(w.theta)  # world -> body
                self.offset = w.clamp(self.offset + sv * dt)
                err = w.world(self.offset) - centre
                pull = self.pull_gain * err
                n = np.linalg.norm(pull)
                if n > self.max_pull:
                    pull *= self.max_pull / n
                self.drift = self.alpha * (w.point_velocity(self.offset) + pull)
                if align_yaw and np.linalg.norm(w.v) > 0.3:
                    e = _wrap(w.heading - yaw)
                    self.drift_yaw_rate = self.alpha * max(-max_yaw_rate,
                                                           min(max_yaw_rate, 0.5 * e))
                else:
                    self.drift_yaw_rate = 0.0
                return

        self.drift = np.zeros(2)
        self.drift_yaw_rate = 0.0
        cv = np.asarray(circle_velocity, dtype=float)
        touching = [w for w in whales
                    if w.id != self.blocked and w.touches(centre, radius)
                    and np.linalg.norm(cv - w.point_velocity(w.local(centre)))
                    < self.max_capture_speed]
        if not quiet or not touching:
            self.state, self.track_id, self.whale, self.since = 'idle', None, None, None
            return
        w = min(touching, key=lambda w: w.tree.query(w.local(centre))[0])
        if self.state != 'candidate' or self.track_id != w.id:
            self.state, self.track_id, self.since = 'candidate', w.id, t
        self.whale = w
        if t - self.since >= self.capture_time:
            self.state = 'locked'
            self.alpha = 0.0
            self.offset = w.clamp(w.local(centre))
