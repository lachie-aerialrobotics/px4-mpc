"""Skinned whale mesh for whale_sim: bend poses, Gazebo meshes and above-water footprints.

Reads a rigged glTF binary (the CC-BY-4.0 Sketchfab "Blue Whale - Textured" by Bohdan Lvov, kept
unmodified in PX4-gazebo-models models/blue_whale) with numpy alone, and poses its spine:

  - frame: metres, Gazebo axes (x forward, y left, z up), origin at the centre of the rest-pose
    body's bounding box, body length `length` (the file carries a x286 root scale and y-up axes);
  - poses, precomputed (Gazebo shows one static mesh per pose; callers pick the nearest):
    - dive bends, indices 0..levels-1 (level()): bend b in [-1, 1], each spine joint rotated
      about its own x axis by b * BEND[joint] (rad), on top of the swim cycle's calmest frame.
      b < 0 arches the back (tail down, as when rounding into a dive), b > 0 curls the tail up;
    - swimming, after those (swim()): the file's own "Swimming" animation (a 4.1 s fluke stroke
      cycle with flipper and body motion, its swing scaled by `amplitude`, the tail carried
      low by a constant dive bend `swim_bend` so the flukes stay under water when cruising)
      sampled at `phases` phases, each with `turns` sideways
      bends of the spine (TURN, about the vertical) for curving into turns. Dive bend 0 is the
      swim frame at phase calm_phase, so the two sets join without a jump there.

Used for both sides of the sim, so they agree exactly:
  - write_obj(): one textured OBJ per bend level, which gz_whales shows in Gazebo;
  - footprint(): the cells where the posed whale's top surface is above the water (z > 0), seen
    from above: the "exposed back" whale_sim turns into masks.

Gazebo's own skeletal animation (actors) was tried first: Ogre crashed on NaN keyframes when the
animation time was set from a plugin, hence the precomputed static poses (the mesh is only ~2400
triangles, so even a hundred poses per whale cost the GPU next to nothing).
"""

import json
import os
import struct

import numpy as np

# Spine joints of the Sketchfab rig, head to tail (locator3 is the root, at the head end)
BEND = {'locator4': 0.22, 'locator5': 0.30, 'locator6': 0.38}  # rad at |b| = 1
# rad at |turn| = 1 (sideways); negative so a left turn (turn > 0) swings the tail to the inside
# of the turn (the body curves round the turn centre), ~37 deg over the tail at full turn
TURN = {'locator4': -0.13, 'locator5': -0.21, 'locator6': -0.30}
# Pectoral fins (left, right: mirror sign) and their pose range, as (sweep back about the
# vertical, lift about the body axis) in rad on top of the file's own: fin pose 0 = tucked along
# the flanks, 1 = splayed out sideways (the file's rest is ~0.7)
FIN = {'locator2': 1.0, 'locator1': -1.0}
FIN_TUCKED, FIN_SPLAYED = (0.85, 0.1), (-0.35, 0.25)


def _axis_angle(axis, a):
    x, y, z = axis / np.linalg.norm(axis)
    c, s, C = np.cos(a), np.sin(a), 1 - np.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def rpy_matrix(roll, pitch, yaw):
    """Rz(yaw) Ry(pitch) Rx(roll), as Gazebo's fixed-axis RPY."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class _Glb:
    """Minimal glTF 2.0 binary reader: node hierarchy, skinning, embedded images."""

    def __init__(self, path):
        b = open(path, 'rb').read()
        if b[:4] != b'glTF':
            raise ValueError(f'{path}: not a glTF binary')
        jl = struct.unpack('<I', b[12:16])[0]
        self.j = json.loads(b[20:20 + jl])
        self.b, self.bin = b, 20 + jl + 8
        self.names = [n.get('name', '') for n in self.j['nodes']]
        self.parent = {c: i for i, n in enumerate(self.j['nodes']) for c in n.get('children', [])}

    def acc(self, i):
        a = self.j['accessors'][i]
        bv = self.j['bufferViews'][a['bufferView']]
        n = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}[a['type']]
        dt = {5126: np.float32, 5123: np.uint16, 5125: np.uint32, 5121: np.uint8}[a['componentType']]
        isz = np.dtype(dt).itemsize
        off = self.bin + bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride') or n * isz
        raw = np.frombuffer(self.b, np.uint8, (a['count'] - 1) * stride + n * isz, off)
        out = np.lib.stride_tricks.as_strided(raw, (a['count'], n * isz), (stride, 1)).copy()
        out = out.view(dt).reshape(a['count'], n)
        return out.astype(np.float64) if dt == np.float32 else out.astype(np.int64)

    def image(self, i):
        bv = self.j['bufferViews'][self.j['images'][i]['bufferView']]
        o = self.bin + bv.get('byteOffset', 0)
        return self.b[o:o + bv['byteLength']]

    def animation(self, t):
        """{node: rotation quaternion} of the first animation at time t (linear keys, looped)."""
        a = self.j['animations'][0]
        out = {}
        for c in a['channels']:
            if c['target']['path'] != 'rotation':
                continue
            smp = a['samplers'][c['sampler']]
            ts, qs = self.acc(smp['input'])[:, 0], self.acc(smp['output'])
            tt = ts[0] + (t - ts[0]) % (ts[-1] - ts[0])
            k = int(np.clip(np.searchsorted(ts, tt) - 1, 0, len(ts) - 2))
            f = (tt - ts[k]) / (ts[k + 1] - ts[k])
            q0, q1 = qs[k], qs[k + 1]
            if np.dot(q0, q1) < 0:
                q1 = -q1
            q = (1 - f) * q0 + f * q1
            out[c['target']['node']] = q / np.linalg.norm(q)
        return out

    def anim_span(self):
        a = self.j['animations'][0]
        ts = self.acc(a['samplers'][a['channels'][0]['sampler']]['input'])[:, 0]
        return ts[0], ts[-1]

    def local(self, i, extra, anim=None):
        n = self.j['nodes'][i]
        if 'matrix' in n:
            return np.array(n['matrix']).reshape(4, 4).T
        M = np.eye(4)
        R = _quat_mat(anim[i] if anim and i in anim else n.get('rotation', [0, 0, 0, 1]))
        if i in extra:
            R = R @ extra[i]
        M[:3, :3] = R * np.array(n.get('scale', [1, 1, 1]))
        M[:3, 3] = n.get('translation', [0, 0, 0])
        return M

    def world(self, i, extra, anim=None):
        M = self.local(i, extra, anim)
        while i in self.parent:
            i = self.parent[i]
            M = self.local(i, extra, anim) @ M
        return M

    def meshes(self, extra=None, anim=None):
        """[(vertices (n, 3) in the file's world frame, faces (m, 3), uv (n, 2), skinned)]
        extra: {node: 3x3} rotations applied in the node's own frame after its rotation;
        anim: {node: quaternion} replacing the nodes' rest rotations (an animation frame)."""
        extra = extra or {}
        out = []
        for ni, n in enumerate(self.j['nodes']):
            if 'mesh' not in n:
                continue
            for p in self.j['meshes'][n['mesh']]['primitives']:
                v = self.acc(p['attributes']['POSITION'])
                f = self.acc(p['indices']).reshape(-1, 3)
                uv = self.acc(p['attributes']['TEXCOORD_0'])
                vh = np.c_[v, np.ones(len(v))]
                if 'skin' in n:
                    sk = self.j['skins'][n['skin']]
                    ibm = self.acc(sk['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1)
                    Jm = np.array([self.world(jn, extra, anim) @ ibm[k] for k, jn in enumerate(sk['joints'])])
                    J = self.acc(p['attributes']['JOINTS_0'])
                    W = self.acc(p['attributes']['WEIGHTS_0'])
                    W = W / W.sum(1, keepdims=True)
                    vw = np.zeros((len(v), 4))
                    for c in range(J.shape[1]):
                        vw += W[:, c:c + 1] * np.einsum('nij,nj->ni', Jm[J[:, c]], vh)
                    v = vw[:, :3]
                else:
                    v = (self.world(ni, extra, anim) @ vh.T).T[:, :3]
                out.append((v, f, uv, 'skin' in n))
        return out


class WhaleMesh:
    def __init__(self, path, length=9.0, levels=17, phases=20, turns=5, amplitude=0.5,
                 swim_bend=-0.3):
        g = _Glb(path)
        self.path, self.amplitude, self.swim_bend = path, float(amplitude), float(swim_bend)
        rest = g.meshes()
        body = np.vstack([v for v, _, _, skinned in rest if skinned])
        lo, hi = body.min(0), body.max(0)
        # file frame: y up, z forward (head) -> Gazebo: x forward, y left, z up
        self._centre = (lo + hi) / 2
        self._scale = length / (hi[2] - lo[2])
        self.length = length
        self.levels = int(levels)
        self.bends = np.linspace(-1.0, 1.0, self.levels)
        self.texture = g.image(0)  # base colour
        self.phases, self.turns = int(phases), int(turns)
        self.turn_values = np.linspace(-1.0, 1.0, self.turns)
        t0, t1 = g.anim_span()
        self.t0, self.cycle = t0, t1 - t0  # s, swim cycle at the animation's own pace
        frames = [g.animation(t0 + self.cycle * p / self.phases) for p in range(self.phases)]
        # stroke amplitude: the file's stroke lifts the flukes ~2 m (13 m whale) either way, out
        # of the water on every beat when cruising; scale each joint's swing about its mean
        self.means = {}
        for node in frames[0]:
            qs = np.array([fr[node] for fr in frames])
            qs[qs @ qs[0] < 0] *= -1
            mean = qs.mean(0)
            mean /= np.linalg.norm(mean)
            self.means[node] = mean
            for fr, q in zip(frames, qs):
                q = mean + amplitude * (q - mean)
                fr[node] = q / np.linalg.norm(q)
        # calmest frame: the spine closest to its rest pose (dive bends build on it)
        spine = [g.names.index(n) for n in BEND]

        def dev(fr):
            return sum(1 - abs(np.dot(fr[i], g.j['nodes'][i].get('rotation', [0, 0, 0, 1])))
                       for i in spine if i in fr)
        self.calm_phase = int(np.argmin([dev(fr) for fr in frames]))
        calm = frames[self.calm_phase]
        self.calm = calm
        # sideways axis per spine joint: the file's vertical (y) in the joint's own frame
        up = {}
        for name in TURN:
            i = g.names.index(name)
            Rw = g.world(i, {}, calm)[:3, :3]
            Rw = Rw / np.linalg.norm(Rw, axis=0)
            up[g.names.index(name)] = Rw.T @ np.array([0.0, 1.0, 0.0])
        self.up = up
        # fin pose axes per fin, in the fin joint's own frame: the vertical and the body axis
        P = np.array([[0.0, 0, 1], [1, 0, 0], [0, 1, 0]])  # file axes -> Gazebo axes
        self.fin_axes = {}
        for name, side in FIN.items():
            i = g.names.index(name)
            Rw = g.world(i, {}, calm)[:3, :3]
            Rw = Rw / np.linalg.norm(Rw, axis=0)
            self.fin_axes[i] = (side, Rw.T @ P.T @ np.array([0.0, 0, 1]),
                                Rw.T @ P.T @ np.array([1.0, 0, 0]))
        self._g = g
        self.faces, self.uvs, self.verts = [], [], []  # verts[pose] = list per sub-mesh
        poses = [({g.names.index(n): _rx(b * a) for n, a in BEND.items()}, calm) for b in self.bends]
        for p in range(self.phases):
            for q in self.turn_values:
                poses.append((self.swim_extra(q), frames[p]))
        for k, (extra, anim) in enumerate(poses):
            meshes = g.meshes(extra, anim)
            if k == 0:
                self.faces = [f for _, f, _, _ in meshes]
                self.uvs = [uv for _, _, uv, _ in meshes]
                offs = np.cumsum([0] + [len(v) for v, _, _, _ in meshes])
                self._all_faces = np.vstack([f + o for (_, f, _, _), o in zip(meshes, offs)])
            self.verts.append([self._to_gz(v) for v, _, _, _ in meshes])
        self.poses = len(poses)
        self._all_verts = [np.vstack(vs) for vs in self.verts]

    def frame(self, phase):
        """{node: quaternion} of the swim cycle at phase (cycles), swing scaled as the poses."""
        fr = self._g.animation(self.t0 + self.cycle * (phase % 1.0))
        for node, q in fr.items():
            m = self.means[node]
            q = q if np.dot(q, m) >= 0 else -q
            q = m + self.amplitude * (q - m)
            fr[node] = q / np.linalg.norm(q)
        return fr

    def turn_extra(self, turn):
        """{node: 3x3} sideways spine bend for turn in [-1, 1] (as the swim poses)."""
        names = self._g.names
        return {names.index(n): _axis_angle(self.up[names.index(n)], turn * a) for n, a in TURN.items()}

    def swim_extra(self, turn):
        """{node: 3x3} of the swim poses: the sideways bend for turn, then the tail carriage."""
        extra = self.turn_extra(turn)
        for node, R in self.bend_extra(self.swim_bend).items():
            extra[node] = extra[node] @ R if node in extra else R
        return extra

    def fin_extra(self, fin):
        """{node: 3x3} pectoral fin pose fin in [0 (tucked), 1 (splayed)]."""
        sweep = FIN_TUCKED[0] + fin * (FIN_SPLAYED[0] - FIN_TUCKED[0])
        lift = FIN_TUCKED[1] + fin * (FIN_SPLAYED[1] - FIN_TUCKED[1])
        return {i: _axis_angle(z, side * sweep) @ _axis_angle(x, side * lift)
                for i, (side, z, x) in self.fin_axes.items()}

    def bend_extra(self, bend):
        """{node: 3x3} dive bend b in [-1, 1] (as the dive poses, on the calm frame)."""
        names = self._g.names
        return {names.index(n): _rx(bend * a) for n, a in BEND.items()}

    def _to_gz(self, v):
        p = (v - self._centre) * self._scale
        return np.c_[p[:, 2], p[:, 0], p[:, 1]]

    def level(self, bend):
        """Pose index of the nearest dive bend."""
        return int(round((min(max(bend, -1.0), 1.0) + 1.0) / 2.0 * (self.levels - 1)))

    def swim(self, phase, turn):
        """Pose index of swim phase (cycles, any real) and sideways bend turn in [-1, 1]."""
        p = int(round(phase * self.phases)) % self.phases
        q = int(round((min(max(turn, -1.0), 1.0) + 1.0) / 2.0 * (self.turns - 1)))
        return self.levels + p * self.turns + q

    def write_obj(self, out_dir):
        """pose_<k>.obj for every pose (+ whale.mtl, whale.png) in out_dir; returns the paths."""
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'whale.png'), 'wb') as f:
            f.write(self.texture)
        with open(os.path.join(out_dir, 'whale.mtl'), 'w') as f:
            f.write('newmtl skin\nKa 1 1 1\nKd 1 1 1\nKs 0.15 0.15 0.15\nNs 20\nmap_Kd whale.png\n')
        paths = []
        for k in range(self.poses):
            lines, vo = ['mtllib whale.mtl', 'usemtl skin'], 1
            for p, fc, uv in zip(self.verts[k], self.faces, self.uvs):
                nrm = np.zeros_like(p)
                fn = np.cross(p[fc[:, 1]] - p[fc[:, 0]], p[fc[:, 2]] - p[fc[:, 0]])
                for c in range(3):
                    np.add.at(nrm, fc[:, c], fn)
                nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
                lines += [f'v {a:.4f} {b:.4f} {c:.4f}' for a, b, c in p]
                lines += [f'vt {u:.5f} {1 - w:.5f}' for u, w in uv]  # glTF v runs down
                lines += [f'vn {a:.4f} {b:.4f} {c:.4f}' for a, b, c in nrm]
                lines += ['f ' + ' '.join(f'{i + vo}/{i + vo}/{i + vo}' for i in tri) for tri in fc]
                vo += len(p)
            path = os.path.join(out_dir, f'pose_{k:03d}.obj')
            with open(path, 'w') as f:
                f.write('\n'.join(lines) + '\n')
            paths.append(path)
        return paths

    def posed(self, level, x, y, z, yaw, pitch, scale=1.0, roll=0.0):
        """World vertices (Gazebo world / ENU) of the whole mesh at a pose index and pose
        (pitch > 0 = nose down, roll > 0 = left side up, as Gazebo's RPY)."""
        R = rpy_matrix(roll, pitch, yaw)
        return scale * self._all_verts[level] @ R.T + np.array([x, y, z])

    def footprint(self, level, x, y, z, yaw, pitch, scale=1.0, res=0.15, depth=0.0, roll=0.0):
        """Cells (seen from above) where the posed whale's top surface is above z = -depth
        (depth > 0: also the shallow parts under the water, which can be seen from the air).
        Returns (x0, y0, grid) with grid[row = y, col = x] boolean and cell (i, j) centred at
        (x0 + (j + 0.5) res, y0 + (i + 0.5) res); None if nothing is above water."""
        V = self.posed(level, x, y, z, yaw, pitch, scale, roll)
        F = self._all_faces
        tz = V[F][:, :, 2]
        keep = tz.max(1) > -depth
        if depth > 0.0:
            # under the surface only the top of the body can be seen: drop downward-facing
            # triangles (counter-clockwise winding seen from outside, so normal z < 0)
            P = V[F]
            keep &= np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])[:, 2] > 0.0
        if not keep.any():
            return None
        T = V[F[keep]]  # (t, 3, 3)
        x0 = np.floor(T[:, :, 0].min() / res) * res
        y0 = np.floor(T[:, :, 1].min() / res) * res
        nx = int(np.ceil((T[:, :, 0].max() - x0) / res)) + 1
        ny = int(np.ceil((T[:, :, 1].max() - y0) / res)) + 1
        grid = np.zeros((ny, nx), bool)
        # rasterize every triangle over its cell bounding box, in buckets of similar size (a few
        # big triangles, e.g. on the fins, would otherwise set the window size for all of them)
        j0 = np.floor((T[:, :, 0].min(1) - x0) / res).astype(int)
        i0 = np.floor((T[:, :, 1].min(1) - y0) / res).astype(int)
        spans = np.ceil(np.ptp(T[:, :, :2], axis=1).max(1) / res).astype(int) + 2
        bucket = np.maximum(2, 2 ** np.ceil(np.log2(np.maximum(spans, 1))).astype(int))
        for span in np.unique(bucket):
            sel = bucket == span
            Ts, J0, I0 = T[sel], j0[sel], i0[sel]
            dj, di = np.meshgrid(np.arange(span), np.arange(span))
            J = J0[:, None, None] + dj  # (t, s, s)
            I = I0[:, None, None] + di
            px = x0 + (J + 0.5) * res
            py = y0 + (I + 0.5) * res
            a, b, c = Ts[:, 0], Ts[:, 1], Ts[:, 2]
            v0 = (b - a)[:, None, None, :2]
            v1 = (c - a)[:, None, None, :2]
            v2 = np.stack([px - a[:, None, None, 0], py - a[:, None, None, 1]], -1)
            d00 = (v0 * v0).sum(-1)
            d01 = (v0 * v1).sum(-1)
            d11 = (v1 * v1).sum(-1)
            d20 = (v2 * v0).sum(-1)
            d21 = (v2 * v1).sum(-1)
            den = d00 * d11 - d01 * d01
            with np.errstate(divide='ignore', invalid='ignore'):
                u = (d11 * d20 - d01 * d21) / den
                w = (d00 * d21 - d01 * d20) / den
            inside = (u >= -1e-6) & (w >= -1e-6) & (u + w <= 1 + 1e-6) & np.isfinite(u)
            zc = a[:, None, None, 2] + u * (b - a)[:, None, None, 2] + w * (c - a)[:, None, None, 2]
            hit = inside & (zc > -depth) & (I < ny) & (J < nx) & (I >= 0) & (J >= 0)
            grid[I[hit], J[hit]] = True
        if not grid.any():
            return None
        return x0, y0, grid
