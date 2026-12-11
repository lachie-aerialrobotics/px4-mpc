"""Skinned whale mesh for whale_sim: bend poses, Gazebo meshes and above-water footprints.

Reads a rigged glTF binary (the CC-BY-4.0 Sketchfab "Blue Whale - Textured" by Bohdan Lvov, kept
unmodified in PX4-gazebo-models models/blue_whale) with numpy alone, and poses its spine:

  - frame: metres, Gazebo axes (x forward, y left, z up), origin at the centre of the rest-pose
    body's bounding box, body length `length` (the file carries a x286 root scale and y-up axes);
  - bend b in [-1, 1]: each spine joint is rotated about its own x axis by b * BEND[joint] (rad).
    b < 0 arches the back (tail down, as when rounding into a dive), b > 0 curls the tail up.
    Poses are precomputed at `levels` evenly spaced bends; callers pick the nearest level.

Used for both sides of the sim, so they agree exactly:
  - write_obj(): one textured OBJ per bend level, which gz_whales shows in Gazebo;
  - footprint(): the cells where the posed whale's top surface is above the water (z > 0), seen
    from above: the "exposed back" whale_sim turns into masks.

Gazebo's own skeletal animation (actors) was tried first: Ogre crashed on NaN keyframes when the
animation time was set from a plugin, hence the precomputed static poses.
"""

import json
import os
import struct

import numpy as np

# Spine joints of the Sketchfab rig, head to tail (locator3 is the root, at the head end)
BEND = {'locator4': 0.22, 'locator5': 0.30, 'locator6': 0.38}  # rad at |b| = 1


def _quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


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

    def local(self, i, extra):
        n = self.j['nodes'][i]
        if 'matrix' in n:
            return np.array(n['matrix']).reshape(4, 4).T
        M = np.eye(4)
        R = _quat_mat(n.get('rotation', [0, 0, 0, 1]))
        if i in extra:
            R = R @ extra[i]
        M[:3, :3] = R * np.array(n.get('scale', [1, 1, 1]))
        M[:3, 3] = n.get('translation', [0, 0, 0])
        return M

    def world(self, i, extra):
        M = self.local(i, extra)
        while i in self.parent:
            i = self.parent[i]
            M = self.local(i, extra) @ M
        return M

    def meshes(self, extra=None):
        """[(vertices (n, 3) in the file's world frame, faces (m, 3), uv (n, 2), skinned)]"""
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
                    Jm = np.array([self.world(jn, extra) @ ibm[k] for k, jn in enumerate(sk['joints'])])
                    J = self.acc(p['attributes']['JOINTS_0'])
                    W = self.acc(p['attributes']['WEIGHTS_0'])
                    W = W / W.sum(1, keepdims=True)
                    vw = np.zeros((len(v), 4))
                    for c in range(J.shape[1]):
                        vw += W[:, c:c + 1] * np.einsum('nij,nj->ni', Jm[J[:, c]], vh)
                    v = vw[:, :3]
                else:
                    v = (self.world(ni, extra) @ vh.T).T[:, :3]
                out.append((v, f, uv, 'skin' in n))
        return out


class WhaleMesh:
    def __init__(self, path, length=9.0, levels=17):
        g = _Glb(path)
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
        self.faces, self.uvs, self.verts = [], [], []  # verts[level] = list per sub-mesh
        for k, b in enumerate(self.bends):
            extra = {g.names.index(name): _rx(b * a) for name, a in BEND.items()}
            meshes = g.meshes(extra)
            if k == 0:
                self.faces = [f for _, f, _, _ in meshes]
                self.uvs = [uv for _, _, uv, _ in meshes]
                offs = np.cumsum([0] + [len(v) for v, _, _, _ in meshes])
                self._all_faces = np.vstack([f + o for (_, f, _, _), o in zip(meshes, offs)])
            self.verts.append([self._to_gz(v) for v, _, _, _ in meshes])
        self._all_verts = [np.vstack(vs) for vs in self.verts]

    def _to_gz(self, v):
        p = (v - self._centre) * self._scale
        return np.c_[p[:, 2], p[:, 0], p[:, 1]]

    def level(self, bend):
        return int(round((min(max(bend, -1.0), 1.0) + 1.0) / 2.0 * (self.levels - 1)))

    def write_obj(self, out_dir):
        """bend_<k>.obj for every level (+ whale.mtl, whale.png) in out_dir; returns the paths."""
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'whale.png'), 'wb') as f:
            f.write(self.texture)
        with open(os.path.join(out_dir, 'whale.mtl'), 'w') as f:
            f.write('newmtl skin\nKa 1 1 1\nKd 1 1 1\nKs 0.15 0.15 0.15\nNs 20\nmap_Kd whale.png\n')
        paths = []
        for k in range(self.levels):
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
            path = os.path.join(out_dir, f'bend_{k:02d}.obj')
            with open(path, 'w') as f:
                f.write('\n'.join(lines) + '\n')
            paths.append(path)
        return paths

    def posed(self, level, x, y, z, yaw, pitch, scale=1.0):
        """World vertices (Gazebo world / ENU) of the whole mesh at a bend level and pose
        (roll 0, pitch > 0 = nose down, as Gazebo's RPY)."""
        cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
        R = np.array([[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0.0, cp]])
        return scale * self._all_verts[level] @ R.T + np.array([x, y, z])

    def footprint(self, level, x, y, z, yaw, pitch, scale=1.0, res=0.15, depth=0.0):
        """Cells (seen from above) where the posed whale's top surface is above z = -depth
        (depth > 0: also the shallow parts under the water, which can be seen from the air).
        Returns (x0, y0, grid) with grid[row = y, col = x] boolean and cell (i, j) centred at
        (x0 + (j + 0.5) res, y0 + (i + 0.5) res); None if nothing is above water."""
        V = self.posed(level, x, y, z, yaw, pitch, scale)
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
