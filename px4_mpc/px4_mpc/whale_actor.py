"""Gazebo actor whales: a skinned glb of whale_mesh's whale that Gazebo animates smoothly.

write_actor_glb() writes the whale of a WhaleMesh as a glTF binary that gz-common's loader and
Ogre animate correctly, with one animation clip holding every pose whale_sim asks for (each
segment is one swim cycle, `keys` keys from the file's own Swimming animation, swing scaled by
the WhaleMesh's amplitude, tail carried low; segments are `gap` s apart). The whale has two
pectoral fin poses, fins = (fin 0, fin 1) (WhaleMesh.fin_extra; per whale, so one file each):
  - swim segments (f, k), f = fin pose, k = 0..turns-1: the spine bent sideways by
    turn = -1 + 2 k / (turns - 1) (WhaleMesh.swim_extra);
  - fin change segments (from f, m): one cycle at turn level trans_levels[m] (every trans_every
    turn levels) while the fins move from fin pose f to the other, eased;
  - dive arches, per fin pose f: the calm frame with dive bend b (WhaleMesh.bend_extra) running
    from -1 to 1 over (arch_levels - 1) arch_dt s, so the clip time sets the bend continuously.
clip_time() maps a whale's state (whale_sim.Swimming.anim) to (base, offset, period, rate): the
WhaleActors Gazebo system (PX4 gz_plugins/whale_actors) plays clip time base + offset, advanced
at rate (s per s) between whale_sim's messages and wrapped into [0, period) (period > 0) or
held in [0, -period] (period < 0), so the animation runs smoothly at the render rate.

Why a rewritten file: the original carries a x286 scaled root with y-up axes, a bind pose that
differs from its rest pose and rotation-only tracks. gz-common takes key times from translation
keys (rotation-only joints load as 1 frame of length 0: frozen, and NaN when the time is set),
takes inverse(IBM) as each joint's bind transform, and ignores the actor's <skin><scale> for it.
So this writes:
  - the node hierarchy unchanged but rigid (scale and axis change pushed into translations), in
    whale_mesh's frame (x forward, y left, z up, origin at the rest body's bounding box centre),
    `length` m long (one file per whale size);
  - one skinned mesh (the body plus the eyes, rigid parts of their nodes), bound in its rest pose
    with rigid inverse bind matrices;
  - a constant translation track on every rotation track's key times.
The rest-pose binding moves vertices by at most ~1.5 cm from WhaleMesh's poses (at 9 m).
"""

import json
import math
import struct

import numpy as np

from px4_mpc.whale_mesh import _quat_mat

CLIP_DEFAULTS = dict(turns=49, keys=64, arch_levels=33, gap=0.02, arch_dt=0.1, trans_every=4)


def _mat_quat(R):
    """Rotation matrices (..., 3, 3) -> quaternions (..., 4) (x, y, z, w)."""
    R = np.asarray(R)
    d = np.stack([1 + R[..., 0, 0] - R[..., 1, 1] - R[..., 2, 2],
                  1 - R[..., 0, 0] + R[..., 1, 1] - R[..., 2, 2],
                  1 - R[..., 0, 0] - R[..., 1, 1] + R[..., 2, 2],
                  1 + R[..., 0, 0] + R[..., 1, 1] + R[..., 2, 2]], -1)
    q = np.sqrt(np.maximum(d, 0.0)) / 2
    q[..., 0] = np.copysign(q[..., 0], R[..., 2, 1] - R[..., 1, 2])
    q[..., 1] = np.copysign(q[..., 1], R[..., 0, 2] - R[..., 2, 0])
    q[..., 2] = np.copysign(q[..., 2], R[..., 1, 0] - R[..., 0, 1])
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def clip_layout(mesh, turns, keys, arch_levels, gap, arch_dt, trans_every):
    """Where everything is in the clip (the same for every whale of a mesh)."""
    seg = mesh.cycle + gap
    trans_levels = list(range(0, turns, trans_every))
    t_trans = 2 * turns * seg
    t_arch = t_trans + 2 * len(trans_levels) * seg
    return dict(cycle=mesh.cycle, seg=seg, turns=turns, keys=keys, trans_levels=trans_levels,
                t_trans=t_trans, t_arch=t_arch, arch_levels=arch_levels, arch_dt=arch_dt,
                arch_seg=arch_levels * arch_dt + gap)


def turn_level(clip, turn):
    return int(round((min(max(turn, -1.0), 1.0) + 1.0) / 2.0 * (clip['turns'] - 1)))


def turn_value(clip, k):
    return -1.0 + 2.0 * k / (clip['turns'] - 1)


def clip_time(clip, anim):
    """(base, offset, period, rate) of a whale state anim (whale_sim.Swimming.anim):
    ('swim', fin, turn, cycles, cycles per s) | ('fin', from fin, m, progress 0..1, cycles per s)
    | ('dive', fin, bend, bend per s)."""
    C = clip['cycle']
    if anim[0] == 'swim':
        _, f, turn, cycles, rate = anim
        base = (f * clip['turns'] + turn_level(clip, turn)) * clip['seg']
        return base, C * (cycles - math.floor(cycles)), C, C * rate
    if anim[0] == 'fin':
        _, f, m, progress, rate = anim
        base = clip['t_trans'] + (f * len(clip['trans_levels']) + m) * clip['seg']
        return base, C * min(max(progress, 0.0), 1.0), -C, C * rate
    _, f, bend, bend_rate = anim
    span = (clip['arch_levels'] - 1) * clip['arch_dt']
    b = min(max(bend, -1.0), 1.0)
    return clip['t_arch'] + f * clip['arch_seg'], (b + 1.0) / 2.0 * span, -span, bend_rate * span / 2.0


def clip_frames(mesh, keys):
    """The swim cycle's keys (whale independent: compute once, pass to clip_tracks)."""
    return [mesh.frame(j / keys) for j in range(keys + 1)]


def clip_tracks(mesh, fins, turns, keys, arch_levels, gap, arch_dt, trans_every, frames=None):
    """(times, {node: (n, 4) quaternions}) of the whole clip for fin poses fins (independent of
    the whale's size)."""
    clip = clip_layout(mesh, turns, keys, arch_levels, gap, arch_dt, trans_every)
    frames = frames or clip_frames(mesh, keys)
    nodes = list(frames[0])
    Rf = {n: np.array([_quat_mat(fr[n]) for fr in frames]) for n in nodes}  # (keys + 1, 3, 3)
    Rcalm = {n: _quat_mat(mesh.calm[n]) for n in nodes}
    phase_t = mesh.cycle * np.arange(keys + 1) / keys
    times, tracks = [], {n: [] for n in nodes}

    def add(t, R, extras):
        """Keys at times t: per node, R[n] (k, 3, 3) times extras (dict or one dict per key)."""
        times.append(np.asarray(t, float))
        for n in nodes:
            if isinstance(extras, dict):
                Rk = R[n] @ extras[n] if n in extras else R[n]
            else:
                Rk = np.array([R[n][i] @ e[n] if n in e else R[n][i] for i, e in enumerate(extras)])
            tracks[n].append(_mat_quat(Rk))

    def merged(*ds):
        out = {}
        for d in ds:
            for n, R in d.items():
                out[n] = out[n] @ R if n in out else R
        return out
    for f in range(2):
        fin = mesh.fin_extra(fins[f])
        for k in range(turns):
            add(clip['seg'] * (f * turns + k) + phase_t, Rf,
                merged(mesh.swim_extra(turn_value(clip, k)), fin))
    for f in range(2):
        for m, k in enumerate(clip['trans_levels']):
            swim = mesh.swim_extra(turn_value(clip, k))
            u = np.arange(keys + 1) / keys
            u = 0.5 - 0.5 * np.cos(np.pi * u)  # eased
            extras = [merged(swim, mesh.fin_extra(fins[f] + (fins[1 - f] - fins[f]) * e)) for e in u]
            add(clip['t_trans'] + clip['seg'] * (f * len(clip['trans_levels']) + m) + phase_t, Rf, extras)
    L = arch_levels
    Rc = {n: np.repeat(Rcalm[n][None], L, 0) for n in nodes}
    for f in range(2):
        fin = mesh.fin_extra(fins[f])
        extras = [merged(mesh.bend_extra(-1.0 + 2.0 * i / (L - 1)), fin) for i in range(L)]
        add(clip['t_arch'] + f * clip['arch_seg'] + arch_dt * np.arange(L), Rc, extras)
    # a copy of the last key one step on: Gazebo loops the clip, so its very end shows its start
    add([clip['t_arch'] + clip['arch_seg'] + arch_dt * L], {n: Rc[n][-1:] for n in nodes}, [extras[-1]])
    out = {}
    for n in nodes:
        qs = np.vstack(tracks[n])
        for i in range(1, len(qs)):  # keep neighbouring keys on the same hemisphere
            if qs[i] @ qs[i - 1] < 0:
                qs[i] = -qs[i]
        out[n] = qs
    return np.concatenate(times), out


def write_actor_glb(mesh, dst, length, tracks=None, **clip):
    """Write the actor glb of `mesh` (a whale_mesh.WhaleMesh) at `length` m to dst. tracks:
    clip_tracks()'s result (default: both fin poses at the file's own). Returns the layout."""
    clip = dict(CLIP_DEFAULTS, **clip)
    from px4_mpc.whale_mesh import _Glb
    g = _Glb(mesh.path)
    J = g.j
    # file world -> whale_mesh frame (x = file z, y = file x, z = file y), centred, scaled
    P = np.array([[0.0, 0, 1], [1, 0, 0], [0, 1, 0]])
    k = mesh._scale * length / mesh.length
    G = np.eye(4)
    G[:3, :3] = k * P
    G[:3, 3] = -k * P @ mesh._centre

    root = J['scenes'][0]['nodes'][0]
    order, stack = [], [root]
    while stack:  # depth first, parents first
        i = stack.pop()
        order.append(i)
        stack.extend(reversed(J['nodes'][i].get('children', [])))
    new_index = {old: n for n, old in enumerate(order)}
    W = {}  # rigid rest world transforms in the new frame
    for i in order:
        X = G @ g.world(i, {})
        s = np.linalg.norm(X[:3, :3], axis=0)
        if not np.allclose(s, s[0], rtol=1e-4):
            raise ValueError(f'{J["nodes"][i].get("name")}: non-uniform scale {s}')
        W[i] = np.eye(4)
        W[i][:3, :3], W[i][:3, 3] = X[:3, :3] / s, X[:3, 3]
    nodes = []
    for i in order:
        n = J['nodes'][i]
        par = g.parent.get(i)
        L = W[i] if par is None else np.linalg.inv(W[par]) @ W[i]
        node = {'name': n.get('name', f'node{i}'), 'rotation': _mat_quat(L[:3, :3]).tolist(),
                'translation': L[:3, 3].tolist()}
        kids = [new_index[c] for c in n.get('children', []) if c in new_index]
        if kids:
            node['children'] = kids
        nodes.append(node)
    # the animation replaces local rotations, so the animated nodes' locals must be the file's
    for c in J['animations'][0]['channels']:
        i = c['target']['node']
        Lo = g.local(i, {})[:3, :3]
        if not np.allclose(Lo / np.linalg.norm(Lo, axis=0), _quat_mat(nodes[new_index[i]]['rotation']),
                           atol=1e-3):
            raise ValueError(f'{J["nodes"][i].get("name")}: animated node frame changed')

    # one skinned mesh in the rest pose, bound with rigid IBMs = inverse(rest world)
    skin = J['skins'][0]
    joints = [new_index[j] for j in skin['joints']]
    ibm0 = g.acc(skin['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1)
    Jm = np.array([g.world(jn, {}) @ ibm0[n] for n, jn in enumerate(skin['joints'])])
    ibms = [np.linalg.inv(W[jn]) for jn in skin['joints']]
    pos, uvs, jts, wts, faces, vo = [], [], [], [], [], 0
    for ni, n in enumerate(J['nodes']):
        if 'mesh' not in n:
            continue
        for p in J['meshes'][n['mesh']]['primitives']:
            v = g.acc(p['attributes']['POSITION'])
            f = g.acc(p['indices']).reshape(-1, 3)
            vh = np.c_[v, np.ones(len(v))]
            if 'skin' in n:
                ji = g.acc(p['attributes']['JOINTS_0'])
                w = g.acc(p['attributes']['WEIGHTS_0'])
                w = w / w.sum(1, keepdims=True)
                world = np.zeros((len(v), 4))
                for c in range(ji.shape[1]):
                    world += w[:, c:c + 1] * np.einsum('nij,nj->ni', Jm[ji[:, c]], vh)
            else:  # rigid part (the eyes): bound to its own node with weight 1
                world = (g.world(ni, {}) @ vh.T).T
                if new_index[ni] not in joints:
                    joints.append(new_index[ni])
                    ibms.append(np.linalg.inv(W[ni]))
                ji = np.zeros((len(v), 4), int)
                ji[:, 0] = joints.index(new_index[ni])
                w = np.zeros((len(v), 4))
                w[:, 0] = 1.0
            pos.append((G @ world.T).T[:, :3])
            uvs.append(g.acc(p['attributes']['TEXCOORD_0']))
            jts.append(ji)
            wts.append(w)
            faces.append(f + vo)
            vo += len(v)
    pos, uvs, jts, wts, faces = map(np.vstack, (pos, uvs, jts, wts, faces))
    nrm = np.zeros_like(pos)
    fn = np.cross(pos[faces[:, 1]] - pos[faces[:, 0]], pos[faces[:, 2]] - pos[faces[:, 0]])
    for c in range(3):
        np.add.at(nrm, faces[:, c], fn)
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12

    blob, views, accs = bytearray(), [], []

    def add(arr, comp, typ, target=None, minmax=False):
        data = np.ascontiguousarray(arr).tobytes()
        while len(blob) % 4:
            blob.append(0)
        view = {'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(data)}
        if target:
            view['target'] = target
        views.append(view)
        blob.extend(data)
        a = {'bufferView': len(views) - 1, 'componentType': comp, 'count': len(arr), 'type': typ}
        if minmax:
            a['min'] = np.asarray(arr).min(0).reshape(-1).tolist()
            a['max'] = np.asarray(arr).max(0).reshape(-1).tolist()
        accs.append(a)
        return len(accs) - 1

    F, U16, U32 = 5126, 5123, 5125
    attrs = {'POSITION': add(pos.astype('<f4'), F, 'VEC3', 34962, True),
             'NORMAL': add(nrm.astype('<f4'), F, 'VEC3', 34962),
             'TEXCOORD_0': add(uvs.astype('<f4'), F, 'VEC2', 34962),
             'JOINTS_0': add(jts.astype('<u2'), U16, 'VEC4', 34962),
             'WEIGHTS_0': add(wts.astype('<f4'), F, 'VEC4', 34962)}
    a_idx = add(faces.reshape(-1).astype('<u4'), U32, 'SCALAR', 34963)
    a_ibm = add(np.array(ibms).transpose(0, 2, 1).reshape(-1, 16).astype('<f4'), F, 'MAT4')
    png = g.image(0)
    while len(blob) % 4:
        blob.append(0)
    views.append({'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(png)})
    blob.extend(png)
    img_view = len(views) - 1

    # the clip: rotation tracks + constant translation tracks on the same key times
    times, quats = tracks if tracks is not None else clip_tracks(mesh, (0.7, 0.7), **clip)
    a_t = add(times.astype('<f4').reshape(-1, 1), F, 'SCALAR', None, True)
    samplers, channels = [], []
    for old, qs in quats.items():
        node = new_index[old]
        tr = np.tile(np.array(nodes[node]['translation'], '<f4'), (len(times), 1))
        samplers += [{'input': a_t, 'output': add(qs.astype('<f4'), F, 'VEC4'), 'interpolation': 'LINEAR'},
                     {'input': a_t, 'output': add(tr, F, 'VEC3'), 'interpolation': 'LINEAR'}]
        channels += [{'sampler': len(samplers) - 2, 'target': {'node': node, 'path': 'rotation'}},
                     {'sampler': len(samplers) - 1, 'target': {'node': node, 'path': 'translation'}}]
    nodes.append({'name': 'whale_body', 'mesh': 0, 'skin': 0})
    gl = {
        'asset': {'version': '2.0', 'generator': 'px4-mpc whale_actor (from "Blue Whale - '
                  'Textured" by Bohdan Lvov, CC-BY-4.0)'},
        'scene': 0, 'scenes': [{'nodes': [0, len(nodes) - 1]}],
        'nodes': nodes,
        'meshes': [{'name': 'whale', 'primitives': [{'attributes': attrs, 'indices': a_idx,
                                                      'material': 0}]}],
        'skins': [{'joints': joints, 'inverseBindMatrices': a_ibm, 'skeleton': 0}],
        'materials': [{'name': 'skin', 'pbrMetallicRoughness': {
            'baseColorTexture': {'index': 0}, 'metallicFactor': 0.0, 'roughnessFactor': 0.6}}],
        'textures': [{'source': 0}],
        'images': [{'bufferView': img_view, 'mimeType': 'image/png'}],
        'animations': [{'name': 'Swimming', 'samplers': samplers, 'channels': channels}],
        'accessors': accs, 'bufferViews': views, 'buffers': [{'byteLength': len(blob)}],
    }
    js = json.dumps(gl, separators=(',', ':')).encode()
    js += b' ' * (-len(js) % 4)
    while len(blob) % 4:
        blob.append(0)
    with open(dst, 'wb') as f:
        f.write(b'glTF' + struct.pack('<II', 2, 12 + 8 + len(js) + 8 + len(blob))
                + struct.pack('<I', len(js)) + b'JSON' + js
                + struct.pack('<I', len(blob)) + b'BIN\0' + bytes(blob))
    return clip_layout(mesh, **clip)
