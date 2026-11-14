"""Grid evaluation of SDF parts + marching cubes (scikit-image, Lewiner) + mesh checks."""
import numpy as np
from skimage.measure import marching_cubes


def grid_axes(lo, hi, h):
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    n = np.ceil((hi - lo) / h).astype(int) + 1
    return [lo[i] + h * np.arange(n[i]) for i in range(3)]


def eval_grid(field_fn, lo, hi, h, slab=40, pad=2):
    """field_fn(X, Y, Z, h) -> float array (broadcast shape). X sliced with 1-voxel halo for gradients."""
    xs, ys, zs = grid_axes(np.asarray(lo) - pad * h, np.asarray(hi) + pad * h, h)
    vol = np.empty((len(xs), len(ys), len(zs)), np.float32)
    for i0 in range(0, len(xs), slab):
        i1 = min(len(xs), i0 + slab)
        a = max(0, i0 - 3); b = min(len(xs), i1 + 3)
        f = field_fn(xs[a:b, None, None], ys[None, :, None], zs[None, None, :], h)
        f = np.broadcast_to(f, (b - a, len(ys), len(zs)))
        vol[i0:i1] = f[i0 - a:i0 - a + (i1 - i0)]
    return vol, (xs, ys, zs)


def mc(vol, axes, h):
    xs, ys, zs = axes
    # force outside on the domain boundary so surfaces close
    vol[0] = np.maximum(vol[0], h); vol[-1] = np.maximum(vol[-1], h)
    vol[:, 0] = np.maximum(vol[:, 0], h); vol[:, -1] = np.maximum(vol[:, -1], h)
    vol[:, :, 0] = np.maximum(vol[:, :, 0], h); vol[:, :, -1] = np.maximum(vol[:, :, -1], h)
    if vol.min() >= 0:
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    V, F, _, _ = marching_cubes(vol, 0.0, spacing=(h, h, h), allow_degenerate=False, method='lewiner')
    V = V + np.array([xs[0], ys[0], zs[0]])
    # skimage returns faces with normals pointing toward increasing values (outward for sdf) -> keep, then verify
    return V.astype(np.float64), F.astype(np.int64)


def clean(V, F):
    """remove unreferenced verts and zero-area faces"""
    a = V[F[:, 1]] - V[F[:, 0]]; b = V[F[:, 2]] - V[F[:, 0]]
    area = 0.5 * np.linalg.norm(np.cross(a, b), axis=1)
    F = F[area > 1e-12]
    used = np.unique(F)
    remap = -np.ones(len(V), np.int64); remap[used] = np.arange(len(used))
    return V[used], remap[F]


def components(F, nv):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    A = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(nv, nv))
    n, lab = connected_components(A, directed=False)
    return n, lab


def keep_largest(V, F, min_frac=0.0):
    n, lab = components(F, len(V))
    if n <= 1:
        return V, F, 1, 0
    fl = lab[F[:, 0]]
    cnt = np.bincount(fl, minlength=n)
    keep = cnt >= max(cnt.max() * min_frac, 1)
    if min_frac == 0.0:
        keep = cnt == cnt.max()
    F2 = F[keep[fl]]
    V2, F2 = clean(V, F2)
    return V2, F2, n, int((~keep).sum())


def check(V, F):
    """manifold / watertight / orientation / volume / degenerate checks"""
    e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    es = np.sort(e, axis=1)
    key = es[:, 0] * (len(V) + 1) + es[:, 1]
    _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    boundary = int((cnt == 1).sum()); nonman = int((cnt > 2).sum())
    # orientation: each undirected edge should appear once in each direction
    dkey = e[:, 0] * (len(V) + 1) + e[:, 1]
    dup_dir = len(dkey) - len(np.unique(dkey))
    a = V[F[:, 1]] - V[F[:, 0]]; b = V[F[:, 2]] - V[F[:, 0]]
    cr = np.cross(a, b)
    area = 0.5 * np.linalg.norm(cr, axis=1)
    vol = np.einsum('ij,ij->i', V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6
    ncomp, _ = components(F, len(V))
    return dict(verts=len(V), faces=len(F), boundary_edges=boundary, nonmanifold_edges=nonman,
                inconsistent_orientation_edges=int(dup_dir), degenerate_faces=int((area < 1e-10).sum()),
                min_face_area=float(area.min()) if len(area) else 0, volume_mm3=float(vol), shells=int(ncomp),
                bbox_min=V.min(0).round(3).tolist(), bbox_max=V.max(0).round(3).tolist())


def fill_small_holes(V, F, max_loop=24):
    """close tiny boundary loops left by marching-cubes ambiguities (fan triangulation). returns V,F,n_filled"""
    e = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    es = np.sort(e, 1)
    key = es[:, 0] * (len(V) + 1) + es[:, 1]
    u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    bmask = cnt[inv] == 1
    be = e[bmask]                       # directed boundary edges (a->b) as in faces
    if len(be) == 0:
        return V, F, 0
    nxt = {}
    for a, b in be:
        nxt.setdefault(b, []).append(a)   # reverse direction to orient fill consistently
    used = set(); newF = []; nloops = 0
    for a0, b0 in be:
        if (a0, b0) in used:
            continue
        loop = [b0]; cur = b0; ok = True
        while True:
            cands = nxt.get(cur, [])
            if not cands:
                ok = False; break
            n = cands[0]
            if n == b0:
                break
            loop.append(n); cur = n
            if len(loop) > max_loop:
                ok = False; break
        for i in range(len(loop)):
            used.add((loop[(i + 1) % len(loop)], loop[i]))
        if ok and len(loop) >= 3:
            for i in range(1, len(loop) - 1):
                newF.append([loop[0], loop[i], loop[i + 1]])
            nloops += 1
    if newF:
        F = np.vstack([F, np.array(newF)])
    return V, F, nloops
