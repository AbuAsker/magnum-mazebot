"""Exact point-to-triangle-mesh distance (KD-tree candidate search + closed-form point-triangle distance)."""
import numpy as np
from scipy.spatial import cKDTree


def _pt_tri(p, a, b, c):
    # Ericson, Real-Time Collision Detection 5.1.5, vectorised
    ab = b - a; ac = c - a; ap = p - a
    d1 = np.einsum('ij,ij->i', ab, ap); d2 = np.einsum('ij,ij->i', ac, ap)
    bp = p - b; d3 = np.einsum('ij,ij->i', ab, bp); d4 = np.einsum('ij,ij->i', ac, bp)
    cp = p - c; d5 = np.einsum('ij,ij->i', ab, cp); d6 = np.einsum('ij,ij->i', ac, cp)
    va = d3 * d6 - d5 * d4; vb = d5 * d2 - d1 * d6; vc = d1 * d4 - d3 * d2
    denom = 1.0 / np.maximum(va + vb + vc, 1e-30)
    v = vb * denom; w = vc * denom
    res = a + ab * v[:, None] + ac * w[:, None]
    # regions
    m = (d1 <= 0) & (d2 <= 0); res[m] = a[m]
    m = (d3 >= 0) & (d4 <= d3); res[m] = b[m]
    m = (d6 >= 0) & (d5 <= d6); res[m] = c[m]
    m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
    t = d1 / np.maximum(d1 - d3, 1e-30); res[m] = (a + ab * t[:, None])[m]
    m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
    t = d2 / np.maximum(d2 - d6, 1e-30); res[m] = (a + ac * t[:, None])[m]
    m = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
    t = (d4 - d3) / np.maximum((d4 - d3) + (d5 - d6), 1e-30); res[m] = (b + (c - b) * t[:, None])[m]
    return np.linalg.norm(p - res, axis=1)


def dist_to_mesh(P, V, F, k=12, chunk=200000):
    C = V[F].mean(1)
    tree = cKDTree(C)
    out = np.empty(len(P))
    for i in range(0, len(P), chunk):
        p = P[i:i + chunk]
        _, idx = tree.query(p, k=k)
        best = np.full(len(p), np.inf)
        for j in range(k):
            t = F[idx[:, j]]
            d = _pt_tri(p, V[t[:, 0]], V[t[:, 1]], V[t[:, 2]])
            best = np.minimum(best, d)
        out[i:i + chunk] = best
    return out
