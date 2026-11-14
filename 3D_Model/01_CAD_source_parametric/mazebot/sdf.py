"""Signed-distance helpers on broadcastable coordinate arrays x, y, z (negative = inside)."""
import numpy as np
from scipy.interpolate import PchipInterpolator


def smin(a, b, k):
    if k <= 0:
        return np.minimum(a, b)
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0, 1)
    return b * (1 - h) + a * h - k * h * (1 - h)


def smax(a, b, k):
    return -smin(-a, -b, k)


def prof(pts):
    pts = sorted(pts)
    xs = np.array([p[0] for p in pts], float); ys = np.array([p[1] for p in pts], float)
    f = PchipInterpolator(xs, ys, extrapolate=False)

    def g(x):
        return f(np.clip(x, xs[0], xs[-1]))
    return g


def _combine(qs):
    # qs: list of per-axis signed distances to slab pairs -> exact box sdf
    outside = np.sqrt(sum(np.maximum(q, 0) ** 2 for q in qs))
    inside = qs[0]
    for q in qs[1:]:
        inside = np.maximum(inside, q)
    return outside + np.minimum(inside, 0)


def box(x, y, z, lo, hi, r=0.0):
    lo = np.asarray(lo, float) + r; hi = np.asarray(hi, float) - r
    c = (lo + hi) / 2; h = (hi - lo) / 2
    qs = [np.abs(x - c[0]) - h[0], np.abs(y - c[1]) - h[1], np.abs(z - c[2]) - h[2]]
    return _combine(qs) - r


def cyl(x, y, z, axis, c, r, h0, h1):
    """cylinder, axis 0/1/2 through point c, extent [h0,h1] along axis"""
    P = (x, y, z)
    i, j = [k for k in range(3) if k != axis]
    radial = np.sqrt((P[i] - c[i]) ** 2 + (P[j] - c[j]) ** 2) - r
    t = P[axis]
    axial = np.maximum(h0 - t, t - h1)
    return _combine([radial, axial])


def cone_z(x, y, z, c, r0, r1, z0, z1):
    """truncated cone (countersink) along z: radius r0 at z0 -> r1 at z1 (approx sdf)"""
    t = np.clip((z - z0) / (z1 - z0), 0, 1)
    r = r0 + (r1 - r0) * t
    radial = (np.sqrt((x - c[0]) ** 2 + (y - c[1]) ** 2) - r) / np.sqrt(1 + ((r1 - r0) / (z1 - z0)) ** 2)
    axial = np.maximum(z0 - z, z - z1)
    return _combine([radial, axial])


def hex_z(x, y, z, c, af, z0, z1, rot=0.0):
    ca, sa = np.cos(rot), np.sin(rot)
    dx = x - c[0]; dy = y - c[1]
    u = ca * dx + sa * dy; v = -sa * dx + ca * dy
    d = None
    for k in range(3):
        a = k * np.pi / 3
        q = np.abs(np.cos(a) * u + np.sin(a) * v) - af / 2
        d = q if d is None else np.maximum(d, q)
    axial = np.maximum(z0 - z, z - z1)
    return _combine([d, axial])


def union(*ds):
    out = ds[0]
    for d in ds[1:]:
        out = np.minimum(out, d)
    return out


def inter(*ds):
    out = ds[0]
    for d in ds[1:]:
        out = np.maximum(out, d)
    return out


def sub(a, *bs):
    out = a
    for b in bs:
        out = np.maximum(out, -b)
    return out


def halfspace(x, y, z, n, d0):
    """signed distance to plane n.p = d0, positive where n.p > d0"""
    n = np.asarray(n, float); n = n / np.linalg.norm(n)
    return n[0] * x + n[1] * y + n[2] * z - d0
