"""Magnum-Saber-style outer body: height-field mounds over a rounded, tumblehomed planform.
All styling profiles are editable control points (x, height) in mm (robot frame)."""
import numpy as np
from params import P
from sdf import smax, smin, prof

AX = P['axle_z']; XW = P['wheelbase'] / 2

# ---- longitudinal profiles (x -> top height) ----
A_FF = prof([(140, 30), (137, 38), (134, 44.5), (128, 51.5), (120, 58.5), (108, 65.2), (94, 70.6), (78, 74.3),
             (62, 75.7), (48, 75.2), (36, 72.0), (26, 66.0), (16, 58.0), (6, 50), (-8, 30)])                    # front fender pod
A_RS = prof([(16, 30), (4, 56), (-8, 67), (-22, 80.5), (-36, 87.8), (-52, 90.0), (-92, 90.2), (-108, 89.0),
             (-119, 86.3), (-126, 82), (-131, 75), (-134.5, 60)])                       # rear shoulder pod
A_MID = prof([(70, 30), (54, 58), (42, 72), (30, 83.0), (18, 87.2), (-14, 87.2), (-27, 85.4), (-40, 79), (-56, 64), (-72, 30)])
A_NOSE = prof([(140, 38), (136.5, 47), (131, 55.5), (121, 62.5), (108, 67.2), (96, 70.0), (80, 73.6),
               (62, 77.8), (46, 81.6), (32, 83.8), (18, 84.4), (2, 82), (-18, 60), (-30, 30)])
W_NOSE = prof([(140, 18), (120, 22), (100, 25), (80, 28), (50, 31.5), (30, 33)])
A_EC = prof([(12, 30), (-4, 62), (-16, 79), (-30, 86.6), (-42, 88.4), (-84, 88.4), (-94, 87.4), (-106, 84.6), (-117, 81.6),
             (-125, 78.4), (-130.5, 72.5), (-134.5, 58)])                               # engine cover
W_HALF = prof([(140, 78.5), (38, 78.5), (28, 76.6), (23, 75.1), (-23, 75.1), (-28, 76.6), (-38, 78.5), (-140, 78.5)])
X_FRONT, X_REAR = P['body_x_front'], P['body_x_rear']
TUMBLE, Z_TUMBLE = 0.30, 60.0
SILL_Z, SILL_IN = 47.0, 1.6      # lower-body sill (black) inset below this height, 45deg transition

# canopy (separate black part)
CAN_X0, CAN_AF, CAN_AR, CAN_B, CAN_BASE, CAN_H = 2.0, 44.0, 41.0, 17.5, 80.5, 14.0


def canopy_c(x, y):
    """>0 inside canopy footprint (normalised teardrop coordinate)"""
    a = np.where(x > CAN_X0, CAN_AF, CAN_AR)
    u = (x - CAN_X0) / a
    b = CAN_B * (1 - 0.32 * np.clip(u, 0, 1) ** 1.6)
    return 1 - u ** 2 - (y / b) ** 2


def canopy_d2(x, y):
    """approx 2D signed distance to canopy outline (negative inside), accurate near the outline"""
    a = np.where(x > CAN_X0, CAN_AF, CAN_AR)
    u = (x - CAN_X0) / a
    b = CAN_B * (1 - 0.32 * np.clip(u, 0, 1) ** 1.6)
    r = np.sqrt(u ** 2 + (y / b) ** 2)
    # gradient magnitude of r in mm^-1 (approx)
    g = np.sqrt((u / np.maximum(r, 1e-6) / a) ** 2 + ((y / b) / np.maximum(r, 1e-6) / b) ** 2)
    return (r - 1) / np.maximum(g, 1e-6)


def H(x, y):
    ay = np.abs(y)
    shape = np.broadcast(x, y).shape
    out = np.full(shape, 40.0)
    # front fender pods (crown at |y|=62)
    out = smax(out, A_FF(x) - 8.0 * ((ay - 60) / 22) ** 2, 6.0)
    # wheel-coverage bulge: guarantees roof radius >= tyre r + clearance + wall + margin
    rc = P['tyre_d'] / 2 + P['tyre_clear'] + P['wall'] + 1.9
    for xw in (XW, -XW):
        dx = np.minimum(np.abs(x - xw), rc - 1e-3)
        bul = AX + np.sqrt(rc ** 2 - dx ** 2) - 0.35 * np.clip(52 - ay, 0, None) ** 2
        bul = np.where(np.abs(x - xw) < rc, bul, 0.0)
        out = smax(out, bul, 6.0)
    # rear shoulders (crown at |y|=58)
    out = smax(out, A_RS(x) - 7.5 * ((ay - 58) / 22) ** 2, 6.0)
    # mid side pods (crown |y|=44, rounded both sides)
    out = smax(out, A_MID(x) - 2.0 * ((ay - 44) / 18) ** 2, 5.0)
    # nose ridge
    wn = W_NOSE(x)
    crest = np.sqrt(y * y + 16.0) - 4.0                       # soft V crest along centreline
    out = smax(out, A_NOSE(x) - 0.16 * crest - 0.30 * np.clip(ay - 0.84 * wn, 0, None) ** 2, 7.0)
    # engine cover
    out = smax(out, A_EC(x) - 2.0 * (y / 30) ** 2 - 0.30 * np.clip(ay - 23, 0, None) ** 2, 7.0)
    # canopy dome
    c = canopy_c(x, y)
    cc = np.clip(c, -1.0, 1.0)
    dome = CAN_BASE + CAN_H * (2 * cc - cc * cc)          # finite flank slope (no vertical cliff)
    out = smax(out, dome, 2.0)
    return out


def dside(x, y, z):
    w = W_HALF(x) - TUMBLE * np.clip(z - Z_TUMBLE, 0, None)
    w = w - SILL_IN * np.clip((SILL_Z - z) / SILL_IN, 0, 1)
    return (np.abs(y) - w) / np.sqrt(1 + TUMBLE ** 2 * (z > Z_TUMBLE))


def dplan(x, y, z):
    d = smax(dside(x, y, z), x - X_FRONT, 34.0)
    return smax(d, X_REAR - x, 34.0)


def body_raw(x, y, z):
    h = H(x, y)
    return smax(z - h, dplan(x, y, z), 13.0)


def body_d_points(p, eps=0.05):
    """normalised body distance at scattered points (N,3): two re-normalisation passes (matches grid)"""
    d1 = _d1_points(p, eps)
    g = []
    for i in range(3):
        dd = np.zeros(3); dd[i] = eps * 4
        g.append((_d1_points(p + dd, eps) - _d1_points(p - dd, eps)) / (8 * eps))
    gn = np.sqrt(sum(gi ** 2 for gi in g))
    return d1 / norm_gain(gn, d1)


def _d1_points(p, eps=0.05):
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    f = body_raw(x, y, z)
    g = []
    for i in range(3):
        d = np.zeros(3); d[i] = eps
        q = p + d; r = p - d
        g.append((body_raw(q[:, 0], q[:, 1], q[:, 2]) - body_raw(r[:, 0], r[:, 1], r[:, 2])) / (2 * eps))
    gn = np.sqrt(sum(gi ** 2 for gi in g))
    return f / norm_gain(gn, f)


def norm_gain(gn, f):
    """gradient normalisation near the surface, fading to raw implicit far away (|f|>~8 mm)"""
    w = np.exp(-(f / 8.0) ** 2)
    return np.maximum(1.0 + (gn - 1.0) * w, 0.2)
