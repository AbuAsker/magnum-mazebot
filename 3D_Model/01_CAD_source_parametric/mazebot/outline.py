"""2D signed distance (mm) to the acrylic deck outline (EXTRACTED from the chassis STEP top face).
Negative inside the plate. Holes are ignored (outer contour only)."""
import os, sys, numpy as np, cv2
from scipy import ndimage
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
RES = 0.2; X0, Y0, NX, NY = -140.0, -90.0, 1400, 900
_cache = os.path.join(HERE, '..', 'cache', 'deck_sdf.npy')


def build():
    from hardware import build_hardware
    deck = [i for i in build_hardware() if i.name.startswith('Deck_Lower')][0]
    V, F = deck.V, deck.F
    top = np.abs(V[F][:, :, 2] - 22.33).max(1) < 0.02
    mask = np.zeros((NY, NX), np.uint8)
    for t in F[top]:
        q = V[t][:, :2]
        pts = np.round(np.c_[(q[:, 0] - X0) / RES, (q[:, 1] - Y0) / RES] * 8).astype(np.int32)
        cv2.fillConvexPoly(mask, pts, 1, shift=3)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    full = np.zeros_like(mask); cv2.drawContours(full, cnts, -1, 1, -1)
    inside = full > 0
    d = ndimage.distance_transform_edt(~inside) * RES - ndimage.distance_transform_edt(inside) * RES
    np.save(_cache, d.astype(np.float32))
    return d


_D = None


def deck_sdf(x, y):
    global _D
    if _D is None:
        _D = np.load(_cache) if os.path.exists(_cache) else build()
    gx = (np.asarray(x) - X0) / RES; gy = (np.asarray(y) - Y0) / RES
    return ndimage.map_coordinates(_D, [gy.ravel(), gx.ravel()], order=1, mode='nearest').reshape(np.shape(x))


if __name__ == '__main__':
    d = build()
    for x, y in [(0, 0), (0, 75), (0, 76), (128.5, 0), (60, 50), (60, 52), (100, 73), (-128.5, 0)]:
        print(x, y, round(float(deck_sdf(np.array([x]), np.array([y]))[0]), 2))
