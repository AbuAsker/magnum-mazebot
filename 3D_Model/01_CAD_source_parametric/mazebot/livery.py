"""Intended paint/decal scheme (render + GLB colours only; printable geometry is plain)."""
import numpy as np
import body as B
import cv2

BLUE = np.array([0.08, 0.36, 0.86]); WHITE = np.array([0.95, 0.95, 0.97]); RED = np.array([0.86, 0.10, 0.10])
YELLOW = np.array([1.0, 0.82, 0.05]); BLACK = np.array([0.08, 0.08, 0.09]); ORANGE = np.array([1.0, 0.5, 0.05])
GREY = np.array([0.55, 0.57, 0.6]); SILVER = np.array([0.75, 0.76, 0.8])


def zig(t, period, amp):
    f = (t / period) % 1.0
    return amp * (2 * np.abs(2 * f - 1) - 1)


def _text_mask(text, w=1400, h=260, font_scale=7.0, thick=26):
    img = np.zeros((h, w), np.uint8)
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, font_scale, thick)
    cv2.putText(img, text, ((w - tw) // 2, (h + th) // 2), cv2.FONT_HERSHEY_DUPLEX, font_scale, 255, thick, cv2.LINE_AA)
    return img


_MASK = None


def shell_colours(name, C, N):
    """C: face centroids (N,3), N: face normals -> (F,3) rgb"""
    x, y, z = C[:, 0], C[:, 1], C[:, 2]; ay = np.abs(y)
    out = np.tile(WHITE, (len(C), 1))
    if name in ('Canopy',):
        return np.tile(BLACK, (len(C), 1))
    if name in ('Rear_Hatch', 'Wing_Strut_L', 'Wing_Strut_R'):
        return np.tile(BLACK, (len(C), 1))
    if name == 'Rear_Wing':
        out = np.tile(BLUE, (len(C), 1))
        global _MASK
        if _MASK is None:
            _MASK = _text_mask('MAGNUM')
        top = (N[:, 2] > 0.6) & (ay < 66)
        u = ((62 - y) / 124 * _MASK.shape[1]).astype(int).clip(0, _MASK.shape[1] - 1)
        v = ((-x - 103) / 28 * _MASK.shape[0]).astype(int).clip(0, _MASK.shape[0] - 1)
        txt = top & (_MASK[v, u] > 128) & (x < -103) & (x > -131)
        out[txt] = YELLOW
        border = top & ((np.abs(ay - 66) < 1.2) | (np.abs(x + 103) < 0.8) | (np.abs(x + 131.5) < 0.8))
        out[border & (ay <= 67)] = YELLOW
        return out
    inner = None
    # --- front fenders blue with red zig-zag border toward the white nose
    wn = B.W_NOSE(x)
    yb = 0.95 * wn + 4.0 + zig(x, 13.0, 4.0)
    front = x > 12
    blue = front & (ay > yb)
    red = front & (ay > yb - 2.6) & (ay <= yb)
    out[blue] = BLUE; out[red] = RED
    # nose emblem (yellow kanji placeholder diamond)
    em = (np.abs(x - 96) / 7 + ay / 5 < 1) & (N[:, 2] > 0.3)
    out[em] = YELLOW
    # headlights: angular yellow facets on fender fronts
    hl = (x > 113) & (ay > 38) & (ay < 66) & (z > 40 + 0.22 * (ay - 38)) & (z < 52 + 0.10 * (ay - 38)) & (N[:, 0] > 0.25)
    out[hl] = YELLOW
    hl_o = (x > 112) & (ay > 36.5) & (ay < 67.5) & (z > 38.6 + 0.22 * (ay - 38)) & (z < 53.4 + 0.10 * (ay - 38)) & (N[:, 0] > 0.25) & ~hl
    out[hl_o] = ORANGE
    # rear shoulders: red lightning bolt on outer flanks + blue lower band
    rs = (x < -20) & (ay > 50)
    zc = 70 + zig(x, 16.0, 5.0)
    bolt = rs & (np.abs(z - zc) < 2.4) & (x > -124)
    lowblue = rs & (z < zc - 2.4) & (z > 47)
    out[lowblue] = BLUE; out[bolt] = RED
    # side intakes black, lower sills black
    si = (x > -22) & (x < 25 - 0.6 * (z - 52)) & (z < 72.5) & (ay > 66)
    out[si] = BLACK
    out[(z < 47.2) & (x < 112)] = BLACK
    # nose underside / beam opening edge black
    out[(x > 104) & (ay < 29) & (z < 56)] = BLACK
    # engine-cover vent panel black, tail lights red, rear diffuser black
    out[(x < -48) & (x > -84) & (ay < 19.5) & (N[:, 2] > 0.4)] = BLACK
    out[(x < -129) & (ay > 46) & (ay < 68) & (z > 52) & (z < 63)] = RED
    # canopy frame white rim stays white; interior faces (normals pointing inward) light grey
    return out
