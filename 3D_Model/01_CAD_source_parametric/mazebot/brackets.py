"""Printed chassis-side parts (robot frame, mm) + wing/struts, as SDF fields.
All fasten to EXISTING deck holes (extracted): see hole list in README."""
import numpy as np
from params import P
import body as B
import shell as S
from sdf import box, cyl, cone_z, hex_z, union, inter, sub, smax, smin

UT, UB = P['upper_deck_top'], P['upper_deck_bot']
LT, LB = P['lower_deck_top'], P['lower_deck_bot']
INS_D, INS_L = 4.0, 6.0
CLR = 3.4


def mx(*a):
    o = a[0]
    for b in a[1:]:
        o = np.maximum(o, b)
    return o


def csk_down(x, y, z, c, ztop):
    """M3 countersink (90deg, head D 6.0) opening upward at ztop, plus clearance hole"""
    return union(cone_z(x, y, z, c, 1.7, 3.2, ztop - 1.75, ztop + 0.05), cyl(x, y, z, 2, c, CLR / 2, ztop - 30, ztop + 1))


def csk_up(x, y, z, c, zbot):
    """countersink opening downward at zbot (screw from below)"""
    return union(cone_z(x, y, z, c, 3.2, 1.7, zbot - 0.05, zbot + 1.75), cyl(x, y, z, 2, c, CLR / 2, zbot - 1, zbot + 30))


# ------------------------------------------------------------------ front HC-SR04 bracket (between decks)
def front_us(x, y, z):
    zc = P['front_us_center_z']; xb = P['front_us_back_x']
    plate = box(x, y, z, (xb + 1.6, -25.5, LT + 2.4), (xb + 4.6, 25.5, UB - 0.3), 0.6)
    cheeks = union(box(x, y, z, (xb - 3.0, 22.7, LT + 2.4), (xb + 4.6, 26.5, UB - 0.3), 0.5),
                   box(x, y, z, (xb - 3.0, -26.5, LT + 2.4), (xb + 4.6, -22.7, UB - 0.3), 0.5))
    arms = union(box(x, y, z, (xb + 3.0, 22.7, UB - 4.0), (120.8, 35.2, UB - 0.3), 0.6),
                 box(x, y, z, (xb + 3.0, -35.2, UB - 4.0), (120.8, -22.7, UB - 0.3), 0.6))
    pads = union(cyl(x, y, z, 2, (116.6, 30.7, 0), 5.0, UB - 9.0, UB - 0.3), cyl(x, y, z, 2, (116.6, -30.7, 0), 5.0, UB - 9.0, UB - 0.3))
    body = union(plate, cheeks, arms, pads)
    cuts = [cyl(x, y, z, 0, (0, 12.5, zc), 8.2, xb, xb + 10), cyl(x, y, z, 0, (0, -12.5, zc), 8.2, xb, xb + 10),
            # board edge grooves (board x 100..101.5, |y|<=22.5, z 25.33..45.33)
            box(x, y, z, (xb - 0.15, -22.85, zc - 10.3), (xb + 1.75, 22.85, zc + 10.3)),
            box(x, y, z, (xb + 1.0, -7.4, zc - 10.4), (xb + 5.2, 7.0, zc - 4.9)),           # crystal pocket
            box(x, y, z, (xb + 1.0, -6.0, zc + 6.8), (xb + 3.6, 6.0, zc + 11.0)),            # header solder-side pocket
            # header + plug clearance behind board (pins up)
            box(x, y, z, (xb - 6.0, -7.0, zc + 7.0), (xb + 0.2, 7.0, 60)),
            cyl(x, y, z, 2, (116.6, 30.7, 0), INS_D / 2, UB - INS_L - 0.3, 60), cyl(x, y, z, 2, (116.6, -30.7, 0), INS_D / 2, UB - INS_L - 0.3, 60)]
    return sub(body, *cuts)


# ------------------------------------------------------------------ left HC-SR04 bracket (top deck)
def left_us(x, y, z):
    zc = P['left_us_board_bottom_z'] + 10.0
    yb = P['left_us_face_y'] - 13.4          # board back face 62.2, front face 63.7
    plate = box(x, y, z, (-25.0, yb + 1.65, UT), (25.0, yb + 4.65, zc + 9.2), 0.6)
    cheeks = union(box(x, y, z, (22.7, yb - 3.0, UT), (25.0, yb + 4.65, zc + 9.2), 0.5),
                   box(x, y, z, (-25.0, yb - 3.0, UT), (-22.7, yb + 4.65, zc + 9.2), 0.5))
    base_in = box(x, y, z, (-25.0, 51.5, UT), (25.0, yb - 0.3, UT + 2.5), 0.6)
    base_out = box(x, y, z, (-25.0, yb + 1.65, UT), (25.0, 73.0, UT + 2.0), 0.6)
    body = union(plate, cheeks, base_in, base_out)
    cuts = [cyl(x, y, z, 1, (12.5, 0, zc), 8.2, yb, yb + 10), cyl(x, y, z, 1, (-12.5, 0, zc), 8.2, yb, yb + 10),
            box(x, y, z, (-22.85, yb - 0.15, zc - 10.3), (22.85, yb + 1.75, zc + 10.3)),
            box(x, y, z, (-7.0, yb + 1.0, zc - 10.4), (7.4, yb + 5.2, zc - 4.9)),          # crystal pocket
            box(x, y, z, (-6.0, yb + 1.0, zc + 6.8), (6.0, yb + 3.6, zc + 11.0)),           # header solder-side pocket
            # standoff screw (0, 56.55): M3x10 replaces M3x6 through base
            cyl(x, y, z, 2, (0, 56.55, 0), CLR / 2, UT - 1, UT + 5), cyl(x, y, z, 2, (0, 56.55, 0), 3.1, UT + 2.5 - 0.0, UT + 8),
            csk_down(x, y, z, (7.3, 70.15), UT + 2.0), csk_down(x, y, z, (-7.3, 70.15), UT + 2.0)]
    return sub(body, *cuts)


# ------------------------------------------------------------------ ESP32 cradle
ESP_HOLES = [(-9.55, -59.25), (14.45, -59.25)]


def esp32(x, y, z):
    zp = P['esp32_pcb_bottom_z']
    posts = union(*[cyl(x, y, z, 2, (hx, hy, 0), 3.6, UT + 2.5, zp) for hx, hy in ESP_HOLES])
    bar = box(x, y, z, (-18.6, -63.5, UT), (19.0, -55.0, UT + 3.0), 0.8)
    gus = union(*[box(x, y, z, (hx - 1.2, -63.5, UT), (hx + 1.2, -55.0, zp - 6), 0.4) for hx, hy in ESP_HOLES])
    # far-end ledge (under PCB, between pin rows) + tower to deck hole (-3.9, 0)
    ledge = box(x, y, z, (-6.5, -13.75, zp - 5.0), (11.5, -9.4, zp), 0.5)
    tower = box(x, y, z, (-6.5, -13.75, UT), (0.5, -9.4, zp), 0.6)
    foot = box(x, y, z, (-9.0, -13.75, UT), (1.2, 4.0, UT + 3.0), 0.8)
    hook = mx(box(x, y, z, (0.5, -9.4, zp - 0.5), (4.5, -7.6, zp + 3.4), 0.3), -box(x, y, z, (0, -9.85, zp), (5, -8.9, zp + 1.7)))
    web = union(box(x, y, z, (-18.6, -63.5, UT), (-14.8, -9.4, UT + 3.0), 0.8), box(x, y, z, (-18.6, -13.75, UT), (-6.0, -9.4, UT + 3.0), 0.8))
    body = union(posts, bar, gus, ledge, tower, foot, web)
    cuts = [cyl(x, y, z, 2, (hx, hy, 0), INS_D / 2, zp - INS_L - 0.3, zp + 1) for hx, hy in ESP_HOLES]
    cuts += [cyl(x, y, z, 2, (0, -56.55, 0), CLR / 2, UT - 1, UT + 3.5), cyl(x, y, z, 2, (0, -56.55, 0), 3.1, UT + 3.0, UT + 10),
             csk_down(x, y, z, (-3.9, 0.0), UT + 3.0)]
    return sub(body, *cuts)


# ------------------------------------------------------------------ L298N + switch carrier (one part)
L_HOLES = [(-40.1, 18.65), (-40.1, -18.65), (-76.9, 18.65), (-76.9, -18.65)]


def switch_z():
    sx, sy = P['switch_xy']
    return float(B.H(np.array(sx), np.array(sy))) + 0.5    # rocker top 0.5 proud; bezel 1.3 below shell surface


def l298n(x, y, z):
    zp = P['l298n_pcb_bottom_z']
    sx, sy = P['switch_xy']
    top = switch_z(); zpanel = top - 2.42 - 2.57             # bezel underside (KCD11 STEP)
    posts = union(*[cyl(x, y, z, 2, (hx, hy, 0), 3.6, UT, zp) for hx, hy in L_HOLES])
    frame = union(box(x, y, z, (-79.5, 15.5, UT), (-37.5, 21.8, UT + 2.5), 0.8), box(x, y, z, (-79.5, -21.8, UT), (-37.5, -15.5, UT + 2.5), 0.8),
                  box(x, y, z, (-62.0, -21.8, UT), (-54.4, 21.8, UT + 2.5), 0.8))
    arms = union(box(x, y, z, (-89.6, 17.0, UT), (-80.6, 49.6, UT + 2.5), 1.0), box(x, y, z, (-89.6, -49.6, UT), (-80.6, -17.0, UT + 2.5), 1.0),
                 box(x, y, z, (-89.6, 15.5, UT), (-74.0, 21.8, UT + 2.5), 0.8), box(x, y, z, (-89.6, -21.8, UT), (-74.0, -15.5, UT + 2.5), 0.8))
    # switch panel on four legs standing on bars (bars clear of the Ø19 wire hole |y|<9.5)
    panel = box(x, y, z, (sx - 9.5, sy - 12.0, zpanel - 1.6), (sx + 9.5, sy + 12.0, zpanel), 0.6)
    legs = union(*[box(x, y, z, (lx - 1.6, ly - 1.6, UT), (lx + 1.6, ly + 1.6, zpanel), 0.5) for lx in (sx - 7.8, sx + 7.8) for ly in (11.6, -11.6)])
    legbar = union(box(x, y, z, (sx - 9.5, 9.8, UT), (-74.0, 15.6, UT + 2.5), 0.6), box(x, y, z, (sx - 9.5, -15.6, UT), (-74.0, -9.8, UT + 2.5), 0.6))
    body = union(posts, frame, arms, panel, legs, legbar)
    cuts = [cyl(x, y, z, 2, (hx, hy, 0), INS_D / 2, zp - INS_L - 0.3, zp + 1) for hx, hy in L_HOLES]
    cuts += [csk_down(x, y, z, (-58.2, 0.0), UT + 2.5)]
    for s_ in (1, -1):   # rear standoff top screws (M3x6 -> M3x10 through carrier)
        cuts += [cyl(x, y, z, 2, (-85.1, s_ * 45.05, 0), CLR / 2, UT - 1, UT + 4), cyl(x, y, z, 2, (-85.1, s_ * 45.05, 0), 3.1, UT + 2.5, UT + 10)]
    cuts += [box(x, y, z, (sx - 6.6, sy - 4.45, zpanel - 3), (sx + 6.6, sy + 4.45, zpanel + 1))]   # KCD11 cutout 13.2 x 8.9
    return sub(body, *cuts)


# ------------------------------------------------------------------ battery tray + rails
BX = P['battery_center_x']


def tray(x, y, z):
    base = box(x, y, z, (-128.4, -40.4, LT), (-82.2, 40.4, LT + 2.0), 1.0)
    hook = box(x, y, z, (-130.0, -20.0, LT - 2.5), (-128.7, 20.0, LT + 11.0), 0.5)     # hooks behind deck rear edge
    handle = box(x, y, z, (-130.0, -20.0, LT), (-125.6, 20.0, LT + 11.0), 1.0)
    body = union(base, hook, handle)
    cuts = [csk_up(x, y, z, (BX, 20.0), LT), csk_up(x, y, z, (BX, -20.0), LT),
            box(x, y, z, (-131.0, -12, LT + 4.5), (-126.8, 12, LT + 9.0), 1.5)]         # finger pull
    return sub(body, *cuts)


def rail(x, y, z, s):
    y = y * s     # left rail geometry, mirrored for right
    strip = box(x, y, z, (-120.5, 40.7, LT), (-90.0, 50.6, LT + 2.6), 0.6)
    tab = cyl(x, y, z, 2, (-99.7, 49.95, 0), 4.6, LT, LT + 2.6)
    lip = box(x, y, z, (-120.5, 38.6, LT + 2.2), (-90.0, 44.0, LT + 3.8), 0.4)
    web = box(x, y, z, (-120.5, 40.7, LT), (-90.0, 44.0, LT + 3.8), 0.4)
    body = union(strip, tab, lip, web)
    cuts = [csk_down(x, y, z, (-116.7, 46.75), LT + 2.6), csk_down(x, y, z, (-99.7, 49.95), LT + 2.6)]
    return sub(body, *cuts)


# ------------------------------------------------------------------ shell mount pillars
def pillar(x, y, z, c, seat, holes, base_r=0.8):
    col = cyl(x, y, z, 2, (c[0], c[1], 0), 5.5, UT, seat)
    spig = cyl(x, y, z, 2, (c[0], c[1], 0), 3.0, seat, seat + 1.5)
    base_parts = []
    for h in holes:
        lo = (min(c[0], h[0]) - 5.0, min(c[1], h[1]) - 5.0, UT); hi = (max(c[0], h[0]) + 5.0, max(c[1], h[1]) + 5.0, UT + 3.0)
        base_parts.append(box(x, y, z, lo, hi, 1.5))
    rib = []
    body = union(col, spig, *base_parts)
    cuts = [cyl(x, y, z, 2, (c[0], c[1], 0), INS_D / 2, seat + 1.5 - INS_L - 0.5, seat + 3)]
    cuts += [csk_down(x, y, z, h, UT + 3.0) for h in holes]
    return sub(body, *cuts)


def nose_pillar(x, y, z):
    mx_, my_, ms = S.MOUNT_FRONT
    return pillar(x, y, z, (mx_, my_), ms, [(85.6, 4.65), (85.6, -4.65)])


def rear_pillar(x, y, z, s):
    mx_, my_, ms = S.MOUNT_REAR[0 if s > 0 else 1]
    return pillar(x, y, z, (mx_, my_), ms, [(-99.7, s * 49.95), (-115.0, s * 37.35)])


# ------------------------------------------------------------------ TCRT spacer (height-adjust kit)
def tcrt_spacer(x, y, z, L, cx=0.0, cy=0.0):
    return sub(cyl(x, y, z, 2, (cx, cy, 0), 3.4, 0.0, L), cyl(x, y, z, 2, (cx, cy, 0), 1.75, -1, L + 1))


# ------------------------------------------------------------------ wing + struts
WING_XC, WING_ZC, WING_TH, WING_ANG = -116.5, 103.0, 2.6, np.radians(4.0)


def _wing_local(x, z):
    c, s = np.cos(WING_ANG), np.sin(WING_ANG)
    xl = (x - WING_XC) * c - (z - WING_ZC) * s
    zl = (x - WING_XC) * s + (z - WING_ZC) * c
    return xl, zl


def wing_lower_z(x):
    # z of wing lower surface at given x (centre region), solved from local frame
    c, s = np.cos(WING_ANG), np.sin(WING_ANG)
    return WING_ZC + (-WING_TH - (x - WING_XC) * s) / c


def wing(x, y, z):
    xl, zl = _wing_local(x, z)
    plane = box(xl, y, zl, (-16.5, -71.0, -WING_TH), (16.5, 71.0, WING_TH), 2.4)
    ends = []
    for s in (1, -1):
        ep = box(x, y, z, (-133.0, 70.0 if s > 0 else -74.0, 91.0), (-98.0, 74.0 if s > 0 else -70.0, 116.0), 1.6)
        ep = mx(ep, (z - (104.0 + 0.30 * (-98.0 - x))), ((93.0 + 0.05 * (x + 133.0)) - z))
        ends.append(ep)
    body = union(plane, *ends)
    cuts = []
    for (sx_, sy_) in STRUT_TOP:
        zt = float(wing_lower_z(sx_)) + 2 * WING_TH / np.cos(WING_ANG)
        cuts.append(cyl(x, y, z, 2, (sx_, sy_, 0), CLR / 2, zt - 12, zt + 2))
        cuts.append(cone_z(x, y, z, (sx_, sy_), 1.7, 3.2, zt - 1.6, zt + 0.1))
    return sub(body, *cuts)


STRUT_TOP = [(-113.0, 32.0), (-123.0, 32.0), (-113.0, -32.0), (-123.0, -32.0)]
STRUT_FOOT = [(-110.0, 26.5), (-126.0, 37.5), (-110.0, -26.5), (-126.0, -37.5)]


def strut(x, y, z, s, dout):
    yc = 32.0 * s
    zw = wing_lower_z(x)
    xf = -107.5 - 0.10 * (z - 80); xr = -128.5 + 0.10 * (z - 80)
    blade = mx(np.abs(y - yc) - 2.0, x - xf, xr - x, z - zw, -dout - 0.0)
    blade = smin(blade, union(*[cyl(x, y, z, 2, (sx_, sy_, 0), 4.2, 0, 200) for (sx_, sy_) in STRUT_TOP if np.sign(sy_) == s]), 1.0)
    blade = mx(blade, z - zw, -dout)
    foot = mx(dout - 3.0, -dout + 0.08, box(x, y, z, (-129.0, yc - 9.5, 0), (-105.0, yc + 9.5, 200), 3.0), 75.0 - z)
    body = mx(smin(blade, foot, 1.5), -dout)            # filleted blade-foot junction (no coincident edges)
    cuts = []
    for (sx_, sy_) in STRUT_TOP:
        if np.sign(sy_) == s:
            cuts.append(cyl(x, y, z, 2, (sx_, sy_, 0), INS_D / 2, float(wing_lower_z(sx_)) - INS_L - 0.3, 200))
    for (fx, fy) in STRUT_FOOT:
        if np.sign(fy) == s:
            cuts.append(cyl(x, y, z, 2, (fx, fy, 0), CLR / 2, 0, 200))
            zt = float(B.H(np.array(fx), np.array(fy)))
            cuts.append(cyl(x, y, z, 2, (fx, fy, 0), 3.2, zt + 3.0 - 1.8, 200))
    return sub(body, *cuts)


# ------------------------------------------------------------------ fit-test coupon (2 pieces)
def coupon_a(x, y, z):
    base = box(x, y, z, (0, 0, 0), (70, 40, 8), 1.0)
    cuts = []
    for i, d in enumerate((3.9, 4.0, 4.1)):           # heat-set insert holes
        cuts.append(cyl(x, y, z, 2, (8 + 9 * i, 8, 0), d / 2, 1.0, 9))
    for i, d in enumerate((3.2, 3.4, 3.6)):           # clearance holes
        cuts.append(cyl(x, y, z, 2, (8 + 9 * i, 20, 0), d / 2, -1, 9))
    cuts.append(hex_z(x, y, z, (8, 32), 5.8, 5.4, 9))  # M3 nut trap 5.8 AF
    cuts.append(cyl(x, y, z, 2, (8, 32, 0), CLR / 2, -1, 9))
    for i, d in enumerate((16.4, 16.6, 16.8)):        # transducer bores (through) in a thin wall strip
        pass
    cuts.append(box(x, y, z, (41.4, 13.55, 3), (54.6, 22.45, 9)))   # KCD11 cutout 13.2 x 8.9 (panel 3 -> thin below)
    cuts.append(box(x, y, z, (41.4, 13.55, -1), (54.6, 22.45, 1.5)))
    # female grooves for tongue samples: widths 1.6 + 2*clear
    for i, c in enumerate((0.25, 0.30, 0.35)):
        w = 1.6 + 2 * c
        cuts.append(box(x, y, z, (34 + 11 * i - w / 2, 28, 3), (34 + 11 * i + w / 2, 38, 9)))
    return sub(base, *cuts)


def coupon_b(x, y, z):
    plate = box(x, y, z, (0, 0, 0), (70, 40, 2.0), 0.8)
    bores = [cyl(x, y, z, 2, (12 + 23 * i, 12, 0), d / 2, -1, 3) for i, d in enumerate((16.4, 16.6, 16.8))]
    fins = [box(x, y, z, (34 + 11 * i - 0.8, 29, 0), (34 + 11 * i + 0.8, 37, 8.0)) for i in range(3)]
    return union(sub(plate, *bores), *fins)
