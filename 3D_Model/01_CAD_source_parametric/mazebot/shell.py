"""Shell parts as signed-distance fields: Shell_Front, Shell_Rear, Canopy, Rear_Hatch, Wing, Wing_Strut_L/R.
Every feature here is driven by params.P / body.py profiles."""
import numpy as np
from params import P
import body as B
from sdf import box, cyl, smax, smin, union, inter, sub
from outline import deck_sdf


def mx(*a):
    o = a[0]
    for b in a[1:]:
        o = np.maximum(o, b)
    return o

W = P['wall']; CL = P['joint_clear']; XW = P['wheelbase'] / 2; AX = P['axle_z']
SEAM = P['seam_x']
R_ARCH = P['tyre_d'] / 2 + P['tyre_clear'] + 0.4      # 38.03
US_R = P['us_hole_d'] / 2

# --- sensor geometry (from hardware placement) ---
FUS_Z = P['front_us_center_z']
FUS_FACE = P['front_us_back_x'] + 13.4
LUS_Z = P['left_us_board_bottom_z'] + 10.0
FASCIA_X = 113.0
INSERT_D, INSERT_L = 4.0, 6.0                           # M3 heat-set insert hole (for M3 x 5.7 x 4.6 inserts)
CLR_D, CBORE_D = 3.4, 6.4

# mount points: (x, y) and seat height (top of chassis pillar)
BOSS_H = 8.5
MOUNT_FRONT = (78.0, 0.0, float(B.H(np.array(78.0), np.array(0.0))) - BOSS_H)
MOUNT_REAR = [(-96.0, s_ * 40.0, float(B.H(np.array(-96.0), np.array(40.0))) - BOSS_H) for s_ in (1, -1)]
STRUT_SCREWS = [(-110.0, 26.5), (-126.0, 37.5), (-110.0, -26.5), (-126.0, -37.5)]
LUGS = [(50.0, 'roof'), (-50.0, 'roof'), (70.5, 'side'), (-70.5, 'side')]
HATCH_Y, HATCH_Z0, HATCH_Z1, HATCH_R = 42.0, 30.0, 58.0, 6.0
HATCH_SCREWS = [(34.0, 54.5), (-34.0, 54.5)]
CAN_SCREWS = [(40.5, 0.0), (-34.0, 0.0)]
VENT_X = [-80.0 + 5.6 * k for k in range(6)]


def z_top(x, y):
    return B.H(np.asarray(x, float), np.asarray(y, float))


def zcut(x, y):
    xx = x + 0 * y; yy = y + 0 * x
    inside = (deck_sdf(xx, yy) < 1.5) | (np.abs(xx) < 26)
    waist = np.abs(xx) < 26
    beam = (xx > 104) & (np.abs(yy) < 29.0)          # front HC-SR04 beam zone (eyes between decks)
    return np.where(waist, 53.0, np.where(inside, 52.0, np.where(beam, P['skirt_z_beam'], P['skirt_z_ends'])))


# ---------------------------------------------------------------- body distance on grids / points
def body_grid(X, Y, Z, h):
    f = B.body_raw(X, Y, Z)
    gx, gy, gz = np.gradient(f, h)
    d1 = f / B.norm_gain(np.sqrt(gx * gx + gy * gy + gz * gz), f)
    gx, gy, gz = np.gradient(d1, h)                     # second re-normalisation pass
    return d1 / B.norm_gain(np.sqrt(gx * gx + gy * gy + gz * gz), d1)


# ---------------------------------------------------------------- pre-hollow cuts (lined)
def pocket(x, y, z):
    dx = x - FASCIA_X
    hw = 25.0 + 0.30 * dx - 0.18 * np.clip(z - 52.0, 0, None)
    zt = 75.5 + 0.30 * dx - 0.08 * np.abs(y)
    xl = P['body_x_front'] - W
    dA = mx(FASCIA_X - x, x - xl, np.abs(y) - hw, z - zt)
    dB_ = mx(xl - x, np.abs(y) - hw, z - zt, 49.5 - z)
    return np.minimum(dA, dB_)


def side_intake(x, y, z):
    ds = B.dside(x, y, z)
    depth = np.clip(72.5 - z, 0, 2.5)
    xf = 25.0 - 0.60 * (z - 52)
    win = mx(-22.0 - x, x - xf, 50.0 - z, z - 72.5, 50 - np.abs(y))
    return np.maximum(-ds - depth, win)


def outer_d(dbody, x, y, z):
    d = np.maximum(dbody, -side_intake(x, y, z))
    return d


# ---------------------------------------------------------------- shared shell band and cuts
def openings(x, y, z):
    """through-cuts applied to all shell parts (raw edges)"""
    cuts = []
    for xw in (XW, -XW):
        for s in (1, -1):
            cuts.append(cyl(x, y, z, 1, (xw, 0, AX), R_ARCH, 50 if s > 0 else -95, 95 if s > 0 else -50))
    for xc in (12.5, -12.5):  # left HC-SR04 eyes + U-slots
        cuts.append(cyl(x, y, z, 1, (xc, 0, LUS_Z), US_R, 62, 90))
        cuts.append(box(x, y, z, (xc - US_R, 62, 0), (xc + US_R, 90, LUS_Z)))
    cuts.append(box(x, y, z, (-5.0, -90, 68.4), (10.0, -62, 79.4), 2.0))             # USB port (right)
    sx, sy = P['switch_xy']
    cuts.append(box(x, y, z, (sx - 8.8, sy - 6.1, 60), (sx + 8.8, sy + 6.1, 110), 1.0))  # switch
    for vx in VENT_X:                                                                 # L298N vents
        cuts.append(box(x, y, z, (vx - 1.5, -17, 70), (vx + 1.5, 17, 110), 1.5))
    return union(*cuts)


def mount_boss_add(x, y, z, din):
    adds = []
    mx, my, ms = MOUNT_FRONT
    adds.append(cyl(x, y, z, 2, (mx, my, 0), 5.8, ms, 120))
    for (mx, my, ms) in MOUNT_REAR:
        adds.append(cyl(x, y, z, 2, (mx, my, 0), 5.8, ms, 120))
    for (sx, sy) in STRUT_SCREWS:
        zt = float(z_top(sx, sy))
        adds.append(cyl(x, y, z, 2, (sx, sy, 0), 4.8, zt - 8.0, 120))
    return np.maximum(union(*adds), din)  # clip to inside of outer body


def mount_boss_cut(x, y, z):
    cuts = []
    for (mx, my, ms) in [MOUNT_FRONT] + MOUNT_REAR:
        zt = float(z_top(mx, my))
        cuts.append(cyl(x, y, z, 2, (mx, my, 0), CLR_D / 2, ms - 1, 130))
        cuts.append(cyl(x, y, z, 2, (mx, my, 0), CBORE_D / 2, zt - 2.4, 130))      # head counterbore
        cuts.append(cyl(x, y, z, 2, (mx, my, 0), 3.2, ms - 1, ms + 1.8))          # spigot recess
    for (sx, sy) in STRUT_SCREWS:
        zt = float(z_top(sx, sy))
        cuts.append(cyl(x, y, z, 2, (sx, sy, 0), INSERT_D / 2, zt - INSERT_L - 0.5, 130))
    return union(*cuts)


# ---------------------------------------------------------------- seam (front/rear)
def lug_geom(which):
    """returns list of (yc, zc, attach) for lugs, using roof/side heights at the seam"""
    out = []
    for (yc, kind) in LUGS:
        if kind == 'roof':
            zc = float(z_top(SEAM, yc)) - W - 6.0
        else:
            zc = 74.0
        out.append((yc, zc, kind))
    return out


LUG = None


def lugs(x, y, z, din, part):
    global LUG
    if LUG is None:
        LUG = lug_geom(None)
    add, cut = [], []
    for (yc, zc, kind) in LUG:
        if kind == 'roof':
            ylo, yhi, zlo, zhi = yc - 6.5, yc + 6.5, zc - 5.5, 140.0
        else:
            s_ = np.sign(yc)
            ylo, yhi = (yc - 5.5, 200.0) if s_ > 0 else (-200.0, yc + 5.5)
            zlo, zhi = zc - 6.0, zc + 6.0
        xr = (SEAM + CL / 2, SEAM + 3.5) if part == 'front' else (SEAM - 7.0, SEAM - CL / 2)
        add.append(box(x, y, z, (xr[0], ylo, zlo), (xr[1], yhi, zhi)))
        if part == 'front':
            cut.append(cyl(x, y, z, 0, (0, yc, zc), CLR_D / 2, SEAM - 1, SEAM + 10))
        else:
            cut.append(cyl(x, y, z, 0, (0, yc, zc), INSERT_D / 2, SEAM - INSERT_L - 0.2, SEAM + 1))
    return np.maximum(union(*add), din), union(*cut)


def tongue(x, y, z, dout):
    lip = P['lip_thk']
    band_in = np.maximum(-(dout + W + CL + lip), dout + W + CL)          # inset band (inside mating wall)
    band_root = np.maximum(-(dout + W + CL + lip), dout + W)             # root fused to own wall
    t = union(np.maximum(band_in, np.maximum(SEAM - P['lip_len'] - x, x - (SEAM + 0.8))),
              np.maximum(band_root, np.maximum(SEAM + CL / 2 - x, x - (SEAM + 2.5))))
    # notch the tongue at lug positions so rear-part lugs can attach to the wall
    global LUG
    if LUG is None:
        LUG = lug_geom(None)
    for (yc, zc, kind) in LUG:
        if kind == 'roof':
            notch = box(x, y, z, (SEAM - 20, yc - 8.5, zc - 8), (SEAM + 1, yc + 8.5, 140))
        else:
            lo_y, hi_y = (yc - 8.5, 200.0) if yc > 0 else (-200.0, yc + 8.5)
            notch = box(x, y, z, (SEAM - 20, lo_y, zc - 8.5), (SEAM + 1, hi_y, zc + 8.5))
        t = np.maximum(t, -notch)
    return t


# ---------------------------------------------------------------- canopy shelf / screws
def canopy_shelf(x, y, z, dout):
    c2 = B.canopy_d2(x + 0 * y, y + 0 * x)
    band = np.maximum(-(dout + W + 2.2), dout + W + 0.1)
    ring = np.maximum(-c2 - 6.0, c2 - 0.2)
    shelf = np.maximum(band, ring)
    bosses = []
    for (cx, cy) in CAN_SCREWS:
        zt = float(z_top(cx, cy))
        bosses.append(np.maximum(cyl(x, y, z, 2, (cx, cy, 0), 4.6, zt - W - 9.0, zt - W), dout + W))
    return union(shelf, *bosses)


def canopy_screw_cut(x, y, z, part):
    cuts = []
    for (cx, cy) in CAN_SCREWS:
        zt = float(z_top(cx, cy))
        if part == 'canopy':
            cuts.append(cyl(x, y, z, 2, (cx, cy, 0), CLR_D / 2, zt - 5, zt + 5))
            cuts.append(cyl(x, y, z, 2, (cx, cy, 0), 3.2, zt - 1.2, zt + 5))     # head recess (button head)
        else:
            cuts.append(cyl(x, y, z, 2, (cx, cy, 0), INSERT_D / 2, zt - W - INSERT_L - 0.5, zt + 5))
    return union(*cuts)


# ---------------------------------------------------------------- hatch
def hatch2d(y, z):
    """2D rounded-rect distance in (y,z) for the hatch outline (negative inside)"""
    cy, cz = 0.0, (HATCH_Z0 + HATCH_Z1) / 2
    hy, hz = HATCH_Y - HATCH_R, (HATCH_Z1 - HATCH_Z0) / 2 - HATCH_R
    qy = np.abs(y - cy) - hy; qz = np.abs(z - cz) - hz
    return np.sqrt(np.maximum(qy, 0) ** 2 + np.maximum(qz, 0) ** 2) + np.minimum(np.maximum(qy, qz), 0) - HATCH_R


def hatch_region(x, y, z, grow):
    return np.maximum(hatch2d(y, z) - grow, x - (-124.0))


def hatch_flange(x, y, z, dout):
    band = np.maximum(-(dout + W + 1.8), dout + W + 0.1)
    ring = mx(-hatch2d(y, z) - 4.5, hatch2d(y, z) - 0.1, 42.0 - z)
    fl = mx(band, ring, x + 124.0)
    blocks = []
    for (yc, zc) in HATCH_SCREWS:
        blocks.append(np.maximum(box(x, y, z, (-131.0, yc - 5.5, 51.2), (-122.5, yc + 5.5, 62.0)), dout + W))
    return union(fl, *blocks)


def hatch_screw_cut(x, y, z, part):
    cuts = []
    for (yc, zc) in HATCH_SCREWS:
        if part == 'hatch':
            cuts.append(cyl(x, y, z, 0, (0, yc, zc), CLR_D / 2, -140, -120))
            cuts.append(cyl(x, y, z, 0, (0, yc, zc), 3.3, -140, -131.4))
        else:
            cuts.append(cyl(x, y, z, 0, (0, yc, zc), INSERT_D / 2, -131.0, -131.0 + INSERT_L + 2.0))
    return union(*cuts)


# ---------------------------------------------------------------- part fields
def shell_band(dout):
    return np.maximum(dout, -(dout + W))


def part_field(part, X, Y, Z, dbody):
    x, y, z = X, Y, Z
    dout = outer_d(dbody, x, y, z)
    din = dout  # inside-of-outer-body test (<=0)
    s = shell_band(dout)
    if part in ('front', 'rear'):
        s = union(s, mount_boss_add(x, y, z, din))
        lg_add, lg_cut = lugs(x, y, z, din, part)
        s = union(s, lg_add)
        if part == 'front':
            s = sub(s, np.maximum(B.canopy_d2(x + 0 * y, y + 0 * x) - 0.15, dout))  # canopy opening (0.3 gap to canopy)
            s = union(s, np.maximum(canopy_shelf(x, y, z, dout), -(z - (B.CAN_BASE - 6.0))))
            c2 = B.canopy_d2(x + 0 * y, y + 0 * x)
            rim = mx(-(dout + W), dout - 1.2, -c2 + 0.15, c2 - 3.6)            # raised white frame
            s = union(s, rim)
            s = np.maximum(s, SEAM + CL / 2 - x)                                       # front of seam
            s = union(s, tongue(x, y, z, dout))
            s = sub(s, canopy_screw_cut(x, y, z, 'front'))
        else:
            s = np.maximum(s, x - SEAM)
            s = sub(s, hatch_region(x, y, z, 0.15))
            s = union(s, np.maximum(hatch_flange(x, y, z, dout), x - SEAM))
            s = sub(s, hatch_screw_cut(x, y, z, 'rear'))
        s = sub(s, lg_cut, mount_boss_cut(x, y, z), openings(x, y, z))
        s = np.maximum(s, zcut(x, y) - z)
        return s
    if part == 'canopy':
        s = np.maximum(s, B.canopy_d2(x + 0 * y, y + 0 * x) + 0.15)
        s = sub(s, canopy_screw_cut(x, y, z, 'canopy'))
        return s
    if part == 'hatch':
        s = np.maximum(s, hatch_region(x, y, z, -0.15))
        s = sub(s, hatch_screw_cut(x, y, z, 'hatch'))
        s = np.maximum(s, zcut(x, y) - z)
        return s
    raise ValueError(part)


PART_BOX = {
    'front': ((SEAM - 9, -80.5, 50.0), (136.5, 80.5, 100.0)),
    'rear': ((-135.5, -80.5, 34.0), (SEAM + 1, 80.5, 95.0)),
    'canopy': ((-46, -24, 74.0), (50, 24, 99.0)),
    'hatch': ((-136, -46, 34.0), (-122, 46, 62)),
}
PART_BOX['front'] = ((SEAM - 9, -80.5, 34.0), (136.5, 80.5, 100.0))


def grid_field(part):
    def f(X, Y, Z, h):
        d = body_grid(X, Y, Z, h)
        return part_field(part, X, Y, Z, d).astype(np.float32)
    return f


def point_field(part, p):
    d = B.body_d_points(p)
    return part_field(part, p[:, 0], p[:, 1], p[:, 2], d)


def point_outer(p):
    d = B.body_d_points(p)
    return outer_d(d, p[:, 0], p[:, 1], p[:, 2])
