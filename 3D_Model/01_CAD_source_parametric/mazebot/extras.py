"""Fasteners (simplified nominal geometry) and reserved wiring/connector envelopes, robot frame."""
import numpy as np
from params import P
import shell as S
import brackets as K
import body as B
from meshprim import box, cylinder, hexprism, merge

UT, UB, LT, LB = P['upper_deck_top'], P['upper_deck_bot'], P['lower_deck_top'], P['lower_deck_bot']
STEEL = (0.62, 0.63, 0.66); BRASS = (0.85, 0.68, 0.3); NYLON = (0.9, 0.9, 0.85)


def _axis_frame(axis):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    return a


def screw(p, axis, L, head='BH', d=3.0):
    """p = point on bearing face (under head); axis = direction from head toward tip"""
    a = _axis_frame(axis); p = np.asarray(p, float)
    parts = [cylinder(p, p + a * L, d / 2 * 0.95, 16)]
    if head == 'BH':
        parts.append(cylinder(p - a * 1.65, p, 2.85, 20))
    elif head == 'SH':
        parts.append(cylinder(p - a * 3.0, p, 2.75, 20))
    elif head == 'FH':   # countersunk: head inside material, top flush at p
        parts.append(cylinder(p, p + a * 1.7, 2.6, 20))
    return merge(parts)


def nut(p, axis, h=2.4):
    a = _axis_frame(axis); p = np.asarray(p, float)
    return hexprism(p, p + a * h, 5.5)


def insert(p, axis, L=5.7):
    a = _axis_frame(axis); p = np.asarray(p, float)
    return cylinder(p, p + a * L, 2.0, 16)     # modelled at installed bore Ø4.0 (knurl melts into wall)


def fasteners():
    """returns list of (name, V, F, color, group) ; group in {'shell','brackets','tcrt'}"""
    out = []
    dn = (0, 0, -1); up = (0, 0, 1)

    def add(name, VF, col=STEEL, grp='brackets'):
        out.append((name, VF[0], VF[1], col, grp))
    # front US bracket: 2x M3x8 BH from top of upper deck into inserts
    for i, s in enumerate((1, -1)):
        add(f'FST_FrontUS_M3x8_BH_{i+1}', screw((116.6, s * 30.7, UT), dn, 8))
        add(f'INS_FrontUS_M3_{i+1}', insert((116.6, s * 30.7, UB - 5.7), up), BRASS)
    # left US bracket
    add('FST_LeftUS_M3x10_BH_standoff', screw((0, 56.55, UT + 2.5), dn, 10))
    for i, s in enumerate((1, -1)):
        add(f'FST_LeftUS_M3x8_FH_{i+1}', screw((s * 7.3, 70.15, UT + 2.0), dn, 8, 'FH'))
        add(f'NUT_LeftUS_M3_{i+1}', nut((s * 7.3, 70.15, UB), dn))
    # ESP32 cradle
    zp = P['esp32_pcb_bottom_z']
    for i, (hx, hy) in enumerate(K.ESP_HOLES):
        add(f'FST_ESP32_M3x6_BH_{i+1}', screw((hx, hy, zp + 1.6), dn, 6))
        add(f'INS_ESP32_M3_{i+1}', insert((hx, hy, zp - 5.7), up), BRASS)
    add('FST_ESP32_M3x10_BH_standoff', screw((0, -56.55, UT + 3.0), dn, 10))
    add('FST_ESP32_M3x8_FH_centre', screw((-3.9, 0, UT + 3.0), dn, 8, 'FH'))
    add('NUT_ESP32_M3_centre', nut((-3.9, 0, UB), dn))
    # L298N + switch carrier
    zl = P['l298n_pcb_bottom_z']
    for i, (hx, hy) in enumerate(K.L_HOLES):
        add(f'FST_L298N_M3x6_BH_{i+1}', screw((hx, hy, zl + 1.6), dn, 6))
        add(f'INS_L298N_M3_{i+1}', insert((hx, hy, zl - 5.7), up), BRASS)
    add('FST_Carrier_M3x8_FH_centre', screw((-58.2, 0, UT + 2.5), dn, 8, 'FH'))
    add('NUT_Carrier_M3_centre', nut((-58.2, 0, UB), dn))
    for i, s in enumerate((1, -1)):
        add(f'FST_Carrier_M3x10_BH_standoff_{i+1}', screw((-85.1, s * 45.05, UT + 2.5), dn, 10))
    # battery tray + rails
    for i, s in enumerate((1, -1)):
        add(f'FST_Tray_M3x8_FH_{i+1}', screw((K.BX, s * 20.0, LT), up, 8, 'FH'))
        add(f'NUT_Tray_M3_{i+1}', nut((K.BX, s * 20.0, LT + 2.0 + 2.0), up))
        for j, (hx, hy) in enumerate(((-116.7, 46.75), (-99.7, 49.95))):
            add(f'FST_Rail_M3x8_FH_{i+1}{j+1}', screw((hx, s * hy, LT + 2.6), dn, 8, 'FH'))
            add(f'NUT_Rail_M3_{i+1}{j+1}', nut((hx, s * hy, LB), dn))
    # mount pillars: base screws + nuts, inserts
    pillars = [('Nose', S.MOUNT_FRONT, [(85.6, 4.65), (85.6, -4.65)])] + \
              [(f'Rear{"L" if m[1] > 0 else "R"}', m, [(-99.7, np.sign(m[1]) * 49.95), (-115.0, np.sign(m[1]) * 37.35)]) for m in S.MOUNT_REAR]
    for nm, (mx_, my_, ms), holes in pillars:
        add(f'INS_Mount{nm}_M3', insert((mx_, my_, ms + 1.5 - 5.7), up), BRASS)
        for j, h in enumerate(holes):
            add(f'FST_Mount{nm}_M3x8_FH_{j+1}', screw((h[0], h[1], UT + 3.0), dn, 8, 'FH'))
            add(f'NUT_Mount{nm}_M3_{j+1}', nut((h[0], h[1], UB), dn))
        zt = float(B.H(np.array(mx_), np.array(my_)))
        add(f'FST_ShellMount{nm}_M3x12_BH', screw((mx_, my_, zt - 2.4), dn, 12), STEEL, 'shell')
    # TCRT board: M3x16 from top of lower deck, spacer, nyloc nut under board
    zboard_bot = P['tcrt_sensor_face_z'] + P['tcrt_body_h']
    for i, s in enumerate((1, -1)):
        add(f'FST_TCRT_M3x16_BH_{i+1}', screw((115.0, s * 37.35, LT), dn, 16), STEEL, 'tcrt')
        add(f'NUT_TCRT_M3_nyloc_{i+1}', nut((115.0, s * 37.35, zboard_bot), dn, 4.0), NYLON, 'tcrt')
    # ---------------- shell-side hardware ----------------
    for i, (yc, zc, kind) in enumerate(S.lug_geom(None)):
        add(f'FST_Seam_M3x10_BH_{i+1}', screw((S.SEAM + 3.5, yc, zc), (-1, 0, 0), 10), STEEL, 'shell')
        add(f'INS_Seam_M3_{i+1}', insert((S.SEAM - 0.2, yc, zc), (-1, 0, 0)), BRASS, 'shell')
    for i, (cx, cy) in enumerate(S.CAN_SCREWS):
        zt = float(B.H(np.array(cx), np.array(cy)))
        add(f'FST_Canopy_M3x8_BH_{i+1}', screw((cx, cy, zt - 1.2), dn, 8), STEEL, 'shell')
        add(f'INS_Canopy_M3_{i+1}', insert((cx, cy, zt - P['wall'] - 5.7), up), BRASS, 'shell')
    for i, (yc, zc) in enumerate(S.HATCH_SCREWS):
        add(f'FST_Hatch_M3x10_thumb_{i+1}', screw((-131.4, yc, zc), (1, 0, 0), 10), STEEL, 'shell')
        add(f'INS_Hatch_M3_{i+1}', insert((-130.6, yc, zc), (1, 0, 0)), BRASS, 'shell')
    for i, (fx, fy) in enumerate(K.STRUT_FOOT):
        zt = float(B.H(np.array(fx), np.array(fy)))
        add(f'FST_StrutFoot_M3x8_BH_{i+1}', screw((fx, fy, zt + 3.0 - 1.8), dn, 8), STEEL, 'shell')
        add(f'INS_StrutFoot_M3_{i+1}', insert((fx, fy, zt - 6.0), up), BRASS, 'shell')
    for i, (sx_, sy_) in enumerate(K.STRUT_TOP):
        zw = float(K.wing_lower_z(sx_))
        ztop = zw + 2 * K.WING_TH / np.cos(K.WING_ANG)
        add(f'FST_Wing_M3x10_FH_{i+1}', screw((sx_, sy_, ztop), dn, 10, 'FH'), STEEL, 'shell')
        add(f'INS_Wing_M3_{i+1}', insert((sx_, sy_, zw - 5.7), up), BRASS, 'shell')
    return out


def envelopes():
    """reserved space for connectors, plugs, solder joints and cable bundles (not solids to print)"""
    E = []
    xb = P['front_us_back_x']; zc = P['front_us_center_z']
    E.append(('ENV_FrontUS_DupontPlug', box((xb - 4.6, -5.6, zc + 10.3), (xb - 0.2, 5.6, zc + 24.5))))
    E.append(('ENV_FrontUS_CableBend', box((xb - 13.0, -6.0, zc + 22.0), (xb - 0.2, 6.0, zc + 28.5))))
    yb = P['left_us_face_y'] - 13.4; zl = P['left_us_board_bottom_z'] + 20.0
    E.append(('ENV_LeftUS_SolderJoints', box((-6.2, yb - 4.6, zl), (6.2, yb + 0.2, zl + 6.6))))
    E.append(('ENV_LeftUS_CableBend', box((-6.5, yb - 14.0, zl + 5.0), (6.5, yb + 0.2, zl + 10.2))))
    zp = P['esp32_pcb_bottom_z']
    for x0 in (-10.19, 15.21):
        E.append((f'ENV_ESP32_Dupont_x{x0:+.0f}', box((x0 - 1.35, -52.0, zp - 16.6), (x0 + 1.35, -16.4, zp - 2.5))))
        E.append((f'ENV_ESP32_CableBend_x{x0:+.0f}', box((x0 - 1.5 if x0 < 0 else x0 - 4.0, -52.0, UT + 0.3), (x0 + 4.0 if x0 < 0 else x0 + 1.5, -16.4, zp - 16.6))))
    E.append(('ENV_ESP32_USB_Plug', box((-3.0, -86.0, zp + 1.6 - 2.6), (8.0, -63.0, zp + 1.6 + 4.6))))
    # L298N screw-terminal wire entries (motor outputs +-Y sides, power/logic front +X edge)
    zl3 = P['l298n_pcb_bottom_z']
    E.append(('ENV_L298N_MotorWires_L', box((-72.0, 21.6, zl3 + 2.0), (-43.0, 30.0, zl3 + 12.0))))
    E.append(('ENV_L298N_MotorWires_R', box((-72.0, -30.0, zl3 + 2.0), (-43.0, -21.6, zl3 + 12.0))))
    E.append(('ENV_L298N_Power_Logic', box((-37.2, -20.0, zl3 + 1.6), (-28.0, 20.0, zl3 + 14.0))))
    sx, sy = P['switch_xy']; ztop = K.switch_z()
    E.append(('ENV_Switch_Terminals', box((sx - 6.0, sy - 4.0, ztop - 19.3 - 8.0), (sx + 6.0, sy + 4.0, ztop - 19.3 + 0.5))))
    E.append(('ENV_Battery_Leads', box((-104.0, -6.0, UB - 3.0), (-93.0, 6.0, UB + 14.0))))
    E.append(('ENV_Battery_Leads_Loop', box((-112.0, 30.0, LT + 18.4), (-88.0, 40.0, UB - 0.5))))
    # TCRT harness: Dupont housings on right-angle header + bend up through lower-deck Ø19 hole
    rear = P['tcrt_slot_x'] - 4.0; zb = P['tcrt_sensor_face_z'] + P['tcrt_body_h']
    E.append(('ENV_TCRT_Dupont', box((rear - 14.0, -9.2, zb - 2.6), (rear - 0.2, 9.2, zb))))
    E.append(('ENV_TCRT_CableRise', box((rear - 19.0, -4.5, zb - 2.6), (rear - 13.0, 4.5, LB + 4.0))))
    return E
