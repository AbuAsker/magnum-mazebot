"""Places all purchased hardware in the robot frame.
STEP-sourced items keep a reference (file, solid id, rigid transform) so the STEP writer can
re-emit the ORIGINAL B-rep; provisional items (cells, TCRT5000 board, fasteners, connector
and wiring envelopes) are generated meshes, flagged 'provisional'."""
import os, sys, pickle
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
sys.path.insert(0, HERE)
import steplib  # noqa (needed for unpickling Ref)
from params import P
from meshprim import box, cylinder, hexprism, merge, transform

CACHE = os.path.join(HERE, '..', 'cache')
SRC = os.environ.get('MAZEBOT_INPUTS', '/home/claude/inputs/3D design')
FILES = {
    'chassis': '4WD arduino buggy.stp', 'motor': 'MazeBot_TT_DC_Motor.step',
    'hcsr04': 'Ultrasonic sensor.step', 'l298n': 'L298N Motor Driver.step',
    'esp32': 'usb-micro_esp32_30pinpin.step', 'holder': '18650-holder2.step',
    'switch': 'rocker switch KCD11.stp'}

COL = dict(acrylic=(0.80, 0.86, 0.92), brass=(0.80, 0.62, 0.25), steel=(0.70, 0.70, 0.72),
           tyre=(0.10, 0.10, 0.10), hub=(0.95, 0.80, 0.10), motor=(0.95, 0.85, 0.15),
           pcb_blue=(0.10, 0.35, 0.75), pcb_black=(0.12, 0.12, 0.12), pcb_red=(0.75, 0.10, 0.10),
           holder=(0.15, 0.15, 0.15), cell=(0.20, 0.55, 0.25), switch=(0.08, 0.08, 0.08),
           env=(1.0, 0.45, 0.0), wire=(0.9, 0.3, 0.1), silver=(0.82, 0.82, 0.85))


def Tm(R, t):
    T = np.eye(4); T[:3, :3] = np.asarray(R, float); T[:3, 3] = t
    return T


R_FILE = Tm([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], [0, -P['file_to_robot_dx'], -P['floor_z_file']])


def load(key):
    return pickle.load(open(os.path.join(CACHE, key + '.pkl'), 'rb'))


class Item:
    def __init__(self, name, cat, V, F, color, src=None, solid=None, T_rigid=None, unit_scale=1.0,
                 extra_scale=1.0, provisional=False, group=None):
        self.name, self.cat, self.V, self.F, self.color = name, cat, V.astype(np.float64), F, color
        self.src, self.solid, self.T_rigid = src, solid, T_rigid
        self.unit_scale, self.extra_scale = unit_scale, extra_scale
        self.provisional, self.group = provisional, group or name


def step_items(key, parts, R_place, name_fn, color_fn, cat, extra_scale=1.0, group=None):
    """parts: list from inventory pickle (V already in file-mm world). R_place maps file-mm -> robot"""
    out = []
    S = np.diag([extra_scale] * 3 + [1.0])
    for i, p in enumerate(parts):
        if not len(p['V']):
            continue
        sc = float(np.linalg.norm(p['T'][:3, 0])); p['scale'] = sc
        T_file_mm_rigid = p['T'] @ np.diag([1 / sc] * 3 + [1.0])  # geometry (in mm) -> file mm world
        V = transform(transform(p['V'].astype(float), S), R_place)
        # rigid transform for STEP: geometry in its own unit -> robot mm (unit conversion done by reader)
        T_r = R_place @ S @ T_file_mm_rigid
        out.append(Item(name_fn(p, i), cat, V, p['F'], color_fn(p), src=FILES[key], solid=int(p['solid']),
                        T_rigid=T_r, unit_scale=p['scale'], extra_scale=extra_scale, group=group))
    return out


def build_hardware():
    items = []
    # ---------------- chassis ----------------
    ch = load('chassis')
    cnt = {}

    def chname(p, i):
        base = p['path'].split('/')[-1]
        if 'chassis orig' in base:
            base = 'Deck_Lower' if p['V'][:, 2].min() < 1 else 'Deck_Upper'
        cnt[base] = cnt.get(base, 0) + 1
        return f"{base.replace(' ', '_')}_{cnt[base]}"

    def chcol(p):
        b = p['path']
        if 'chassis orig' in b: return COL['acrylic']
        if 'standoff' in b: return COL['brass']
        if 'tyre' in b: return COL['tyre']
        if 'wheel' in b: return COL['hub']
        if 'motor mount' in b: return COL['acrylic']
        return COL['steel']
    def replaced(p):   # top-deck standoff screws replaced by longer M3x10 through printed brackets
        if 'M3 X 6 screw' not in p['path']:
            return False
        c = transform(p['V'].astype(float), R_FILE).mean(0)
        return c[2] > 50 and any(np.hypot(c[0] - a, c[1] - b) < 3 for a, b in ((0, 56.55), (0, -56.55), (-85.1, 45.05), (-85.1, -45.05)))
    keep = [p for p in ch if 'Motor_Gear_Box' not in p['path'] and not replaced(p)]
    items += step_items('chassis', keep, R_FILE, chname, chcol, 'chassis')
    # ---------------- supplied TT motors at the 4 chassis motor stations ----------------
    mo = load('motor')
    ax = P['axle_z']; wb = P['wheelbase'] / 2
    stations = {
        'Motor_FL': Tm(np.diag([-1, -1, 1]), [wb - 18.9, 39.6, ax]),
        'Motor_FR': Tm(np.diag([-1, 1, -1]), [wb - 18.9, -39.6, ax]),
        'Motor_RL': Tm(np.diag([1, 1, 1]), [-wb + 18.9, 39.0, ax]),
        'Motor_RR': Tm(np.diag([1, -1, -1]), [-wb + 18.9, -39.0, ax]),
    }
    for nm, T in stations.items():
        items += step_items('motor', mo, T, lambda p, i, nm=nm: f"{nm}_s{i}", lambda p: COL['motor'], 'drivetrain', group=nm)
    # ---------------- ESP32 ----------------
    es = load('esp32')
    cx, cy = P['esp32_center']
    T = Tm(np.eye(3), [cx - 12.05, cy - 23.25, P['esp32_pcb_bottom_z'] + 1.6])
    items += step_items('esp32', es, T, lambda p, i: f"ESP32_s{i}",
                        lambda p: COL['pcb_black'] if p['nfaces'] > 1000 else COL['silver'], 'electronics', group='ESP32')
    # ---------------- L298N ----------------
    ln = load('l298n')
    T = Tm([[0, -1, 0], [1, 0, 0], [0, 0, 1]], [-107.2, 89.45, P['l298n_pcb_bottom_z'] + 13.3])
    T[:3, 3] = [P['l298n_center'][0] - 48.7, P['l298n_center'][1] + 89.45, P['l298n_pcb_bottom_z'] + 13.3]
    items += step_items('l298n', ln, T, lambda p, i: 'L298N', lambda p: COL['pcb_red'], 'electronics', group='L298N')
    # ---------------- HC-SR04 x2 (scale-corrected) ----------------
    us = load('hcsr04'); s = P['hcsr04_scale']
    zc = P['front_us_center_z']
    # facing +X, inverted (header up): local X->-Y, local Y->-Z, local Z->+X
    T_f = Tm([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], [P['front_us_back_x'], 0, zc])
    items += step_items('hcsr04', us, T_f, lambda p, i: f"HCSR04_Front_s{i}",
                        lambda p: COL['pcb_blue'] if p['nfaces'] == 774 else COL['silver'], 'sensor', s, group='HCSR04_Front')
    yb = P['left_us_face_y'] - 13.4
    zc = P['left_us_board_bottom_z'] + 10.0
    T_l = Tm([[1, 0, 0], [0, 0, 1], [0, -1, 0]], [P['left_us_x'], yb, zc])
    items += step_items('hcsr04', us, T_l, lambda p, i: f"HCSR04_Left_s{i}",
                        lambda p: COL['pcb_blue'] if p['nfaces'] == 774 else COL['silver'], 'sensor', s, group='HCSR04_Left')
    # ---------------- KCD11 switch ----------------
    sw = load('switch'); sx, sy = P['switch_xy']
    import body as _B
    top = float(_B.H(np.array(sx), np.array(sy))) + 0.5           # rocker top 0.5 proud of shell
    T = Tm([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], [sx, sy, top - 2.42])
    items += step_items('switch', sw, T, lambda p, i: 'Switch_KCD11', lambda p: COL['switch'], 'electrical', group='Switch_KCD11')
    # ---------------- battery holder + cells ----------------
    ho = load('holder'); bx = P['battery_center_x']
    zb = P['lower_deck_top'] + P['tray_base_thk']
    T = Tm(np.eye(3), [bx, 0, zb])
    items += step_items('holder', ho, T, lambda p, i: f"Holder18650_{p['path'].split('/')[-1]}",
                        lambda p: COL['holder'] if 'Holder' in p['path'] else COL['steel'], 'electrical', group='Holder18650')
    zc = zb + 2.0 + P['cell_d'] / 2
    for k, dx in (('A', 10), ('B', -10)):
        V, F = cylinder([bx + dx, -P['cell_len'] / 2, zc], [bx + dx, P['cell_len'] / 2, zc], P['cell_d'] / 2, 40)
        items.append(Item(f'Cell18650_{k}', 'electrical', V, F, COL['cell'], provisional=True))
    # ---------------- TCRT5000 5-channel board (provisional geometry from drawing) ----------------
    bw, bd, bt = P['tcrt_board']
    rear = P['tcrt_slot_x'] - 4.0
    ztop = P['tcrt_sensor_face_z'] + P['tcrt_body_h'] + bt
    parts = [box([rear, -bw / 2, ztop - bt], [rear + bd, bw / 2, ztop])]
    sx_ = rear + bd - 5.2
    for y in (-44.7, -24.6, 0.0, 24.6, 44.7):
        parts.append(box([sx_ - 5.1, y - 2.9, P['tcrt_sensor_face_z']], [sx_ + 5.1, y + 2.9, ztop - bt]))
    # 7-pin right-angle header on component side, pins pointing -X
    parts.append(box([rear - 0.0, -8.9, ztop - bt - 2.54], [rear + 2.5, 8.9, ztop - bt]))
    for k in range(7):
        y = (k - 3) * 2.54
        parts.append(box([rear - 4.8, y - 0.32, ztop - bt - 1.59], [rear + 2.5, y + 0.32, ztop - bt - 0.95]))
    V, F = merge(parts)
    items.append(Item('TCRT5000_5ch', 'sensor', V, F, (0.1, 0.3, 0.8), provisional=True))
    return items


def chassis_holes():
    return pickle.load(open(os.path.join(CACHE, 'holes_robot.pkl'), 'rb'))


if __name__ == '__main__':
    its = build_hardware()
    import collections
    g = collections.OrderedDict()
    for it in its:
        g.setdefault(it.group.split('_')[0] if it.cat == 'chassis' else it.group, []).append(it)
    for k, v in g.items():
        V = np.vstack([i.V for i in v])
        print(f"{k:22s} n={len(v):3d} min={V.min(0).round(2)} max={V.max(0).round(2)}")
