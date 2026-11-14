"""Registry of every printed part: SDF field, evaluation box, voxel size, print orientation, material/colour."""
import numpy as np
from params import P
import shell as S
import brackets as K

R_UP = np.eye(3)
R_XDOWN = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)     # robot +X -> print -Z (front face on bed)
R_XUP = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float)       # robot -X -> print -Z (rear face on bed)
R_YDOWN = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)     # robot +Y -> print -Z
R_YUP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)       # robot -Y -> print -Z
R_FLIP = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)     # upside down (top face on bed)


def _shell(part):
    return S.grid_field(part)


def _plain(fn):
    def f(X, Y, Z, h):
        return fn(X, Y, Z).astype(np.float32)
    return f


def _strut(s):
    def f(X, Y, Z, h):
        d = S.body_grid(X, Y, Z, h)
        dout = S.outer_d(d, X, Y, Z)
        return K.strut(X, Y, Z, s, dout).astype(np.float32)
    return f


WHITE, BLACK, BLUE, GREY = 'white', 'black', 'blue', 'grey'

PARTS = [
    # name, field, (lo, hi), voxel, print_rot, material, print colour, role
    dict(name='Shell_Front', fn=_shell('front'), box=S.PART_BOX['front'], h=P['voxel_shell'], rot=R_UP, mat='PETG', col=WHITE, kind='shell'),
    dict(name='Shell_Rear', fn=_shell('rear'), box=S.PART_BOX['rear'], h=P['voxel_shell'], rot=R_UP, mat='PETG', col=WHITE, kind='shell'),
    dict(name='Canopy', fn=_shell('canopy'), box=S.PART_BOX['canopy'], h=P['voxel_shell'], rot=R_UP, mat='PETG', col=BLACK, kind='shell'),
    dict(name='Rear_Hatch', fn=_shell('hatch'), box=S.PART_BOX['hatch'], h=P['voxel_shell'], rot=R_XUP, mat='PETG', col=BLACK, kind='shell'),
    dict(name='Rear_Wing', fn=_plain(K.wing), box=((-136, -76, 88), (-95, 76, 118)), h=0.35, rot=R_UP, mat='PETG', col=BLUE, kind='shell'),
    dict(name='Wing_Strut_L', fn=_strut(1), box=((-133, 21, 62), (-102, 43, 104)), h=P['voxel_shell'], rot=R_YDOWN, mat='PETG', col=BLACK, kind='shell'),
    dict(name='Wing_Strut_R', fn=_strut(-1), box=((-133, -43, 62), (-102, -21, 104)), h=P['voxel_shell'], rot=R_YUP, mat='PETG', col=BLACK, kind='shell'),
    dict(name='FrontUS_Bracket', fn=_plain(K.front_us), box=((94, -38, 21), (124, 38, 49)), h=0.22, rot=R_FLIP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='LeftUS_Bracket', fn=_plain(K.left_us), box=((-29, 49, 48), (29, 76, 75)), h=0.22, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='ESP32_Cradle', fn=_plain(K.esp32), box=((-20, -66, 48), (22, 7, 76)), h=0.22, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='L298N_Switch_Carrier', fn=_plain(K.l298n), box=((-106, -53, 48), (-34, 53, 90)), h=0.25, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='Battery_Tray', fn=_plain(K.tray), box=((-133, -43, 17), (-79, 43, 36)), h=0.25, rot=R_XUP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='Battery_Rail_L', fn=_plain(lambda x, y, z: K.rail(x, y, z, 1)), box=((-124, 35, 20), (-86, 56, 28)), h=0.2, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='Battery_Rail_R', fn=_plain(lambda x, y, z: K.rail(x, y, z, -1)), box=((-124, -56, 20), (-86, -35, 28)), h=0.2, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='ShellMount_Nose', fn=_plain(K.nose_pillar), box=((68, -15, 48), (93, 15, 70)), h=0.22, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='ShellMount_RearL', fn=_plain(lambda x, y, z: K.rear_pillar(x, y, z, 1)), box=((-123, 28, 48), (-85, 58, 80)), h=0.22, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
    dict(name='ShellMount_RearR', fn=_plain(lambda x, y, z: K.rear_pillar(x, y, z, -1)), box=((-123, -58, 48), (-85, -28, 80)), h=0.22, rot=R_UP, mat='PETG', col=GREY, kind='bracket'),
]
# TCRT spacers in assembly position (2 x default length) + height kit printed separately
_TL = P['lower_deck_bot'] - (P['tcrt_sensor_face_z'] + P['tcrt_body_h'] + P['tcrt_board'][2])
TCRT_SPACER_L = round(_TL, 2)
for s_, nm in ((1, 'L'), (-1, 'R')):
    zb = P['lower_deck_bot'] - TCRT_SPACER_L
    PARTS.append(dict(name=f'TCRT_Spacer_{nm}', fn=_plain(lambda x, y, z, s_=s_, zb=zb: K.tcrt_spacer(x, y, z - zb, TCRT_SPACER_L, 115.0, s_ * 37.35)),
                      box=((110, s_ * 37.35 - 5, zb - 2), (120, s_ * 37.35 + 5, zb + TCRT_SPACER_L + 2)), h=0.15, rot=R_UP, mat='PETG', col=GREY, kind='bracket'))
# off-robot items (print only, not in assembly)
KIT = [
    dict(name='TCRT_Spacer_Kit', fn=_plain(lambda x, y, z: np.minimum.reduce([K.tcrt_spacer(x, y, z, L, 9 * i, 0) for i, L in enumerate((2.7, 3.7, 4.7, 5.7, 6.7, 7.7))])),
         box=((-5, -5, -1), (51, 5, 9)), h=0.15, rot=R_UP, mat='PETG', col=GREY, kind='kit'),
    dict(name='FitTest_Coupon_A', fn=_plain(K.coupon_a), box=((-1, -1, -1), (71, 41, 9)), h=0.15, rot=R_UP, mat='PETG', col=GREY, kind='kit'),
    dict(name='FitTest_Coupon_B', fn=_plain(K.coupon_b), box=((-1, -1, -1), (71, 41, 9)), h=0.15, rot=R_UP, mat='PETG', col=GREY, kind='kit'),
]
