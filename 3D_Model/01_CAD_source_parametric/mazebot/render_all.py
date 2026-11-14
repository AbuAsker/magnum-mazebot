"""All report renders, made from the delivered meshes."""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from assembly import components, SHELL_PARTS
from render import render, save

OUT = sys.argv[1] if len(sys.argv) > 1 else 'out/renders'
os.makedirs(OUT, exist_ok=True)
t0 = time.time()
comps = components(include_env=True, painted=True, for_render=True)
shell = [c for c in comps if c['name'] in SHELL_PARTS]
shell_fst = [c for c in comps if c['kind'] == 'fastener' and c['group'] == 'shell']
hw = [c for c in comps if c['kind'] == 'hardware']
br = [c for c in comps if c['kind'] == 'printed' and c['group'] == 'chassis_bracket']
br_fst = [c for c in comps if c['kind'] == 'fastener' and c['group'] != 'shell']
env = [c for c in comps if c['kind'] == 'envelope']


def m(c, **kw):
    d = dict(V=c['V'], F=c['F'])
    if 'C' in c and not kw.get('plain'):
        d['C'] = c['C']
    else:
        d['color'] = kw.get('color', c['color'])
    if 'alpha' in kw:
        d['alpha'] = kw['alpha']
    return d


def offs(c, dv):
    d = dict(c); d['V'] = c['V'] + np.asarray(dv, float); return d


SIZE = (1600, 1100)
robot = [m(c) for c in hw + br + br_fst + shell + shell_fst]
views = ['front_3q', 'rear_3q', 'top', 'front', 'rear', 'left', 'right', 'underside']
for v in views:
    save(render(robot, v, size=SIZE, title=f'MazeBot Magnum-Saber body - complete robot, painted scheme - {v}'), f'{OUT}/robot_painted_{v}.png')
    print(v, round(time.time() - t0), flush=True)
# plain printable geometry
plain = [m(c, plain=True, color=(0.88, 0.88, 0.9) if c['name'] in SHELL_PARTS else c['color']) for c in shell + shell_fst] + [m(c) for c in hw + br + br_fst]
for v in ['front_3q', 'rear_3q', 'left']:
    save(render(plain, v, size=SIZE, title=f'Plain printable geometry (unpainted) - {v}'), f'{OUT}/robot_plain_{v}.png')
# shell removed (shows brackets, wiring envelopes)
inside = [m(c) for c in hw + br + br_fst] + [m(c, alpha=0.4) for c in env]
for v in ['front_3q', 'rear_3q', 'top']:
    save(render(inside, v, size=SIZE, title=f'Shell removed - hardware, printed brackets, reserved wiring envelopes (orange) - {v}'), f'{OUT}/robot_shell_removed_{v}.png')
# transparent shell
xr = [m(c) for c in hw + br + br_fst] + [m(c, plain=True, color=(0.6, 0.75, 1.0), alpha=0.28) for c in shell]
for v in ['front_3q', 'left', 'top']:
    save(render(xr, v, size=SIZE, title=f'Shell transparent (x-ray) - {v}'), f'{OUT}/robot_shell_xray_{v}.png')
# exploded robot
EXP = {'Shell_Front': (35, 0, 95), 'Shell_Rear': (-35, 0, 95), 'Canopy': (35, 0, 135), 'Rear_Hatch': (-110, 0, 60),
       'Rear_Wing': (-35, 0, 175), 'Wing_Strut_L': (-35, 0, 140), 'Wing_Strut_R': (-35, 0, 140)}
ex = []
for c in shell:
    ex.append(m(offs(c, EXP[c['name']])))
for c in shell_fst:
    k = 'Shell_Front' if 'Canopy' not in c['name'] and 'Seam' in c['name'] else ('Canopy' if 'Canopy' in c['name'] else ('Rear_Wing' if 'Wing_M3' in c['name'] or 'INS_Wing' in c['name'] else ('Rear_Hatch' if 'Hatch' in c['name'] else 'Shell_Rear')))
    if 'ShellMountNose' in c['name']:
        k = 'Shell_Front'
    ex.append(m(offs(c, np.asarray(EXP[k]) + (0, 0, 12))))
BEX = {'FrontUS_Bracket': (45, 0, 0), 'LeftUS_Bracket': (0, 40, 30), 'ESP32_Cradle': (0, -20, 30), 'L298N_Switch_Carrier': (0, 0, 30),
       'Battery_Tray': (-70, 0, -10), 'Battery_Rail_L': (-40, 25, -12), 'Battery_Rail_R': (-40, -25, -12), 'ShellMount_Nose': (0, 0, 35),
       'ShellMount_RearL': (0, 20, 35), 'ShellMount_RearR': (0, -20, 35), 'TCRT_Spacer_L': (25, 0, -20), 'TCRT_Spacer_R': (25, 0, -20)}
for c in br:
    ex.append(m(offs(c, BEX.get(c['name'], (0, 0, 0)))))
HEX = {'ESP32': (0, -20, 55), 'L298N': (0, 0, 55), 'HCSR04_Left': (0, 60, 30), 'HCSR04_Front': (70, 0, 0), 'Switch_KCD11': (0, 0, 70),
       'Holder18650': (-70, 0, -10), 'Cell18650_A': (-70, 0, 15), 'Cell18650_B': (-70, 0, 15), 'TCRT5000_5ch': (40, 0, -35)}
for c in hw:
    g = c['group']
    ex.append(m(offs(c, HEX.get(g, (0, 0, 0)))))
for v in ['front_3q', 'rear_3q']:
    save(render(ex, v, size=SIZE, title=f'Complete robot - exploded - {v}'), f'{OUT}/robot_exploded_{v}.png')
# shell-only assembly (assembled + exploded)
so = [m(c) for c in shell + shell_fst]
for v in ['front_3q', 'rear_3q', 'underside']:
    save(render(so, v, size=SIZE, title=f'Shell-only assembly - {v}'), f'{OUT}/shell_assembled_{v}.png')
sx = [m(c) for c in ex[:len(shell) + len(shell_fst)]]
for v in ['front_3q', 'rear_3q']:
    save(render(sx, v, size=SIZE, title=f'Shell-only assembly - exploded - {v}'), f'{OUT}/shell_exploded_{v}.png')
print('done', round(time.time() - t0), 's')
