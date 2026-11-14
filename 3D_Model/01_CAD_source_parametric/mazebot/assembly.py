"""Collects the complete robot assembly and the shell-only assembly from delivered geometry."""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hardware import build_hardware
from extras import fasteners, envelopes
from parts import PARTS
import livery

PD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cache', 'parts_dec')   # delivered meshes
SHELL_PARTS = ['Shell_Front', 'Shell_Rear', 'Canopy', 'Rear_Hatch', 'Rear_Wing', 'Wing_Strut_L', 'Wing_Strut_R']
PRINT_COL = {'white': (0.93, 0.93, 0.94), 'black': (0.12, 0.12, 0.13), 'blue': (0.15, 0.38, 0.85), 'grey': (0.98, 0.55, 0.12)}


def subdivide(V, F, maxlen=4.0, iters=6):
    for _ in range(iters):
        e = np.stack([np.linalg.norm(V[F[:, 1]] - V[F[:, 0]], axis=1), np.linalg.norm(V[F[:, 2]] - V[F[:, 1]], axis=1),
                      np.linalg.norm(V[F[:, 0]] - V[F[:, 2]], axis=1)], 1)
        big = e.max(1) > maxlen
        if not big.any():
            break
        Fb = F[big]; k = e[big].argmax(1)
        a = np.where(k == 0, Fb[:, 0], np.where(k == 1, Fb[:, 1], Fb[:, 2]))
        b = np.where(k == 0, Fb[:, 1], np.where(k == 1, Fb[:, 2], Fb[:, 0]))
        c = np.where(k == 0, Fb[:, 2], np.where(k == 1, Fb[:, 0], Fb[:, 1]))
        m = np.arange(len(V), len(V) + len(Fb))
        V = np.vstack([V, (V[a] + V[b]) / 2])
        F = np.vstack([F[~big], np.c_[a, m, c], np.c_[m, b, c]])
    return V, F


def load_part(name):
    z = np.load(os.path.join(PD, name + '.npz'))
    return z['V'].astype(np.float64), z['F'].astype(np.int64)


def components(include_env=True, painted=True, for_render=False, paint_mode='face'):
    """list of dicts: name, kind(hardware/printed/fastener/envelope), group, V, F, color or C, meta"""
    out = []
    for it in build_hardware():
        V, F = (subdivide(it.V, it.F) if for_render else (it.V, it.F))
        out.append(dict(name=it.name, kind='hardware', group=it.group, cat=it.cat, V=V, F=F, color=it.color,
                        src=it.src, solid=it.solid, T=it.T_rigid, unit_scale=it.unit_scale, extra_scale=it.extra_scale,
                        provisional=it.provisional))
    for q in PARTS:
        V, F = load_part(q['name'])
        d = dict(name=q['name'], kind='printed', group='shell' if q['name'] in SHELL_PARTS else 'chassis_bracket', V=V, F=F,
                 color=PRINT_COL[q['col']], mat=q['mat'])
        if painted and q['name'] in SHELL_PARTS:
            V, F = subdivide(V, F, maxlen=0.9 if paint_mode == 'face' else 1.4, iters=12)   # flat subdivision: same shape, finer paint
            d['V'], d['F'] = V, F
            n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            if paint_mode == 'face':
                C = V[F].mean(1)
                n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
                d['C'] = livery.shell_colours(q['name'], C, n)
            else:
                vn = np.zeros_like(V)
                for k in range(3):
                    np.add.at(vn, F[:, k], n)
                vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
                d['Cv'] = livery.shell_colours(q['name'], V, vn)
        out.append(d)
    for (nm, V, F, col, grp) in fasteners():
        V2, F2 = (subdivide(V, F, 3.0) if for_render else (V, F))
        out.append(dict(name=nm, kind='fastener', group='shell' if grp == 'shell' else 'chassis_bracket', V=V2, F=F2, color=col))
    if include_env:
        for nm, (V, F) in envelopes():
            V2, F2 = (subdivide(V, F, 4.0) if for_render else (V, F))
            out.append(dict(name=nm, kind='envelope', group='envelope', V=V2, F=F2, color=(1.0, 0.5, 0.1), alpha=0.35))
    return out
