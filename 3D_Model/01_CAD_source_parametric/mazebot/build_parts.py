"""Mesh every printed part from its SDF (marching cubes), save robot-frame meshes + checks."""
import sys, os, time, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from parts import PARTS, KIT
from mesher import eval_grid, mc, clean, check, components, fill_small_holes

scale = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
only = sys.argv[2].split(',') if len(sys.argv) > 2 and sys.argv[2] else None
outdir = sys.argv[3] if len(sys.argv) > 3 else 'cache/parts'
os.makedirs(outdir, exist_ok=True)
report = {}
for part in PARTS + KIT:
    if only and part['name'] not in only:
        continue
    t = time.time()
    h = part['h'] * scale
    lo, hi = part['box']
    vol, ax = eval_grid(part['fn'], lo, hi, h)
    np.savez_compressed(os.path.join(outdir, part['name'] + '_vol.npz'), vol=vol.astype(np.float16),
                        origin=np.array([ax[0][0], ax[1][0], ax[2][0]]), h=h)
    V, F = mc(vol, ax, h)
    del vol
    V, F = clean(V, F)
    n, lab = components(F, len(V))
    removed = 0
    if n > 1:
        cnt = np.bincount(lab[F[:, 0]], minlength=n)
        print(f"   {part['name']}: {n} shells, face counts {sorted(cnt.tolist(), reverse=True)[:6]}")
        if part['kind'] != 'kit':
            keep = cnt >= 0.01 * cnt.max()          # drop marching-cubes specks (<1% of main shell)
            removed = int((~keep).sum())
            F = F[keep[lab[F[:, 0]]]]; V, F = clean(V, F)
    c0 = check(V, F)
    filled = 0
    if c0['boundary_edges']:
        V, F, filled = fill_small_holes(V, F)
    c = check(V, F); c['holes_filled'] = filled
    tries = 0
    while c['nonmanifold_edges'] and tries < 4:          # marching-cubes pinch: re-mesh with a tiny grid shift
        tries += 1
        sh = np.array([0.37, 0.23, 0.11]) * h * tries
        vol, ax = eval_grid(part['fn'], np.asarray(lo) + sh, np.asarray(hi) + sh, h)
        np.savez_compressed(os.path.join(outdir, part['name'] + '_vol.npz'), vol=vol.astype(np.float16),
                            origin=np.array([ax[0][0], ax[1][0], ax[2][0]]), h=h)
        V, F = mc(vol, ax, h); del vol
        V, F = clean(V, F)
        n, lab = components(F, len(V))
        if n > 1 and part['kind'] != 'kit':
            cnt = np.bincount(lab[F[:, 0]], minlength=n); keep = cnt >= 0.01 * cnt.max()
            F = F[keep[lab[F[:, 0]]]]; V, F = clean(V, F)
        if check(V, F)['boundary_edges']:
            V, F, filled = fill_small_holes(V, F)
        c = check(V, F); c['holes_filled'] = filled; c['grid_shift_retries'] = tries
    c['h'] = h; c['seconds'] = round(time.time() - t, 1); c['specks_removed'] = removed
    report[part['name']] = c
    np.savez_compressed(os.path.join(outdir, part['name'] + '.npz'), V=V.astype(np.float32), F=F.astype(np.int32))
    print(f"{part['name']:22s} faces={len(F):8d} shells={c['shells']} bnd={c['boundary_edges']} nm={c['nonmanifold_edges']} "
          f"vol={c['volume_mm3']/1000:.1f}cm3 t={c['seconds']}s bbox={c['bbox_min']}..{c['bbox_max']}", flush=True)
json.dump(report, open(os.path.join(outdir, 'mesh_report.json'), 'w'), indent=1)
