"""Geometric validation of the delivered meshes / SDF parts. Writes out/validation.json"""
import sys, os, json, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from params import P
import shell as S, brackets as K, body as B
from parts import PARTS, KIT, TCRT_SPACER_L
from hardware import build_hardware
from extras import fasteners, envelopes
from outline import deck_sdf

rng = np.random.default_rng(1)
PD = 'cache/parts'          # voxel fields (exact generators)
PDM = 'cache/parts_dec'     # delivered (decimated) meshes


def sample_surface(V, F, density=2.0, cap=150000):
    """area-weighted random points on triangles (density pts/mm^2) + all vertices (capped)"""
    a = V[F[:, 1]] - V[F[:, 0]]; b = V[F[:, 2]] - V[F[:, 0]]
    area = 0.5 * np.linalg.norm(np.cross(a, b), axis=1)
    n = int(min(cap, max(200, area.sum() * density)))
    idx = rng.choice(len(F), n, p=area / area.sum())
    r1 = np.sqrt(rng.random(n)); r2 = rng.random(n)
    pts = V[F[idx, 0]] * (1 - r1)[:, None] + V[F[idx, 1]] * (r1 * (1 - r2))[:, None] + V[F[idx, 2]] * (r1 * r2)[:, None]
    vv = V if len(V) < cap else V[rng.choice(len(V), cap, replace=False)]
    return np.vstack([pts, vv])


_VOLS = {}


def point_eval(name):
    """signed distance of printed part `name` at points, trilinearly sampled from the SAME voxel field
    that produced the delivered mesh (outside the field box: +10)"""
    from scipy import ndimage
    if name not in _VOLS:
        z = np.load(f'{PD}/{name}_vol.npz')
        _VOLS[name] = (z['vol'].astype(np.float32), z['origin'], float(z['h']))
    vol, o, h = _VOLS[name]

    def f(p):
        g = (p - o) / h
        inside = np.all((g >= 0) & (g <= np.array(vol.shape) - 1), axis=1)
        out = np.full(len(p), 10.0)
        if inside.any():
            out[inside] = ndimage.map_coordinates(vol, g[inside].T, order=1)
        return out
    return f


def point_eval_analytic(name):
    """returns f(p:(N,3)) -> signed distance of printed part `name`"""
    shellmap = {'Shell_Front': 'front', 'Shell_Rear': 'rear', 'Canopy': 'canopy', 'Rear_Hatch': 'hatch'}
    if name in shellmap:
        return lambda p: S.point_field(shellmap[name], p)
    if name.startswith('Wing_Strut'):
        s = 1 if name.endswith('L') else -1
        return lambda p: K.strut(p[:, 0], p[:, 1], p[:, 2], s, S.point_outer(p))
    part = [q for q in PARTS if q['name'] == name][0]
    return lambda p: part['fn'](p[:, 0], p[:, 1], p[:, 2], 0.1).astype(float)


def chunked(f, p, n=200000):
    return np.concatenate([f(p[i:i + n]) for i in range(0, len(p), n)]) if len(p) else np.zeros(0)


MATING = {(a, b) for a, b in [('Shell_Front', 'Shell_Rear'), ('Shell_Rear', 'Shell_Front'), ('Shell_Front', 'Canopy'), ('Canopy', 'Shell_Front'),
          ('Shell_Rear', 'Rear_Hatch'), ('Rear_Hatch', 'Shell_Rear'), ('Shell_Rear', 'Wing_Strut_L'), ('Wing_Strut_L', 'Shell_Rear'),
          ('Shell_Rear', 'Wing_Strut_R'), ('Wing_Strut_R', 'Shell_Rear'), ('Rear_Wing', 'Wing_Strut_L'), ('Wing_Strut_L', 'Rear_Wing'),
          ('Rear_Wing', 'Wing_Strut_R'), ('Wing_Strut_R', 'Rear_Wing'), ('Battery_Tray', 'Battery_Rail_L'), ('Battery_Tray', 'Battery_Rail_R'),
          ('Shell_Front', 'ShellMount_Nose'), ('ShellMount_Nose', 'Shell_Front'), ('Shell_Rear', 'ShellMount_RearL'), ('ShellMount_RearL', 'Shell_Rear'),
          ('Shell_Rear', 'ShellMount_RearR'), ('ShellMount_RearR', 'Shell_Rear')]}


def main():
    t0 = time.time()
    R = {}
    hw = build_hardware()
    fst = fasteners(); env = envelopes()
    parts = {q['name']: np.load(f'{PDM}/{q["name"]}.npz') for q in PARTS}
    # ------------------------------------------------ object point clouds
    objs = []
    groups = {}
    for it in hw:
        g = it.group
        groups.setdefault(g, []).append((it.V, it.F))
    for g, lst in groups.items():
        V = np.vstack([v for v, f in lst]); off = np.cumsum([0] + [len(v) for v, f in lst])
        F = np.vstack([f + off[i] for i, (v, f) in enumerate(lst)])
        objs.append(('HW:' + g, sample_surface(V, F, 1.5, 120000)))
    for (nm, V, F, col, grp) in fst:
        objs.append(('FST:' + nm, sample_surface(V, F, 3.0, 4000)))
    for nm, (V, F) in env:
        objs.append(('ENV:' + nm, sample_surface(V, F, 3.0, 20000)))
    for nm, z in parts.items():
        objs.append(('PART:' + nm, sample_surface(z['V'].astype(float), z['F'], 1.0, 80000)))
    print('sampled', len(objs), 'objects', round(time.time() - t0, 1), 's', flush=True)
    # ------------------------------------------------ interference / clearance matrix
    allowed = {  # (part, object prefix): reason   -- designed contacts
        'deck': 'bears on acrylic deck (designed contact)',
        'insert': 'heat-set insert melted into its own bore (designed)',
        'screw': 'fastener in its own clearance hole / thread engagement (designed)',
    }
    inter = []
    bbox = {nm: (pts.min(0) - 3, pts.max(0) + 3) for nm, pts in objs}
    for pname in parts:
        f = point_eval(pname)
        lo, hi = bbox['PART:' + pname]
        for oname, pts in objs:
            if oname == 'PART:' + pname:
                continue
            m = np.all((pts > lo) & (pts < hi), axis=1)
            if not m.any():
                continue
            d = chunked(f, pts[m])
            dmin = float(d.min())
            if dmin < 3.0:
                inter.append(dict(part=pname, other=oname, min_distance_mm=round(dmin, 3),
                                  n_inside=int((d < -0.05).sum()), n_pts=int(m.sum())))
        print('  checked', pname, round(time.time() - t0, 1), flush=True)

    def classify(r):
        o = r['other']; p = r['part']
        if r['min_distance_mm'] >= 0.05:
            return 'CLEAR'
        if o.startswith('HW:Deck') or o.startswith('HW:brass') or o.startswith('HW:M3_X_6'):
            return 'DESIGNED_CONTACT (seats on deck / standoff)' if r['min_distance_mm'] > -0.15 else 'INTERFERENCE'
        if o.startswith('FST:INS_') or o.startswith('FST:FST_') or o.startswith('FST:NUT_'):
            return 'DESIGNED (fastener/insert seated in this part)'
        if o.startswith('PART:') and r['min_distance_mm'] > -0.3 and (p, o[5:]) in MATING:
            return 'DESIGNED_CONTACT (mating faces / seated)'
        if o == 'HW:Switch_KCD11' and p == 'L298N_Switch_Carrier':
            return 'DESIGNED (KCD11 snap latches compress in 13.2x8.9 panel cutout)'
        if o in ('HW:L298N', 'HW:ESP32', 'HW:Holder18650', 'HW:TCRT5000_5ch') and r['min_distance_mm'] > -0.25:
            return 'DESIGNED_CONTACT (PCB/holder seated on bosses; solder pads)'
        return 'INTERFERENCE'
    for r in inter:
        r['status'] = classify(r)
    # true field-vs-field overlap for mating printed parts (removes mesh discretisation): max(fA,fB)<0 => solid overlap
    ff = []
    for a, b in (('Shell_Front', 'Shell_Rear'), ('Shell_Front', 'Canopy'), ('Shell_Rear', 'Rear_Hatch'), ('Shell_Rear', 'Wing_Strut_L'), ('Shell_Rear', 'Wing_Strut_R')):
        pa = dict(objs)['PART:' + b]
        fa, fb = point_eval(a), point_eval(b)
        # probe points: surface points of b jittered +-0.3 mm
        q = np.vstack([pa + rng.normal(0, 0.15, pa.shape) for _ in range(2)])
        va = chunked(fa, q); vb = chunked(fb, q)
        both = np.maximum(va, vb)
        ff.append(dict(a=a, b=b, min_max_field=round(float(both.min()), 3), n_overlap=int((both < -0.02).sum())))
    R['field_overlap_mating_parts'] = ff
    ffd = {(r['a'], r['b']): r['min_max_field'] for r in ff}
    for r in inter:
        key = (r['part'], r['other'][5:]) if r['other'].startswith('PART:') else None
        if r['status'] == 'INTERFERENCE' and key:
            fv = ffd.get(key, ffd.get((key[1], key[0])))
            if fv is not None and fv >= -0.1:
                r['status'] = f'DESIGNED_CONTACT (seated joint; field-level overlap {fv} mm = discretisation noise)'
    R['interferences'] = [r for r in inter if r['status'] == 'INTERFERENCE']
    R['pairwise'] = sorted(inter, key=lambda r: r['min_distance_mm'])
    # ------------------------------------------------ tyre rotation envelope (revolved max radius + 1 mm runout)
    tyres = [it for it in hw if 'tyre' in it.name.lower()]
    res = []
    for it in tyres:
        V = it.V
        c = np.array([np.round(V[:, 0].mean(), 2), 0, P['axle_z']])
        yv = V[:, 1]; r = np.hypot(V[:, 0] - (V[:, 0].min() + V[:, 0].max()) / 2, V[:, 2] - P['axle_z'])
        xc = (V[:, 0].min() + V[:, 0].max()) / 2
        bins = np.linspace(yv.min(), yv.max(), 41)
        idx = np.clip(np.digitize(yv, bins) - 1, 0, 39)
        rmax = np.array([r[idx == k].max() if (idx == k).any() else 0 for k in range(40)]) + 1.0   # +1 mm runout allowance
        th = np.linspace(0, 2 * np.pi, 360, endpoint=False)
        pts = []
        for k in range(40):
            yk = (bins[k] + bins[k + 1]) / 2
            pts.append(np.c_[xc + rmax[k] * np.cos(th), np.full_like(th, yk), P['axle_z'] + rmax[k] * np.sin(th)])
        pts = np.vstack(pts)
        best = None
        for pname in parts:
            lo, hi = bbox['PART:' + pname]
            m = np.all((pts > lo) & (pts < hi), axis=1)
            if not m.any():
                continue
            d = chunked(point_eval(pname), pts[m]).min()
            if best is None or d < best[1]:
                best = (pname, float(d))
        res.append(dict(tyre=it.name, centre_x=round(float(xc), 2), max_radius_mm=round(float(rmax.max() - 1), 2),
                        closest_part=best[0] if best else None, clearance_incl_1mm_runout=round(best[1], 2) if best else None))
    R['tyre_envelope'] = res
    # ------------------------------------------------ sensor sightlines (15 deg cone, 0..400 mm)
    def cone_check(origin_list, axis, half=np.radians(15), L=400.0, rad=8.0):
        axis = np.asarray(axis, float)
        a = np.array([0, 0, 1.0]) if abs(axis[2]) < 0.9 else np.array([1.0, 0, 0])
        u = np.cross(axis, a); u /= np.linalg.norm(u); v = np.cross(axis, u)
        pts = []
        for o in origin_list:
            for ang in np.linspace(0, half, 6):
                for phi in np.linspace(0, 2 * np.pi, 36, endpoint=False):
                    dvec = axis * np.cos(ang) + np.sin(ang) * (np.cos(phi) * u + np.sin(phi) * v)
                    for rr in (0, rad * 0.5, rad):
                        st = np.asarray(o) + rr * (np.cos(phi) * u + np.sin(phi) * v)
                        tt = np.linspace(0.3, L, 400)
                        pts.append(st + tt[:, None] * dvec)
        pts = np.vstack(pts)
        pts = pts[pts[:, 2] > 0.5]
        hits = {}
        for pname in parts:
            lo, hi = bbox['PART:' + pname]
            m = np.all((pts > lo) & (pts < hi), axis=1)
            if m.any():
                d = chunked(point_eval(pname), pts[m])
                if (d < 0).any():
                    hits[pname] = int((d < 0).sum())
        # decks
        dk = deck_sdf(pts[:, 0], pts[:, 1])
        indeck = (dk < 0) & (((pts[:, 2] > P['lower_deck_bot']) & (pts[:, 2] < P['lower_deck_top'])) | ((pts[:, 2] > P['upper_deck_bot']) & (pts[:, 2] < P['upper_deck_top'])))
        if indeck.any():
            hits['acrylic decks'] = int(indeck.sum())
        tyres_hit = 0
        for it in tyres:
            xc = (it.V[:, 0].min() + it.V[:, 0].max()) / 2
            ylo, yhi = it.V[:, 1].min(), it.V[:, 1].max()
            r = np.hypot(pts[:, 0] - xc, pts[:, 2] - P['axle_z'])
            tyres_hit += int(((r < P['tyre_d'] / 2) & (pts[:, 1] > ylo) & (pts[:, 1] < yhi)).sum())
        if tyres_hit:
            hits['tyres'] = tyres_hit
        return dict(points=len(pts), obstructed=hits)
    zc = P['front_us_center_z']; fx = P['front_us_back_x'] + 13.4
    R['sightline_front_15deg'] = cone_check([(fx, 12.5, zc), (fx, -12.5, zc)], (1, 0, 0))
    R['sightline_front_10deg'] = cone_check([(fx, 12.5, zc), (fx, -12.5, zc)], (1, 0, 0), np.radians(10))
    zl = P['left_us_board_bottom_z'] + 10; ly = P['left_us_face_y']
    R['sightline_left_15deg'] = cone_check([(12.5, ly, zl), (-12.5, ly, zl)], (0, 1, 0))
    R['sightline_left_10deg'] = cone_check([(12.5, ly, zl), (-12.5, ly, zl)], (0, 1, 0), np.radians(10))
    # TCRT downward optical paths: 5 vertical columns (Ø4) from sensor face to floor
    tcrt = [it for it in hw if it.name == 'TCRT5000_5ch'][0]
    sxe = P['tcrt_slot_x'] - 4.0 + P['tcrt_board'][1] - 5.2
    col = []
    for yv in (-44.7, -24.6, 0.0, 24.6, 44.7):
        for ang in np.linspace(0, 2 * np.pi, 12, endpoint=False):
            for rr in (0, 1, 2):
                col.append(np.c_[np.full(20, sxe + rr * np.cos(ang)), np.full(20, yv + rr * np.sin(ang)), np.linspace(0.05, P['tcrt_sensor_face_z'] - 0.05, 20)])
    col = np.vstack(col)
    blk = {}
    for oname, pts_ in objs:
        if oname.startswith('HW:TCRT'):
            continue
    for pname in parts:
        d = chunked(point_eval(pname), col)
        if (d < 0).any():
            blk[pname] = int((d < 0).sum())
    R['tcrt_down_paths'] = dict(columns=5, sensor_face_height_mm=P['tcrt_sensor_face_z'], obstructed=blk,
                                spacer_length_mm=TCRT_SPACER_L)
    # ------------------------------------------------ battery removal sweep (hatch off), tray+holder+cells move -X
    mov = [o for o in objs if o[0] in ('PART:Battery_Tray', 'HW:Holder18650', 'HW:Cell18650_A', 'HW:Cell18650_B') or o[0].startswith('FST:FST_Tray') or o[0].startswith('FST:NUT_Tray')]
    mp = np.vstack([o[1] for o in mov])
    static = ['Shell_Front', 'Shell_Rear', 'Battery_Rail_L', 'Battery_Rail_R', 'L298N_Switch_Carrier', 'ShellMount_RearL', 'ShellMount_RearR']
    worst = {}
    for dx in np.arange(0, 61, 2.0):
        q = mp - np.array([dx, 0, 0])
        for pname in static:
            lo, hi = bbox['PART:' + pname]
            m = np.all((q > lo) & (q < hi), axis=1)
            if m.any():
                d = float(chunked(point_eval(pname), q[m]).min())
                if pname not in worst or d < worst[pname][1]:
                    worst[pname] = (float(dx), round(d, 3))
    # decks: moving points vs plates (outline+thickness)
    dmin_deck = 99
    for dx in np.arange(0, 61, 2.0):
        q = mp - np.array([dx, 0, 0])
        dk = deck_sdf(q[:, 0], q[:, 1])
        inside = (dk < -0.05) & (((q[:, 2] > P['lower_deck_bot'] + 0.05) & (q[:, 2] < P['lower_deck_top'] - 0.05)) | ((q[:, 2] > P['upper_deck_bot'] + 0.05) & (q[:, 2] < P['upper_deck_top'] - 0.05)))
        dmin_deck = min(dmin_deck, int(inside.sum()))
    R['battery_removal_sweep'] = dict(travel_mm=60, min_distance_to_static_parts=worst, points_inside_decks_any_step=dmin_deck,
                                      note='tray hook sits behind deck edge; tray slides rearward through the hatch opening')
    # ------------------------------------------------ shell lift-off sweep (shell+canopy+hatch+wing+struts move +Z)
    shell_parts = ['Shell_Front', 'Shell_Rear', 'Canopy', 'Rear_Hatch', 'Rear_Wing', 'Wing_Strut_L', 'Wing_Strut_R']
    stat_pts = np.vstack([pts for nm, pts in objs if not (nm.startswith('PART:') and nm[5:] in shell_parts) and not nm.startswith('FST:FST_Seam')
                          and not nm.startswith('FST:INS_Seam') and not nm.startswith('FST:FST_Canopy') and not nm.startswith('FST:INS_Canopy')
                          and not nm.startswith('FST:FST_Hatch') and not nm.startswith('FST:INS_Hatch') and not nm.startswith('FST:FST_Strut')
                          and not nm.startswith('FST:INS_Strut') and not nm.startswith('FST:FST_Wing') and not nm.startswith('FST:INS_Wing')
                          and not nm.startswith('FST:FST_ShellMount') and nm != 'ENV:ENV_ESP32_USB_Plug'])
    lift = {}
    for dz in np.arange(0, 121, 2.0):
        for pname in shell_parts:
            lo, hi = bbox['PART:' + pname]
            q = stat_pts - np.array([0, 0, dz])
            m = np.all((q > lo) & (q < hi), axis=1)
            if m.any():
                d = float(chunked(point_eval(pname), q[m]).min())
                if pname not in lift or d < lift[pname][1]:
                    lift[pname] = (float(dz), round(d, 3))
    R['shell_liftoff_sweep'] = dict(travel_mm=120, worst_distance_per_part=lift,
                                    note='static set = chassis, drivetrain, electronics, sensors, brackets, chassis fasteners, envelopes '
                                         '(USB plug envelope excluded: unplug USB before lifting the shell)')
    # ------------------------------------------------ wall thickness verification (shell parts, true distance by KD-tree)
    from scipy.spatial import cKDTree
    wt = {}
    for pname in ['Shell_Front', 'Shell_Rear']:
        z = np.load(f'{PD}/{pname}.npz'); V = z['V'].astype(float); F = z['F']      # full-resolution generator mesh
        cen = V[F].mean(1)
        sel = rng.choice(len(F), min(len(F), 60000), replace=False)
        do = S.point_outer(cen[sel])
        outer = sel[np.abs(do) < 0.08]
        inner = sel[np.abs(do + P['wall']) < 0.08]
        Fi = F[inner]
        a_ = V[Fi[:, 1]] - V[Fi[:, 0]]; b_ = V[Fi[:, 2]] - V[Fi[:, 0]]
        ar = 0.5 * np.linalg.norm(np.cross(a_, b_), axis=1)
        allin = F[np.abs(S.point_outer(cen) + P['wall']) < 0.08]
        tree = cKDTree(np.vstack([V[allin].reshape(-1, 3), V[allin].mean(1)]))
        po = cen[outer]
        dd, _ = tree.query(po)
        thin = po[dd < 1.5]
        import collections
        loc = collections.Counter([tuple(np.round(t / 10) * 10) for t in thin]).most_common(8)
        wt[pname + '_thin_locations_10mm_bins'] = [[list(map(float, k)), v] for k, v in loc]
        wt[pname] = dict(samples=int(len(po)), frac_below_1p5=round(float((dd < 1.5).mean()), 4), p01=round(float(np.percentile(dd, 1)), 3), p50=round(float(np.median(dd)), 3),
                         p99=round(float(np.percentile(dd, 99)), 3), min=round(float(dd.min()), 3), target=P['wall'])
    R['wall_thickness'] = wt
    # ------------------------------------------------ print fit + overhang
    pf = {}
    for q in PARTS + KIT:
        z = np.load(f'{PDM}/{q["name"]}.npz'); V = z['V'].astype(float); F = z['F']
        Vp = V @ q['rot'].T
        ext = np.ptp(Vp, 0)
        n = np.cross(Vp[F[:, 1]] - Vp[F[:, 0]], Vp[F[:, 2]] - Vp[F[:, 0]])
        area = 0.5 * np.linalg.norm(n, axis=1); nn = n / np.maximum(2 * area[:, None], 1e-12)
        zmin = Vp[:, 2].min()
        cz = Vp[F].mean(1)[:, 2]
        over = (nn[:, 2] < -np.cos(np.radians(45))) & (cz > zmin + 0.3)
        bed = (nn[:, 2] < -0.99) & (cz < zmin + 0.05)
        pf[q['name']] = dict(extent_xyz_mm=[round(float(e), 1) for e in ext], fits_256=bool(ext[0] <= 246 and ext[1] <= 246 and ext[2] <= 250),
                             overhang_area_mm2=round(float(area[over].sum()), 0), bed_contact_mm2=round(float(area[bed].sum()), 0),
                             volume_cm3=round(float(np.einsum('ij,ij->i', V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6000), 2))
    R['print_fit'] = pf
    R['runtime_s'] = round(time.time() - t0, 1)
    os.makedirs('out', exist_ok=True)
    json.dump(R, open('out/validation.json', 'w'), indent=1, default=float)
    print('INTERFERENCES:', len(R['interferences']))
    for r in R['interferences'][:40]:
        print('  ', r)
    print('tyres', R['tyre_envelope'])
    for k in ('sightline_front_15deg', 'sightline_front_10deg', 'sightline_left_15deg', 'sightline_left_10deg', 'tcrt_down_paths'):
        print(k, R[k])
    print('field overlap', R['field_overlap_mating_parts'])
    print('battery', R['battery_removal_sweep'])
    print('lift', R['shell_liftoff_sweep'])
    print('wall', R['wall_thickness'])
    for k, v in pf.items():
        print(k, v)


if __name__ == '__main__':
    main()
