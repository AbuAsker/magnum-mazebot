"""Writes all deliverable files into OUT and re-opens them for verification."""
import os, sys, json, time, shutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from params import P
from parts import PARTS, KIT
from assembly import components, SHELL_PARTS, load_part, PRINT_COL
from export import write_stl, read_stl, print_pose, write_3mf, read_3mf, pack_plate, write_glb, read_glb, StepWriter
from mesher import check
import steplib

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True); os.makedirs(os.path.join(OUT, '07_Validation'), exist_ok=True)
t0 = time.time()
R = {}
ALL = {q['name']: q for q in PARTS + KIT}

# ------------------------------------------------------------------ STL (print orientation) + positioned copies
d_stl = os.path.join(OUT, '03_STL_print_ready'); os.makedirs(d_stl, exist_ok=True)
d_pos = os.path.join(OUT, '03_STL_print_ready', 'positioned_in_robot_frame'); os.makedirs(d_pos, exist_ok=True)
posed = {}
stl_rep = {}
for name, q in ALL.items():
    V, F = load_part(name)
    Vp = print_pose(V, q['rot'])
    posed[name] = (Vp, F)
    fn = os.path.join(d_stl, f'{name}.stl'); write_stl(fn, Vp, F, name)
    if q['kind'] != 'kit':
        write_stl(os.path.join(d_pos, f'{name}_robotframe.stl'), V, F, name + ' robot frame')
    Vr, Fr, hdr = read_stl(fn)
    c = check(Vr, Fr)
    stl_rep[name] = dict(file=os.path.relpath(fn, OUT), triangles=c['faces'], boundary_edges=c['boundary_edges'],
                         nonmanifold_edges=c['nonmanifold_edges'], inconsistent_orientation_edges=c['inconsistent_orientation_edges'],
                         degenerate_faces=c['degenerate_faces'], shells=c['shells'], volume_cm3=round(c['volume_mm3'] / 1000, 3),
                         extent_mm=[round(float(e), 2) for e in np.ptp(Vr, 0)], z_min=round(float(Vr[:, 2].min()), 4),
                         fits_P1_256=bool(np.all(np.ptp(Vr, 0)[:2] <= 246) and np.ptp(Vr, 0)[2] <= 250),
                         material=q['mat'], print_colour=q['col'])
R['stl_reopen'] = stl_rep
print('STL done', round(time.time() - t0), flush=True)

# ------------------------------------------------------------------ 3MF print plates
PLATES = [('Plate0_FitTest_print_first', ['FitTest_Coupon_A', 'FitTest_Coupon_B', 'TCRT_Spacer_Kit']),
          ('Plate1_White_Shell_Front', ['Shell_Front']),
          ('Plate2_White_Shell_Rear', ['Shell_Rear']),
          ('Plate3_Black_Canopy_Hatch_Struts', ['Canopy', 'Rear_Hatch', 'Wing_Strut_L', 'Wing_Strut_R']),
          ('Plate4_Blue_Rear_Wing', ['Rear_Wing']),
          ('Plate5_Any_Brackets_A', ['L298N_Switch_Carrier', 'Battery_Tray', 'FrontUS_Bracket', 'ESP32_Cradle', 'LeftUS_Bracket']),
          ('Plate6_Any_Brackets_B', ['ShellMount_RearL', 'ShellMount_RearR', 'ShellMount_Nose', 'Battery_Rail_L', 'Battery_Rail_R', 'TCRT_Spacer_L', 'TCRT_Spacer_R'])]
d_3mf = os.path.join(OUT, '04_3MF_print_plates'); os.makedirs(d_3mf, exist_ok=True)
mf = {}
for pname, names in PLATES:
    items = []
    for n in names:
        Vp, F = posed[n]
        items.append((n, Vp - np.array([0, 0, 0])))
    place = dict(pack_plate(items))
    objs = [(n, posed[n][0] + place[n], posed[n][1], PRINT_COL[ALL[n]['col']]) for n in names]
    fn = os.path.join(d_3mf, pname + '.3mf'); write_3mf(fn, objs, pname)
    ro, unit = read_3mf(fn)
    allv = np.vstack([v for _, v, _ in ro])
    mf[pname] = dict(file=os.path.relpath(fn, OUT), unit=unit, objects=[n for n, _, _ in ro], plate_extent_mm=[round(float(v), 1) for v in allv.max(0)],
                     plate_min_mm=[round(float(v), 1) for v in allv.min(0)], within_256=bool(np.all(allv.max(0)[:2] <= 256) and np.all(allv.min(0) >= -1e-6)))
R['3mf_reopen'] = mf
print('3MF done', round(time.time() - t0), flush=True)

# ------------------------------------------------------------------ GLB (coloured)
comps = components(include_env=True, painted=True, paint_mode='vertex')          # GLB (vertex-coloured, subdivided shells)
plain_comps = components(include_env=True, painted=False)                   # STEP: delivered meshes only
d_glb = os.path.join(OUT, '05_GLB_coloured_viewer'); os.makedirs(d_glb, exist_ok=True)
robot = [c for c in comps if c['kind'] != 'envelope']
write_glb(os.path.join(d_glb, 'MazeBot_Robot_Assembly_painted.glb'), comps, 'MazeBot complete robot (painted) - ENV_* nodes = reserved wiring space, hide if not needed')
shell_only = [c for c in comps if c['name'] in SHELL_PARTS or (c['kind'] == 'fastener' and c['group'] == 'shell')]
write_glb(os.path.join(d_glb, 'MazeBot_Shell_Assembly_painted.glb'), shell_only, 'MazeBot shell-only assembly')
plain = [c for c in plain_comps if c['name'] in SHELL_PARTS or (c['kind'] == 'fastener' and c['group'] == 'shell')]
write_glb(os.path.join(d_glb, 'MazeBot_Shell_Assembly_plain_printable.glb'), plain, 'MazeBot shell (plain printable geometry)')
gr = {}
for f in os.listdir(d_glb):
    js, binb = read_glb(os.path.join(d_glb, f))
    gr[f] = dict(nodes=len(js['nodes']) - 1, meshes=len(js['meshes']), bytes=os.path.getsize(os.path.join(d_glb, f)))
R['glb_reopen'] = gr
print('GLB done', round(time.time() - t0), flush=True)

# ------------------------------------------------------------------ STEP AP242 assemblies
d_step = os.path.join(OUT, '02_STEP_assemblies'); os.makedirs(d_step, exist_ok=True)


def step_assembly(fname, title, sel_hw, sel_parts, sel_fst, sel_env):
    W = StepWriter(title)
    top = W.product(title, W.context(1.0))
    groups = {}
    for c in sel_hw:
        if c['src'] is not None:
            leaf = W.brep_leaf(c['src'], c['solid'], c['unit_scale'] * (c['extra_scale'] if c['extra_scale'] != 1 else 1.0),
                               f"{c['src'].rsplit('.', 1)[0]}#{c['solid']}", c['color'])
            T = c['T'].copy()
            if c['extra_scale'] != 1:
                T[:3, :3] = T[:3, :3] / c['extra_scale']          # scale moved into the unit (conversion-based length unit)
        else:
            leaf = W.tessellated_leaf(c['name'] + '_PROVISIONAL', c['V'], c['F'], c['color'])
            T = np.eye(4)
        g = c['group']
        if g not in groups:
            groups[g] = W.product(g, W.context(1.0)); W.link(top, groups[g], np.eye(4), g)
        W.link(groups[g], leaf, T, c['name'])
    for nm, label in ((sel_parts, 'PRINTED'), (sel_fst, 'FASTENERS'), (sel_env, 'ENVELOPES_reserved_space')):
        if not nm:
            continue
        grp = W.product(label, W.context(1.0)); W.link(top, grp, np.eye(4), label)
        for c in nm:
            col = c.get('color', (0.8, 0.8, 0.8))
            if 'C' in c:
                col = (0.92, 0.92, 0.94)
            leaf = W.tessellated_leaf(c['name'], c['V'], c['F'], col)
            W.link(grp, leaf, np.eye(4), c['name'])
    path = os.path.join(d_step, fname)
    W.write(path, title + ' | robot frame X fwd Y left Z up, mm | hardware = original supplier B-rep; printed parts = tessellated')
    return path


hw = [c for c in plain_comps if c['kind'] == 'hardware']
pr = [c for c in plain_comps if c['kind'] == 'printed']
fs = [c for c in plain_comps if c['kind'] == 'fastener']
ev = [c for c in plain_comps if c['kind'] == 'envelope']
paths = {}
paths['robot'] = step_assembly('MazeBot_Robot_Assembly.step', 'MazeBot_Robot_Assembly', hw, pr, fs, ev)
paths['shell'] = step_assembly('MazeBot_Shell_Assembly.step', 'MazeBot_Shell_Assembly', [],
                               [c for c in pr if c['name'] in SHELL_PARTS], [c for c in fs if c['group'] == 'shell'], [])
decks = [c for c in hw if c['group'].startswith('Deck_')]
paths['brackets'] = step_assembly('MazeBot_Chassis_Brackets_Assembly.step', 'MazeBot_Chassis_Brackets_Assembly', decks,
                                  [c for c in pr if c['name'] not in SHELL_PARTS], [c for c in fs if c['group'] != 'shell'], [])
print('STEP written', round(time.time() - t0), flush=True)

# reopen STEP with independent parser: structure + positions
sr = {}
for k, pth in paths.items():
    sf = steplib.StepFile(pth)
    fl = sf.flatten()
    names = [f['path'].split('/')[-1] for f in fl]
    tess = sf.ids('TESSELLATED_SOLID'); breps = sf.ids('MANIFOLD_SOLID_BREP') + sf.ids('BREP_WITH_VOIDS')
    sr[k] = dict(file=os.path.relpath(pth, OUT), bytes=os.path.getsize(pth), products=len(sf.ids('PRODUCT')),
                 nauo=len(sf.ids('NEXT_ASSEMBLY_USAGE_OCCURRENCE')), brep_solids_resolved=len(fl), tessellated_solids=len(tess),
                 brep_solid_entities=len(breps))
    # verify positions of B-rep leaves: tessellate a sample and compare with source-derived meshes
    if fl:
        from tessellate import Tess
        ts = Tess(sf); errs = []
        hwmap = {}
        for c in hw:
            hwmap.setdefault(c['group'], []).append(c)
        checked = 0
        for item in fl:
            g = item['path'].split('/')[1] if item['path'].count('/') >= 1 else None
            if g not in hwmap:
                continue
            V, F, nfail = ts.tess_solid(item['solid'], 1.0 / item['scale'])
            if not len(V):
                continue
            Vw = V @ item['T'][:3, :3].T + item['T'][:3, 3]
            ref = np.vstack([c['V'] for c in hwmap[g]])
            errs.append(float(np.abs(np.r_[Vw.min(0) - ref.min(0)]).max()) if len(hwmap[g]) == 1 else 0.0)
            checked += 1
        sr[k]['brep_leaves_tessellated_on_reopen'] = checked
        sr[k]['max_bbox_min_corner_error_single_solid_groups_mm'] = round(max(errs), 4) if errs else None
    # tessellated parts: compare bbox to delivered meshes
    if tess:
        mism = []
        lut = {c['name']: c for c in pr + fs + ev}
        for tid in tess:
            nm = sf.get(tid)[1][0]
            if nm in lut:
                cl = sf.get(sf.get(sf.get(tid)[1][1][0])[1][1])[1]
                pts = np.array(cl[2], float)
                mism.append(float(np.abs(pts.min(0) - lut[nm]['V'].min(0)).max()))
        sr[k]['tessellated_parts_bbox_error_mm_max'] = round(max(mism), 4) if mism else None
R['step_reopen'] = sr
print('STEP reopened', round(time.time() - t0), flush=True)
json.dump(R, open(os.path.join(OUT, '07_Validation', 'export_reopen_checks.json'), 'w'), indent=1, default=float)
print(json.dumps({k: v for k, v in R.items() if k != 'stl_reopen'}, indent=1, default=float)[:4000])
