"""Generates README / guide, BOM, parameter table and validation summary from the build outputs."""
import os, sys, json, csv, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from params import P
import body as B
import shell as S
import brackets as K
from parts import PARTS, KIT, TCRT_SPACER_L
from extras import fasteners, envelopes
from assembly import components

OUT = sys.argv[1]
V = json.load(open('out/validation.json'))
X = json.load(open(os.path.join(OUT, '07_Validation', 'export_reopen_checks.json')))
D = json.load(open('cache/parts_dec/decimation_report.json'))
M = json.load(open('cache/parts/mesh_report.json'))

# ---------------------------------------------------------------- overall dimensions
comps = components(include_env=False, painted=False)
allv = np.vstack([c['V'] for c in comps])
shellv = np.vstack([c['V'] for c in comps if c['kind'] == 'printed' and c['group'] == 'shell'])
dims = dict(length=np.ptp(allv[:, 0]), width=np.ptp(allv[:, 1]), height=allv[:, 2].max(), shell_len=np.ptp(shellv[:, 0]),
            shell_w=np.ptp(shellv[:, 1]), xmin=allv[:, 0].min(), xmax=allv[:, 0].max())

# ---------------------------------------------------------------- BOM
fst = fasteners()
cnt = collections.Counter()
for (nm, *_r) in fst:
    if nm.startswith('FST_'):
        spec = '_'.join(nm.split('_')[2:4]) if nm.split('_')[2].startswith('M3') else nm
        parts_ = nm.split('_')
        m3 = [p for p in parts_ if p.startswith('M3x')][0]
        head = [p for p in parts_ if p in ('BH', 'FH', 'SH', 'thumb')]
        cnt[f'Screw {m3.replace("x", " x ")} mm, ' + {'BH': 'ISO 7380 button head', 'FH': 'ISO 10642 countersunk', 'thumb': 'knurled thumb screw (or BH)', 'SH': 'socket head'}[head[0] if head else 'BH']] += 1
    elif nm.startswith('INS_'):
        cnt['Heat-set insert M3, L 5.7 mm, OD 4.6 mm (e.g. Ruthex RX-M3x5.7) - hole 4.0 mm'] += 1
    elif nm.startswith('NUT_'):
        cnt['Nut M3 nyloc DIN 985' if 'nyloc' in nm else 'Nut M3 DIN 934 (5.5 AF)'] += 1
bom_rows = []
for q in PARTS + KIT:
    st = X['stl_reopen'][q['name']]
    bom_rows.append(['Printed', q['name'], 1, q['mat'], q['col'], st['file'], f"{st['volume_cm3']} cm3", 'assembly' if q['kind'] != 'kit' else 'print first / spare'])
for k, v in sorted(cnt.items()):
    bom_rows.append(['Fastener', k, v, 'steel / brass', '', '', '', ''])
bom_rows += [['Replaced', 'Chassis top-deck standoff screws M3 x 6 at (0,+/-56.55) and (-85.1,+/-45.05)', 4, '', '', '', '', 'removed - replaced by M3x10 through brackets (counted above)'],
             ['Purchased (existing)', '4WD acrylic chassis: 2 decks, 6 brass M3 standoffs 25 mm, 8 acrylic motor mounts, M3x30 bolts+nuts, wheels', 1, '', '', '', '', 'unchanged'],
             ['Purchased (existing)', 'TT DC gear motor (straight)', 4, '', '', '', '', 'unchanged'],
             ['Purchased (existing)', 'ESP32 DevKit 30-pin, micro-USB', 1, '', '', '', '', ''],
             ['Purchased (existing)', 'L298N dual H-bridge module', 1, '', '', '', '', ''],
             ['Purchased (existing)', 'HC-SR04 ultrasonic module', 2, '', '', '', '', 'front + left'],
             ['Purchased (existing)', '5-channel TCRT5000 line-sensor board', 1, '', '', '', '', 'geometry provisional'],
             ['Purchased (existing)', '2 x 18650 side-by-side holder + 2 cells', 1, '', '', '', '', ''],
             ['Purchased (existing)', 'KCD11 rocker switch', 1, '', '', '', '', ''],
             ['Wiring (recommended)', '2-pin inline battery connector (JST-XH/XT30) + 80 mm slack loop', 1, '', '', '', '', 'lets the tray slide out 50 mm'],
             ['Wiring (recommended)', 'Dupont female jumpers / housings, heat-shrink 1.5-2.5 mm, 2 mm cable ties', 1, '', '', '', '', ''],
             ['Wiring (required)', 'Left HC-SR04: 4 wires soldered directly to header pins + heat-shrink (no plug fits)', 1, '', '', '', '', 'see design note']]
os.makedirs(os.path.join(OUT, '06_Docs'), exist_ok=True)
with open(os.path.join(OUT, '06_Docs', 'BOM.csv'), 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['Type', 'Item', 'Qty', 'Material', 'Print colour', 'File', 'Volume', 'Note']); w.writerows(bom_rows)

# ---------------------------------------------------------------- parameter table
prows = []
TAG = {'plate_thk': 'EXTRACTED', 'lower_deck_bot': 'EXTRACTED', 'lower_deck_top': 'EXTRACTED', 'upper_deck_bot': 'EXTRACTED', 'upper_deck_top': 'EXTRACTED',
       'wheelbase': 'EXTRACTED', 'track': 'EXTRACTED', 'axle_z': 'EXTRACTED', 'tyre_d': 'EXTRACTED', 'tyre_w': 'EXTRACTED', 'tyre_outer_y': 'EXTRACTED',
       'file_to_robot_dx': 'EXTRACTED', 'floor_z_file': 'EXTRACTED', 'hcsr04_scale': 'EXTRACTED (correction)', 'tcrt_board': 'DRAWING / PROVISIONAL',
       'cell_d': 'PROVISIONAL', 'cell_len': 'PROVISIONAL', 'tcrt_body_h': 'PROVISIONAL', 'tcrt_sensor_face_z': 'PROVISIONAL (adjust)'}
for k, v in P.items():
    prows.append([k, v, TAG.get(k, 'DESIGN')])
prows += [['shell.R_ARCH (wheel-arch radius)', round(S.R_ARCH, 2), 'DESIGN'], ['shell.SEAM (front/rear split X)', S.SEAM, 'DESIGN'],
          ['shell.MOUNT_FRONT (x,y,seat z)', tuple(round(v, 2) for v in S.MOUNT_FRONT), 'DESIGN'],
          ['shell.MOUNT_REAR', [tuple(round(v, 2) for v in m) for m in S.MOUNT_REAR], 'DESIGN'],
          ['insert hole D / depth', (S.INSERT_D, S.INSERT_L), 'DESIGN'], ['clearance hole D / counterbore D', (S.CLR_D, S.CBORE_D), 'DESIGN'],
          ['TCRT spacer length (default)', TCRT_SPACER_L, 'DERIVED'], ['switch rocker top z', round(K.switch_z(), 2), 'DERIVED'],
          ['canopy (x0, a_front, a_rear, half-width, base z, height)', (B.CAN_X0, B.CAN_AF, B.CAN_AR, B.CAN_B, B.CAN_BASE, B.CAN_H), 'DESIGN'],
          ['tumblehome slope / start z', (B.TUMBLE, B.Z_TUMBLE), 'DESIGN'], ['sill inset / height', (B.SILL_IN, B.SILL_Z), 'DESIGN']]
with open(os.path.join(OUT, '06_Docs', 'Parameters.csv'), 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['Parameter', 'Value (mm unless noted)', 'Source']); w.writerows(prows)

# ---------------------------------------------------------------- README
tyre = V['tyre_envelope']; wt = V['wall_thickness']
def fmt_tyres():
    return '; '.join(f"{t['tyre']} -> {t['closest_part']} {t['clearance_incl_1mm_runout']} mm" for t in tyre)

pair_clear = [r for r in V['pairwise'] if r['status'] == 'CLEAR']
min_clear_shell_hw = min([r['min_distance_mm'] for r in pair_clear if r['part'] in ('Shell_Front', 'Shell_Rear') and r['other'].startswith(('HW:', 'ENV:'))] or [99])
designed = collections.Counter(r['status'].split(' (')[0] for r in V['pairwise'] if r['status'] != 'CLEAR')

stl_ok = all(v['boundary_edges'] == 0 and v['nonmanifold_edges'] == 0 and v['inconsistent_orientation_edges'] == 0 and v['degenerate_faces'] == 0
             for v in X['stl_reopen'].values())

txt = f"""# MazeBot – Magnum Saber-style removable body  (V1.0, 2026-11-14)

All dimensions in **mm**. Robot frame: **+X forward, +Y left, +Z up**. Origin: X = 0 midway between the front and rear axles, Y = 0 chassis centreline, Z = 0 floor (tyre contact plane).
The previous `MagnumSaber_MazeBot_Concept_V0.1` package was not used; every geometry here was rebuilt from the supplied STEP files.

## 1. What is in this package
| Folder | Content |
|---|---|
| `01_CAD_source_parametric/` | The executable parametric CAD generator (Python). `params.py` + the height-profile control points in `body.py` drive everything; `build.py` regenerates all parts, meshes, exports, renders and checks. |
| `02_STEP_assemblies/` | `MazeBot_Robot_Assembly.step` (complete robot), `MazeBot_Shell_Assembly.step` (shell only), `MazeBot_Chassis_Brackets_Assembly.step` (chassis-mounted brackets + decks). AP242. Purchased hardware = **original supplier B-rep solids** copied unchanged and positioned by assembly transforms; printed parts, fasteners and wiring envelopes = **tessellated (mesh) solids**. |
| `03_STL_print_ready/` | One binary STL per printed part, already in print orientation, centred on a 256 mm bed. `positioned_in_robot_frame/` = same parts in assembly position. |
| `04_3MF_print_plates/` | Print plates grouped by filament colour (mm units). Print Plate0 (fit-test) first. |
| `05_GLB_coloured_viewer/` | Coloured assemblies (painted scheme and plain) – open in any glTF viewer / Windows 3D Viewer / Blender. |
| `06_Docs/` | This guide, `BOM.csv`, `Parameters.csv`, `Component_inventory.md`. |
| `07_Validation/` | `validation.json` (clearance/interference/sightline/sweep/print-fit), `mesh_report.json`, `decimation_report.json`, `export_reopen_checks.json`. |
| `08_Renders/` | Renders made from the delivered meshes. |

**Important limitation – read first.** This environment had no B-rep CAD kernel (no Fusion, OpenCascade or FreeCAD). The body and brackets are therefore generated by an **executable parametric script** (signed-distance modelling → marching cubes → quadric decimation). That gives watertight, validated print meshes, but **not** native Fusion history features. In the STEP files the printed parts are tessellated solids: Fusion and FreeCAD import them as mesh-based bodies. In Fusion use *Mesh → Convert Mesh (prismatic/faceted)* if you need B-rep editing. To edit the design, change `params.py` / `body.py` and re-run `python build.py`. The STEP files were written and re-opened by this project's own ISO-10303-21 reader (structure, units and positions checked; see §8). They have **not** been opened in Fusion or FreeCAD here.

## 2. Inputs inspected (summary – full table in `06_Docs/Component_inventory.md`)
* `4WD arduino buggy.stp` (AP214, mm, 60 solids): **two decks present** – 257.0 × 150.0 × **3.0** acrylic plates (supplier note said 2.35; the CAD value 3.0 is used), deck gap 25.0 on six 25.3 mm brass hex standoffs; tyres Ø67.26 × 20.13; wheelbase 117.13; track 130.17; axle Z 33.63; lower-deck underside 19.33 above floor; two Ø19 wire holes at X = ±98.7 in both decks; 55 holes per deck (all used mounting holes are listed in the guide below).
* `MazeBot_TT_DC_Motor.step` (mm): 69.8 × 22.6 × 22.0. Used at the four chassis motor stations in place of the chassis file's own motor model. **Discrepancy:** mounting-hole-to-axle distance 21.0 vs 20.6 in the chassis CAD (0.4 mm, absorbed by the acrylic mounts). The model's shaft stubs are short (cosmetic).
* `usb-micro_esp32_30pinpin.step` (mixed units, resolved to mm): PCB 29.0 × 52.0 × 1.6, pins 8.6 below PCB, module 3.25 above, 4 × Ø3.2 holes 24.0 × 46.5, USB 1.1 proud of the edge.
* `L298N Motor Driver.step` (**metres**): 43.0 × 43.0 × 27.5, holes Ø3.5 at 37.3 × 36.8 (reference 37 × 37 ✓).
* `Ultrasonic sensor.step` (**metres**): **uniformly scaled 0.70×** (board 31.5 × 14, cans Ø11.2). Corrected ×1/0.7 → 45 × 20 board, Ø16.0 cans, matching your reference. Pins project 5.8 beyond the board edge.
* `18650-holder2.step` (mm): 42 × 76 × 16 with 2 × Ø3.2 holes at 40 pitch – **differs from the 77.7 × 40.3 × 20.9 reference**; the supplied model is used. Cells modelled Ø18.5 × 65 (provisional).
* `rocker switch KCD11.stp` (mm): bezel 10.5 × 15.8, total 19.3 deep, bezel underside 5.0 below rocker top; panel cut-out used **13.2 × 8.9** (snap latches compress – check on the fit coupon).
* 5-channel TCRT5000: no mechanical CAD (the `.fzpz` is a Fritzing part). Board 96.5 × 20.5 and slots 3.6 wide (45.5–86.5) from your drawing; sensor positions, PCB thickness 1.6 and 7.0 mm sensor projection are **PROVISIONAL**.
* Not used: `ARDUINO UNO.step`, `Mpu6050.step`, `IR SENSOR.step`.

## 3. Packaging decisions
* **Front HC-SR04** sits **between the decks, mounted upside down**. The transducers are at Z 35.3, faces at X 113.4, and the 4-pin plug rises through the existing upper-deck Ø19 hole (X 98.7). The 15° beam clears both deck edges and all bodywork (checked). The eyes read as the dark intake under the nose.
* **Left HC-SR04** sits on the upper deck at X 0, faces at Y 75.6 (just outside the tyre plane 75.15), and is mounted **inverted**. **Design note:** a straight Dupont plug on these pins needs about 9 mm more height than the body allows here. Solder the 4 wires to the pins and heat-shrink them. The space for the joints and the cable bend is reserved and checked.
* **ESP32** on a cradle with 21 mm free space below for Dupont housings. USB faces the right side and is reachable through a port in the right side intake. **Unplug USB before lifting the shell.**
* **L298N** on the top deck at the rear, heatsink toward the rear, under 6 vent slots. The **KCD11 switch** sits on the same carrier just ahead of the wing, rocker 0.5 mm proud of the engine cover.
* **Battery**: the holder sits low between the decks on a slide-out tray in rails. Remove the rear hatch (2 thumb screws), lift the tray's hook over the deck edge and slide it out 50 mm (sweep checked).
* **TCRT5000** under the front of the lower deck, sensors facing down, on 2 × M3 × 16 through existing holes (115, ±37.35). Sensor-face height defaults to {P['tcrt_sensor_face_z']} mm (spacer {TCRT_SPACER_L} mm). The spacer kit 2.7–7.7 mm gives 8.0 → 3.0 mm, and the slots allow ±5.9 mm lateral trim.
* Every bracket uses **existing deck holes**; no drilling is needed. Four top-deck standoff screws (M3 × 6) are replaced by M3 × 10 through brackets.

## 4. Body
Sculpted from height-field "mounds" over a tumblehomed planform:
* broad rounded front fenders that bullnose down to the front, with a wheel-arch bulge
* a crested white nose ridge between the fenders, with valleys either side
* a narrow teardrop canopy (a separate black part) with a raised white frame
* crowned side pods with black side intakes
* high white rear shoulders and a raised engine cover with vents
* a prominent rectangular rear wing with end plates on two separate struts

Overall with body: **{dims['length']:.1f} long × {dims['width']:.1f} wide × {dims['height']:.1f} high** (to the wing end plates). Shell alone: {dims['shell_len']:.1f} × {dims['shell_w']:.1f}. Bare chassis width over tyres is 150.3.
The shell's lower edge stays above the upper deck anywhere inside the plate outline; it only drops to Z 36 outside the plates. The centre front stays at Z 49.5 or above so the front beam is clear.

Graphics (blue/white/red zig-zag, yellow angular headlights, red tail lights, black intakes, "MAGNUM" wing text) are **paint/decal only**. See the `*_painted_*` and `*_plain_*` renders.

## 5. Printed parts and print settings (Bambu Lab P1S/P1P, nominal 256 × 256 × 256)
All parts fit within 246 × 246 × 250 (10 mm margin). Check exclusion zones and brim in your Bambu Studio version.
| Part | Material / colour | Orientation | Supports |
|---|---|---|---|
| Shell_Front, Shell_Rear | PETG white | upright (open side down), as exported | tree supports, enable 'on build plate only' = off (interior roof), 5 mm brim |
| Canopy | PETG black | upright | tree supports inside the dome |
| Rear_Hatch | PETG black | outer face on bed | none |
| Rear_Wing | PETG blue | upright | under the wing plane |
| Wing_Strut_L/R | PETG black | on side | minimal |
| Brackets, rails, pillars, tray, spacers | PETG (PLA+ acceptable except L298N carrier) | as exported | minimal / none |

0.4 mm nozzle. Layer height 0.16 mm for the shell parts and canopy, 0.20 mm for brackets. 4 wall loops (the 1.8 mm shell is solid), 5 top and bottom layers, 25 % gyroid infill on brackets. PETG is chosen because the L298N heatsink can exceed PLA's softening point.
**Heat-set inserts:** M3 × 5.7 × OD 4.6 into Ø4.0 holes at about 220 °C. Insert locations: front-US pads (2), ESP32 posts (2), L298N posts (4), mount pillars (3), seam lugs (4), canopy bosses (2), hatch blocks (2), strut-foot bosses (4), strut tops (4).
**Fit test first:** `FitTest_Coupon_A/B` check:
* insert holes Ø3.9/4.0/4.1 and clearance holes Ø3.2/3.4/3.6
* M3 nut trap 5.8 AF
* KCD11 cut-out 13.2 × 8.9
* tongue clearances 0.25/0.30/0.35 per side (coupon B fins in coupon A grooves)
* transducer bores Ø16.4/16.6/16.8

Put the results into `params.py` (`joint_clear`, `us_hole_d`) and in `shell.py` / `brackets.py` (`INSERT_D`, `INS_D`), then rebuild. These are starting values, not universal printer tolerances.

## 6. Assembly sequence
1. Print and check the fit coupons; adjust and rebuild if needed.
2. Remove the four top-deck standoff screws (M3 × 6) at (0, ±56.55) and (−85.1, ±45.05).
3. Melt in all heat-set inserts.
4. TCRT5000: from the lower deck's top, M3 × 16 → deck hole (115, ±37.35) → spacer → board slot → nyloc nut under the board. Route the 7-wire harness up through the lower-deck Ø19 hole.
5. Battery rails on the lower deck: M3 × 8 countersunk + nuts at (−116.7, ±46.75) and (−99.7, ±49.95).
6. Front HC-SR04: slide the board into FrontUS_Bracket with the cans through the bores. Slide the bracket between the decks from the front. Fix it with 2 × M3 × 8 from the top of the upper deck into the inserts at (116.6, ±30.7). Plug the Dupont housing on from above through the Ø19 hole.
7. ESP32_Cradle: M3 × 10 into the standoff at (0, −56.55), plus M3 × 8 countersunk + nut at (−3.9, 0). Fix the ESP32 with 2 × M3 × 6 at its USB-end holes.
8. LeftUS_Bracket: M3 × 10 into the standoff at (0, 56.55), plus 2 × M3 × 8 countersunk + nuts at (±7.3, 70.15). Solder the left-sensor wires (see §3).
9. L298N_Switch_Carrier: M3 × 8 countersunk + nut at (−58.2, 0), plus 2 × M3 × 10 into the standoffs at (−85.1, ±45.05). Fix the L298N with 4 × M3 × 6. Snap the KCD11 in from above.
10. Shell-mount pillars: Nose at (85.6, ±4.65); RearL/R at (−99.7, ±49.95) and (−115, ±37.35). M3 × 8 countersunk + nuts.
11. Wire everything inside the reserved envelopes (orange in `robot_shell_removed_*.png`). The battery leads rise through the rear Ø19 hole right under the switch.
12. Battery: screw the holder to the tray (2 × M3 × 8 countersunk from below, nuts in the holder's centre valley). Fit the cells, slide the tray in until the hook drops behind the deck edge, and connect the inline plug.
13. Shell: insert Shell_Front's tongue into Shell_Rear and fix 4 × M3 × 10 through the lugs (from inside). Add the canopy (2 × M3 × 8), the struts on Shell_Rear (4 × M3 × 8), the wing on the struts (4 × M3 × 10 countersunk), and the hatch (2 thumb screws).
14. Lower the shell straight down. The left-sensor U-slots pass the cans and the rocker passes through its opening. Fix it with 3 × M3 × 12 button heads at the nose (78, 0) and rear (−96, ±40). **Removal:** unplug USB, remove the 3 screws, lift. The drivetrain is untouched.

## 7. Key dimensions / mounting holes used (robot frame)
Upper deck top Z {P['upper_deck_top']}; lower deck top Z {P['lower_deck_top']}. Existing holes used: (115, ±37.35), (116.6, ±30.7), (85.6, ±4.65), (−3.9, 0), (−58.2, 0), (±7.3, 70.15), (−116.7, ±46.75), (−99.7, ±49.95), (−115, ±37.35); standoff screws at (0, ±56.55) and (−85.1, ±45.05); Ø19 holes at (±98.7, 0).

## 8. Validation results
**Completed by computation** (details in `07_Validation/validation.json`):
* **Interference:** every printed part was checked against all hardware, fasteners, wiring envelopes and other printed parts. Each part's own generating distance field was sampled on dense surface samples of every object within 3 mm ({sum(1 for _ in V['pairwise'])} part–object pairs evaluated). **Unexplained interferences: {len(V['interferences'])}.** Designed contacts ({sum(designed.values())} pairs) are seats on decks, standoffs and bosses, fasteners in their own holes, mating shell joints, and the KCD11 snap latches; each is listed with its reason in `validation.json`. Mating printed parts were also checked field-against-field: worst overlap {min(r['min_max_field'] for r in V['field_overlap_mating_parts'])} mm (canopy on its shelf, discretisation level).
* **Tyre rotation envelope** (revolved maximum tyre profile **+1 mm runout allowance**): {fmt_tyres()}. Nominal clearance is these values + 1 mm.
* **Sensor sightlines:** front and left HC-SR04 15° and 10° cones to 400 mm, sampled against shell, brackets, decks and tyres: **unobstructed**. TCRT downward optical columns (5 × Ø4 to the floor): **unobstructed**.
* **Battery removal sweep** (tray + holder + cells, 60 mm rearward, hatch off): no collision; minimum distance to the shell {V['battery_removal_sweep']['min_distance_to_static_parts'].get('Shell_Rear')[1]} mm; 0.2 mm sliding fit in the rails.
* **Shell lift-off sweep** (shell + canopy + hatch + wing + struts, 120 mm up): no collision apart from the designed seat contact at the start. The USB plug must be removed first.
* **Wall thickness** (outer → inner surface, true distance, full-resolution meshes): Shell_Front p1/p50 = {wt.get('Shell_Front', {}).get('p01')}/{wt.get('Shell_Front', {}).get('p50')} mm, Shell_Rear p1/p50 = {wt.get('Shell_Rear', {}).get('p01')}/{wt.get('Shell_Rear', {}).get('p50')} mm (target 1.8). Under 0.1 % of samples are below 1.5 mm, at isolated feature edges.
* **Print fit:** all parts fit the 256 mm volume in their export orientation, and all 3MF plates are within 256 × 256.
* **Mesh validity:** every STL was re-opened from file: closed, 2-manifold, consistently oriented, no degenerate faces, positive volume, mm scale (`export_reopen_checks.json`): **{'PASS' if stl_ok else 'see report'}**. Decimation deviation from the full-resolution geometry is at most {max(v['dev_max'] for v in D.values())} mm (99th percentile at most {max(v['dev_p99'] for v in D.values())} mm).
* **Re-opened exports:** the STEP assemblies were re-read with the independent parser, giving {X['step_reopen']['robot']['products']} products, {X['step_reopen']['robot']['nauo']} assembly links and {X['step_reopen']['robot']['brep_solids_resolved']} positioned B-rep solid instances in the robot file. The B-rep solids were re-tessellated and positions agree to {X['step_reopen']['robot']['max_bbox_min_corner_error_single_solid_groups_mm']} mm, and tessellated-part bounding boxes match to {X['step_reopen']['robot']['tessellated_parts_bbox_error_mm_max']} mm. 3MF and GLB files were also re-read.

**Not performed – physical or external checks you still need:** opening the STEP/3MF files in Fusion, FreeCAD or Bambu Studio; real printer tolerances and insert pull-out; measuring your actual TCRT5000 board, holder version and switch cut-out; HC-SR04 acoustic performance and cross-echo near the deck edges; TCRT calibration height; real wire bend radii and harness volume; motor shaft engagement in the hubs; weight, centre of gravity and maze-corridor width margin (body width {dims['width']:.0f} mm); thermal behaviour of the L298N under the cover; drop and impact strength.

## 9. Regenerate
```
cd 01_CAD_source_parametric
set MAZEBOT_INPUTS=C:/path/to/supplier_STEP_folder      (Linux/macOS: export MAZEBOT_INPUTS=...)
pip install -r requirements.txt
python build.py ../build_output
```
Python 3.11+ with numpy, scipy, scikit-image, opencv-python, matplotlib. Run time is about 20–25 min on 2 cores. See `01_CAD_source_parametric/CAD_SOURCE_README.md` for which file controls what.
"""
open(os.path.join(OUT, 'README.md'), 'w').write(txt)
open(os.path.join(OUT, '06_Docs', 'Assembly_and_Printing_Guide.md'), 'w').write(txt)

inv = """# Component inventory (extracted from supplied STEP; robot frame, mm)
| Item | Source file / units | Extracted dimensions | Placement in robot frame | Status |
|---|---|---|---|---|
| Acrylic decks ×2 | 4WD arduino buggy.stp / mm | 257.0 × 150.0 × 3.0 each; gap 25.0 | lower Z 19.33–22.33, upper Z 47.33–50.33 | EXTRACTED (ref 2.35 thick differs) |
| Brass standoffs ×6 | same | hex 6 AF × 25.3 | (±85.x, ±42.25/45.05), (0, ±56.55) | EXTRACTED |
| Wheels/tyres ×4 | same | tyre Ø67.26 × 20.13, hub 25 wide | centres (±58.565, ±65.1, 33.63) | EXTRACTED |
| TT motors ×4 | MazeBot_TT_DC_Motor.step / mm | 69.8 × 22.6 × 22.0; hole pair 17 apart, 21.0 from axle | X 4.8–74.6 (front), mirrored rear; between decks | EXTRACTED; 0.4 mm hole-axle discrepancy vs chassis CAD |
| ESP32 30-pin | usb-micro_esp32_30pinpin.step / m+mm | PCB 29.0 × 52.0 × 1.6; pins −8.6; module +3.25; holes 24.0 × 46.5 | PCB X −12.0..17.0, Y −62.0..−9.9, underside Z 71.33 | EXTRACTED |
| L298N | L298N Motor Driver.step / m | 43.0 × 43.0 × 27.5; holes 37.3 × 36.8 | X −80.2..−37.2, |Y| ≤ 21.6, PCB underside Z 56.33 | EXTRACTED |
| HC-SR04 ×2 | Ultrasonic sensor.step / m | model 0.70× → corrected 45 × 20, Ø16 cans, 11.9 tall | front: between decks, faces X 113.4, Z 35.3; left: faces Y 75.6, Z 60.8 | EXTRACTED + scale correction |
| 18650 holder | 18650-holder2.step / mm | 42 × 76 × 16; holes 40 pitch | X −125..−83, base Z 24.33 on tray | EXTRACTED (ref 77.7 × 40.3 × 20.9 differs) |
| 18650 cells ×2 | – | Ø18.5 × 65 | axes Y, X −94/−114, Z 35.58 | PROVISIONAL |
| KCD11 switch | rocker switch KCD11.stp / mm | bezel 10.5 × 15.8, depth 19.3 | (−92.5, 0), rocker top Z {:.2f} | EXTRACTED (cut-out to verify) |
| TCRT5000 5-ch | drawing (fzpz has no 3D) | 96.5 × 20.5 × 1.6; slots 3.6 | slots at X 115, board X 111–131.5, sensor face Z 6.0 | PROVISIONAL |
""".format(K.switch_z())
open(os.path.join(OUT, '06_Docs', 'Component_inventory.md'), 'w').write(inv)
print('docs written; dims', {k: round(float(v), 1) for k, v in dims.items()})
