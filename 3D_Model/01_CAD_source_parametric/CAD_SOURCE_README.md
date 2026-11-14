# Parametric CAD source (executable)

This is the editable "native" model. Change values, run `build.py`, and every part, assembly, export, render and check is regenerated.

| File | Controls |
|---|---|
| `mazebot/params.py` | All numeric parameters, each tagged EXTRACTED / PROVISIONAL / DESIGN: deck heights, wheelbase, sensor positions, wall 1.8, joint clearance 0.30/side, tyre clearance, skirt heights, voxel sizes. |
| `mazebot/body.py` | **Styling.** Longitudinal height profiles (control points `(x, z)`) for front fenders `A_FF`, nose ridge `A_NOSE/W_NOSE`, side pods `A_MID`, rear shoulders `A_RS`, engine cover `A_EC`; plan half-width `W_HALF`; canopy teardrop; tumblehome and sill. |
| `mazebot/shell.py` | Shell features: hollowing, wheel arches, sensor U-slots, USB/switch/vent openings, seam tongue + lugs, mount bosses, canopy shelf and frame, hatch and flange, split into parts. |
| `mazebot/brackets.py` | Chassis-side printed parts (sensor brackets, ESP32 cradle, L298N + switch carrier, battery tray and rails, shell-mount pillars, TCRT spacers), wing, struts, fit-test coupons. |
| `mazebot/parts.py` | Part registry: voxel size, print orientation, material and colour. |
| `mazebot/hardware.py` | Places the supplier STEP solids in the robot frame (includes the HC-SR04 ×1/0.7 correction and the replaced-screw list). |
| `mazebot/extras.py` | Fasteners (nominal geometry) and reserved wiring/connector envelopes. |
| `mazebot/mesher.py`, `decimate.py`, `meshdist.py` | Marching cubes, QEM decimation with a deviation guard, exact mesh distance. |
| `mazebot/validate.py` | Interference, tyre envelope, sightlines, removal sweeps, wall thickness, print fit. |
| `mazebot/export.py`, `build_exports.py` | STL, 3MF, GLB and STEP AP242 writers, plus re-open checks. |
| `mazebot/render.py`, `render_all.py` | Software renderer for the delivered meshes. |
| `tools/steplib.py`, `tessellate.py`, `inventory.py` | Independent ISO-10303-21 reader, assembly/unit resolver and B-rep tessellator. |

Modelling method: signed-distance fields are evaluated on a voxel grid (shell 0.45 mm, brackets 0.15–0.25 mm), meshed with marching cubes (Lewiner), then decimated with quadric error metrics under a hard 0.03 mm field-deviation guard. The result is watertight, manifold print meshes. This is **not** a B-rep feature tree; the STEP printed parts are tessellated.
