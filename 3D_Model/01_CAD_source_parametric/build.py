"""One-shot regeneration of the whole package.
Usage (from the package root that contains 01_CAD_source_parametric):
    set MAZEBOT_INPUTS=<folder with the supplier STEP files>      (Windows)   /   export MAZEBOT_INPUTS=...  (Linux/macOS)
    python 01_CAD_source_parametric/build.py <output_folder>
Steps: STEP inventory -> deck outline -> SDF parts -> marching cubes -> decimation -> validation -> renders -> exports -> docs"""
import os, sys, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1] if len(sys.argv) > 1 else 'build_output'
SRC = os.environ.get('MAZEBOT_INPUTS', os.path.join(HERE, '..', 'inputs'))
FILES = {'chassis': '4WD arduino buggy.stp', 'motor': 'MazeBot_TT_DC_Motor.step', 'hcsr04': 'Ultrasonic sensor.step',
         'l298n': 'L298N Motor Driver.step', 'esp32': 'usb-micro_esp32_30pinpin.step', 'holder': '18650-holder2.step',
         'switch': 'rocker switch KCD11.stp'}
py = [sys.executable, '-I']
os.makedirs('cache/parts', exist_ok=True); os.makedirs('out', exist_ok=True)


def run(*a):
    print('>>', ' '.join(a), flush=True)
    subprocess.check_call(py + list(a))


for k, f in FILES.items():
    run(os.path.join(HERE, 'tools', 'inventory.py'), os.path.join(SRC, f), f'cache/{k}.pkl')
run(os.path.join(HERE, 'mazebot', 'outline.py'))
run(os.path.join(HERE, 'mazebot', 'build_parts.py'), '1.0', '', 'cache/parts')
run(os.path.join(HERE, 'mazebot', 'decimate_all.py'))
run(os.path.join(HERE, 'mazebot', 'validate.py'))
run(os.path.join(HERE, 'mazebot', 'build_exports.py'), OUT)
run(os.path.join(HERE, 'mazebot', 'render_all.py'), os.path.join(OUT, '08_Renders'))
run(os.path.join(HERE, 'mazebot', 'docs.py'), OUT)
