"""Decimate every printed part (2 worker processes); record deviation vs the generating SDF voxel field."""
import sys, os, json, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from multiprocessing import Pool

SRC, DST = 'cache/parts', 'cache/parts_dec'
TOL = {}


def work(name):
    from decimate import decimate
    from mesher import check
    from validate import point_eval
    t = time.time()
    z = np.load(f'{SRC}/{name}.npz'); V = z['V'].astype(float); F = z['F']
    zv = np.load(f'{SRC}/{name}_vol.npz')
    field = (zv['vol'].astype(np.float32), zv['origin'], float(zv['h']))
    V2, F2 = decimate(V, F, tol=TOL.get(name, 0.03), target_ratio=0.06, field=field)
    c = check(V2, F2)
    from meshdist import dist_to_mesh
    # true geometric deviation: decimated vertices, face centroids and edge midpoints -> original mesh
    Q = np.vstack([V2, V2[F2].mean(1), (V2[F2[:, 0]] + V2[F2[:, 1]]) / 2])
    dev = dist_to_mesh(Q, V, F)
    c.update(faces_in=int(len(F)), faces_out=int(len(F2)), dev_p99=round(float(np.percentile(dev, 99)), 3),
             dev_max=round(float(dev.max()), 3), vol_in=round(float(check(V, F)['volume_mm3']), 1), seconds=round(time.time() - t, 1))
    np.savez_compressed(f'{DST}/{name}.npz', V=V2.astype(np.float64), F=F2.astype(np.int32))
    print(name, c['faces_in'], '->', c['faces_out'], 'bnd', c['boundary_edges'], 'nm', c['nonmanifold_edges'], 'dev99', c['dev_p99'],
          'max', c['dev_max'], f"{c['seconds']}s", flush=True)
    return name, c


if __name__ == '__main__':
    os.makedirs(DST, exist_ok=True)
    from parts import PARTS, KIT
    names = [q['name'] for q in PARTS + KIT]
    if len(sys.argv) > 1:
        names = sys.argv[1].split(',')
    names.sort(key=lambda n: -os.path.getsize(f'{SRC}/{n}.npz'))
    with Pool(2) as pool:
        res = dict(pool.map(work, names, chunksize=1))
    rp = f'{DST}/decimation_report.json'
    old = json.load(open(rp)) if os.path.exists(rp) else {}
    old.update(res)
    json.dump(old, open(rp, 'w'), indent=1)
