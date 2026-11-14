import sys, time, json, os, pickle
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
from steplib import StepFile
from tessellate import Tess

src = sys.argv[1]
out = sys.argv[2]
t0 = time.time()
sf = StepFile(src)
flat = sf.flatten()
ts = Tess(sf)
parts = []
for item in flat:
    V, F, nfail = ts.tess_solid(item['solid'], seg_len=1.0 / item['scale'] if item['scale'] > 0 else 1.0)
    T = item['T']
    if len(V):
        Vw = V @ T[:3, :3].T + T[:3, 3]
    else:
        Vw = V
    nf = len(sf.solid_faces(item['solid']))
    parts.append(dict(path=item['path'], product=item['product'], solid=item['solid'], V=Vw.astype(np.float32), F=F.astype(np.int32),
                      nfaces=nf, nfail=nfail, T=T))
pickle.dump(parts, open(out, 'wb'))
allV = np.vstack([p['V'] for p in parts if len(p['V'])])
print(f"{os.path.basename(src)}: {len(parts)} solids, {time.time()-t0:.1f}s; overall bbox min {allV.min(0).round(2)} max {allV.max(0).round(2)} size {np.ptp(allV,0).round(2)}")
for p in parts:
    if len(p['V']):
        print(f"  {p['path'][:70]:70s} faces={p['nfaces']:5d} fail={p['nfail']:3d} min={p['V'].min(0).round(1)} max={p['V'].max(0).round(1)}")
