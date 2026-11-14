"""Approximate tessellation of STEP B-rep faces for rendering / clearance sampling.
Supports PLANE, CYLINDRICAL, CONICAL, SPHERICAL, TOROIDAL, B-SPLINE surfaces,
SURFACE_OF_LINEAR_EXTRUSION, SURFACE_OF_REVOLUTION; edges LINE, CIRCLE, ELLIPSE,
B-SPLINE (rational), SURFACE_CURVE/SEAM_CURVE, POLYLINE.  Region test in UV space."""
import math
import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial import Delaunay, cKDTree
from matplotlib.path import Path

TWO_PI = 2 * math.pi


def _knots(mults, knots):
    return np.repeat(np.array(knots, float), np.array(mults, int))


def _bspline_basis(t, k, x):
    x = np.clip(x, t[k], t[-k - 1] - 1e-12)
    return BSpline.design_matrix(x, t, k).toarray()


class Tess:
    def __init__(self, sf):
        self.sf = sf
        self.edge_cache = {}
        self.surf_cache = {}

    # ------------------------------------------------------------ curves
    def curve_info(self, cid):
        sf = self.sf
        t, a = sf.get(cid)
        if t in ('SURFACE_CURVE', 'SEAM_CURVE', 'INTERSECTION_CURVE'):
            return self.curve_info(a[1])
        if t == 'LINE':
            return ('line',)
        if t == 'CIRCLE':
            return ('circle', sf.placement(a[1]), float(a[2]))
        if t == 'ELLIPSE':
            return ('ellipse', sf.placement(a[1]), float(a[2]), float(a[3]))
        if t == 'B_SPLINE_CURVE_WITH_KNOTS':
            deg = int(a[1]); P = np.array([sf.point(p) for p in a[2]])
            kn = _knots(a[6], a[7])
            return ('bspl', deg, P, np.ones(len(P)), kn)
        if t == '__COMPLEX__':
            b = a.get('B_SPLINE_CURVE'); bk = a.get('B_SPLINE_CURVE_WITH_KNOTS')
            if b is not None and bk is not None:
                deg = int(b[0]); P = np.array([sf.point(p) for p in b[1]])
                w = np.array(a['RATIONAL_B_SPLINE_CURVE'][0], float) if 'RATIONAL_B_SPLINE_CURVE' in a else np.ones(len(P))
                kn = _knots(bk[0], bk[1])
                return ('bspl', deg, P, w, kn)
        if t == 'POLYLINE':
            return ('poly', np.array([sf.point(p) for p in a[1]]))
        if t == 'TRIMMED_CURVE':
            return self.curve_info(a[1])
        return ('unknown', t)

    @staticmethod
    def eval_bspl(info, u):
        _, deg, P, w, kn = info
        B = _bspline_basis(kn, deg, np.atleast_1d(u))
        Pw = B @ (P * w[:, None]); W = B @ w
        return Pw / W[:, None]

    def sample_edge(self, ecid, seg_len):
        """EDGE_CURVE -> polyline from its start vertex to end vertex (curve sense)"""
        key = (ecid, round(seg_len, 3))
        if key in self.edge_cache:
            return self.edge_cache[key]
        sf = self.sf
        a = sf.get(ecid)[1]
        v1 = sf.point(sf.get(a[1])[1][1]); v2 = sf.point(sf.get(a[2])[1][1])
        same = a[4] in ('T', True) or str(a[4]) == 'T'
        info = self.curve_info(a[3])
        kind = info[0]
        if kind == 'line' or kind == 'unknown':
            n = max(1, int(np.linalg.norm(v2 - v1) / seg_len))
            pts = v1[None] + (v2 - v1)[None] * np.linspace(0, 1, n + 1)[:, None]
        elif kind in ('circle', 'ellipse'):
            M = info[1]; o = M[:3, 3]; X = M[:3, 0]; Y = M[:3, 1]
            ra = info[2]; rb = info[2] if kind == 'circle' else info[3]

            def ang(p):
                d = p - o
                return math.atan2(np.dot(d, Y) / rb, np.dot(d, X) / ra)
            t1, t2 = ang(v1), ang(v2)
            if not same:
                t1, t2 = t2, t1
            dt = (t2 - t1) % TWO_PI
            if np.linalg.norm(v1 - v2) < 1e-9 * max(1, ra):
                dt = TWO_PI
            n = max(2, int(max(ra, rb) * dt / seg_len), int(dt / 0.3) + 1)
            ts = t1 + dt * np.linspace(0, 1, n + 1)
            pts = o[None] + np.outer(ra * np.cos(ts), X) + np.outer(rb * np.sin(ts), Y)
            if not same:
                pts = pts[::-1]
            pts[0] = v1; pts[-1] = v2
        elif kind == 'bspl':
            kn = info[4]; deg = info[1]
            us = np.linspace(kn[deg], kn[-deg - 1], 400)
            P = self.eval_bspl(info, us)
            i1 = int(np.argmin(np.linalg.norm(P - v1, axis=1)))
            i2 = int(np.argmin(np.linalg.norm(P - v2, axis=1)))
            if not same:
                i1, i2 = i2, i1
            if np.linalg.norm(v1 - v2) < 1e-7 and True:
                sel = P
            elif i2 >= i1:
                sel = P[i1:i2 + 1]
            else:  # periodic wrap
                sel = np.vstack([P[i1:], P[:i2 + 1]])
            L = np.sum(np.linalg.norm(np.diff(sel, axis=0), axis=1)) if len(sel) > 1 else 0
            n = max(2, int(L / seg_len))
            idx = np.linspace(0, len(sel) - 1, min(n + 1, len(sel))).astype(int) if len(sel) > 1 else [0]
            pts = sel[idx]
            if not same:
                pts = pts[::-1]
            pts = np.vstack([v1, pts[1:-1], v2]) if len(pts) >= 2 else np.vstack([v1, v2])
        elif kind == 'poly':
            pts = info[1]
            if not same:
                pts = pts[::-1]
        self.edge_cache[key] = pts
        return pts

    def loop_points(self, loop_id, seg_len):
        sf = self.sf
        t, a = sf.get(loop_id)
        if t == 'POLY_LOOP':
            return np.array([sf.point(p) for p in a[1]])
        if t == 'VERTEX_LOOP':
            return np.array([sf.point(sf.get(a[1])[1][1])])
        pts = []
        for oe in a[1]:
            oa = sf.get(oe)[1]
            ec = oa[3]; ori = str(oa[4]) == 'T'
            p = self.sample_edge(ec, seg_len)
            if not ori:
                p = p[::-1]
            pts.append(p[:-1])
        return np.vstack(pts) if pts else np.zeros((0, 3))

    # ------------------------------------------------------------ surfaces
    def surface(self, sid):
        if sid in self.surf_cache:
            return self.surf_cache[sid]
        sf = self.sf
        t, a = sf.get(sid)
        S = None
        if t == 'PLANE':
            S = ('plane', sf.placement(a[1]))
        elif t == 'CYLINDRICAL_SURFACE':
            S = ('cyl', sf.placement(a[1]), float(a[2]))
        elif t == 'CONICAL_SURFACE':
            S = ('cone', sf.placement(a[1]), float(a[2]), float(a[3]))
        elif t == 'SPHERICAL_SURFACE':
            S = ('sph', sf.placement(a[1]), float(a[2]))
        elif t == 'TOROIDAL_SURFACE':
            S = ('tor', sf.placement(a[1]), float(a[2]), float(a[3]))
        elif t == 'B_SPLINE_SURFACE_WITH_KNOTS':
            P = np.array([[sf.point(p) for p in row] for row in a[3]])
            S = ('bsurf', int(a[1]), int(a[2]), P, np.ones(P.shape[:2]), _knots(a[8], a[10]), _knots(a[9], a[11]))
        elif t == '__COMPLEX__' and 'B_SPLINE_SURFACE' in a:
            b = a['B_SPLINE_SURFACE']; bk = a['B_SPLINE_SURFACE_WITH_KNOTS']
            P = np.array([[sf.point(p) for p in row] for row in b[2]])
            W = np.array(a['RATIONAL_B_SPLINE_SURFACE'][0], float) if 'RATIONAL_B_SPLINE_SURFACE' in a else np.ones(P.shape[:2])
            S = ('bsurf', int(b[0]), int(b[1]), P, W, _knots(bk[0], bk[2]), _knots(bk[1], bk[3]))
        elif t == 'SURFACE_OF_LINEAR_EXTRUSION':
            ci = self.curve_info(a[1])
            vec = sf.get(a[2])[1]
            d = sf.direction(vec[1]) * float(vec[2])
            S = ('extr', ci, d)
        elif t == 'SURFACE_OF_REVOLUTION':
            ci = self.curve_info(a[1])
            ax = sf.get(a[2])[1]
            S = ('rev', ci, sf.point(ax[1]), sf.direction(ax[2]))
        else:
            S = ('unknown', t)
        self.surf_cache[sid] = S
        return S

    # map 3D -> uv and uv -> 3D for analytic surfaces
    @staticmethod
    def to_local(M, p):
        return (p - M[:3, 3]) @ M[:3, :3]

    @staticmethod
    def from_local(M, q):
        return q @ M[:3, :3].T + M[:3, 3]

    def tess_face(self, fid, seg_len=1.0):
        sf = self.sf
        t, a = sf.get(fid)
        if t not in ('ADVANCED_FACE', 'FACE_SURFACE'):
            if t == 'FACE':  # faceted
                return self._tess_planar_loops([self.loop_points(sf.get(b)[1][1], seg_len) for b in a[1]], None)
            return None
        bounds = a[1]; sid = a[2]
        loops = []
        for b in bounds:
            bl = sf.get(b)[1]
            pts = self.loop_points(bl[1], seg_len)
            if len(pts) >= 1:
                loops.append(pts)
        if not loops:
            return None
        S = self.surface(sid)
        kind = S[0]
        try:
            if kind == 'plane':
                return self._tess_planar_loops(loops, S[1])
            if kind in ('cyl', 'cone', 'sph', 'tor', 'bsurf', 'extr', 'rev'):
                return self._tess_param(loops, S, seg_len)
        except Exception as e:  # pragma: no cover
            return self._fan(loops)
        return self._fan(loops)

    def _fan(self, loops):
        P = loops[0]
        if len(P) < 3:
            return None
        c = P.mean(0)
        V = np.vstack([c, P]); n = len(P)
        F = np.array([[0, i + 1, (i + 1) % n + 1] for i in range(n)])
        return V, F

    def _tess_planar_loops(self, loops, M):
        allp = np.vstack(loops)
        if M is None:
            c = allp.mean(0)
            u, s, vt = np.linalg.svd(allp - c)
            M = np.eye(4); M[:3, 0] = vt[0]; M[:3, 1] = vt[1]; M[:3, 2] = vt[2]; M[:3, 3] = c
        uv = [self.to_local(M, L)[:, :2] for L in loops if len(L) >= 3]
        if not uv:
            return None
        return self._tri_uv(uv, lambda q: self.from_local(M, np.c_[q, np.zeros(len(q))]), None)

    def _tri_uv(self, uv_loops, mapf, step, extra=None):
        allp = np.vstack(uv_loops)
        lo = allp.min(0); hi = allp.max(0)
        span = hi - lo
        if step is None:
            step = max(span.max() / 10, 1e-6)
        pts = [allp]
        if extra is not None:
            pts.append(extra)
        nx = int(span[0] / step) + 1; ny = int(span[1] / step) + 1
        if nx * ny < 40000 and nx > 1 and ny > 1:
            gx, gy = np.meshgrid(np.linspace(lo[0], hi[0], nx + 1)[1:-1], np.linspace(lo[1], hi[1], ny + 1)[1:-1])
            pts.append(np.c_[gx.ravel(), gy.ravel()])
        P = np.vstack(pts)
        # dedupe
        key = np.round(P / max(span.max(), 1e-9) * 1e6).astype(np.int64)
        _, ui = np.unique(key, axis=0, return_index=True)
        P = P[np.sort(ui)]
        if len(P) < 3:
            return None
        # region: even-odd over loops
        verts = []; codes = []
        for L in uv_loops:
            verts.extend(L.tolist()); verts.append(L[0].tolist())
            codes.extend([Path.MOVETO] + [Path.LINETO] * (len(L) - 1) + [Path.CLOSEPOLY])
        path = Path(np.array(verts), codes)
        try:
            tri = Delaunay(P)
        except Exception:
            return None
        F = tri.simplices
        cen = P[F].mean(1)
        inside = path.contains_points(cen)
        # also keep triangles whose centroid is very near boundary but inside test failed? no.
        F = F[inside]
        if len(F) == 0:
            return None
        V = mapf(P)
        return V, F

    def _tess_param(self, loops, S, seg_len):
        kind = S[0]
        if kind in ('cyl', 'cone', 'sph', 'tor'):
            M = S[1]
            uvl = []
            for L in loops:
                q = self.to_local(M, L)
                if kind in ('cyl', 'cone'):
                    u = np.unwrap(np.arctan2(q[:, 1], q[:, 0])); v = q[:, 2]
                elif kind == 'sph':
                    u = np.unwrap(np.arctan2(q[:, 1], q[:, 0]))
                    v = np.arcsin(np.clip(q[:, 2] / S[2], -1, 1))
                else:
                    R, r = S[2], S[3]
                    u = np.unwrap(np.arctan2(q[:, 1], q[:, 0]))
                    rho = np.hypot(q[:, 0], q[:, 1]) - R
                    v = np.unwrap(np.arctan2(q[:, 2], rho))
                uvl.append(np.c_[u, v])
            # bring loops to common u window
            base = uvl[0][:, 0].mean()
            for i in range(1, len(uvl)):
                sh = np.round((base - uvl[i][:, 0].mean()) / TWO_PI) * TWO_PI
                uvl[i][:, 0] += sh
            # handle periodic 'wrap' loops (closing with 2pi offset)
            wrap = [abs(L[-1, 0] - L[0, 0] + (L[1, 0] - L[0, 0] if len(L) > 1 else 0)) > 1.5 * math.pi or
                    (np.ptp(L[:, 0]) > 1.9 * math.pi) for L in uvl]
            if kind in ('cyl', 'cone'):
                rad = S[2]
            elif kind == 'sph':
                rad = S[2]
            else:
                rad = S[2] + S[3]
            if any(wrap):
                # full revolution band: region = u in [u0,u0+2pi], v between loop extents
                vmin = min(L[:, 1].min() for L in uvl); vmax = max(L[:, 1].max() for L in uvl)
                u0 = min(L[:, 0].min() for L in uvl)
                uvl = [np.array([[u0, vmin], [u0 + TWO_PI, vmin], [u0 + TWO_PI, vmax], [u0, vmax]])]
                nloop = max(12, int(rad * TWO_PI / max(seg_len, 1e-3)))
                nloop = min(nloop, 96)
                us = np.linspace(u0, u0 + TWO_PI, nloop + 1)
                extra = np.vstack([np.c_[us, np.full_like(us, vmin)], np.c_[us, np.full_like(us, vmax)]])
            else:
                extra = None

            def mapf(q):
                u, v = q[:, 0], q[:, 1]
                if kind == 'cyl':
                    loc = np.c_[S[2] * np.cos(u), S[2] * np.sin(u), v]
                elif kind == 'cone':
                    r = S[2] + v * math.tan(S[3])
                    loc = np.c_[r * np.cos(u), r * np.sin(u), v]
                elif kind == 'sph':
                    loc = np.c_[S[2] * np.cos(v) * np.cos(u), S[2] * np.cos(v) * np.sin(u), S[2] * np.sin(v)]
                else:
                    R, r = S[2], S[3]
                    loc = np.c_[(R + r * np.cos(v)) * np.cos(u), (R + r * np.cos(v)) * np.sin(u), r * np.sin(v)]
                return self.from_local(M, loc)
            # anisotropic step: scale u by radius
            sc = np.array([max(rad, 1e-3), 1.0 if kind in ('cyl', 'cone') else max(rad, 1e-3)])
            if kind == 'tor':
                sc[1] = max(S[3], 1e-3)
            uvs = [L * sc for L in uvl]
            ex = extra * sc if extra is not None else None
            allp = np.vstack(uvs)
            step = max(np.ptp(allp, axis=0).max() / 12, seg_len)
            res = self._tri_uv(uvs, lambda q: mapf(q / sc), step, ex)
            return res
        if kind == 'bsurf':
            _, du, dv, P, W, ku, kv = S
            nu = min(60, max(8, P.shape[0] * 4)); nv = min(60, max(8, P.shape[1] * 4))
            us = np.linspace(ku[du], ku[-du - 1], nu); vs = np.linspace(kv[dv], kv[-dv - 1], nv)
            Bu = _bspline_basis(ku, du, us); Bv = _bspline_basis(kv, dv, vs)
            Pw = P * W[..., None]
            num = np.einsum('iu,uvc,jv->ijc', Bu, Pw, Bv)
            den = np.einsum('iu,uv,jv->ij', Bu, W, Bv)
            G = num / den[..., None]
            tree = cKDTree(G.reshape(-1, 3))
            UU, VV = np.meshgrid(us, vs, indexing='ij')
            UVg = np.c_[UU.ravel(), VV.ravel()]
            # metric scale of params
            lu = np.linalg.norm(np.diff(G, axis=0), axis=2).sum(0).mean() / max(np.ptp(us), 1e-9)
            lv = np.linalg.norm(np.diff(G, axis=1), axis=2).sum(1).mean() / max(np.ptp(vs), 1e-9)
            sc = np.array([max(lu, 1e-6), max(lv, 1e-6)])
            uvl = []
            for L in loops:
                d, ii = tree.query(L)
                uvl.append(UVg[ii] * sc)
            # simple region: if loop collapses (closed surface), use whole grid
            area = sum(abs(Path(L).to_polygons()[0].shape[0]) for L in uvl)
            region_ok = all(len(np.unique(np.round(L, 6), axis=0)) >= 3 for L in uvl)
            if not region_ok:
                uvl = [np.array([[us[0], vs[0]], [us[-1], vs[0]], [us[-1], vs[-1]], [us[0], vs[-1]]]) * sc]

            def mapf(q):
                qq = q / sc
                bu = _bspline_basis(ku, du, qq[:, 0]); bv = _bspline_basis(kv, dv, qq[:, 1])
                num = np.einsum('nu,uvc,nv->nc', bu, Pw, bv)
                den = np.einsum('nu,uv,nv->n', bu, W, bv)
                return num / den[:, None]
            allp = np.vstack(uvl)
            step = max(np.ptp(allp, axis=0).max() / 14, seg_len)
            return self._tri_uv(uvl, mapf, step)
        if kind in ('extr', 'rev'):
            # sample by fan in 3D on the outer loop (approximate)
            return self._fan(loops) if len(loops) == 1 else self._planarish(loops)
        return None

    def _planarish(self, loops):
        return self._tess_planar_loops(loops, None)

    def tess_solid(self, sid, seg_len=1.0):
        Vs = []; Fs = []; off = 0
        nfail = 0
        for f in self.sf.solid_faces(sid):
            r = self.tess_face(f, seg_len)
            if r is None:
                nfail += 1
                continue
            V, F = r
            Vs.append(V); Fs.append(F + off); off += len(V)
        if not Vs:
            return np.zeros((0, 3)), np.zeros((0, 3), int), nfail
        return np.vstack(Vs), np.vstack(Fs), nfail
