"""Quadric-error-metric edge-collapse decimation (Garland & Heckbert, 1997) with manifold (link-condition)
and fold-over checks. Collapse cost is normalised to squared distance and capped at tol^2 (mm^2)."""
import heapq
import numpy as np


def _sym10(Qm):
    # 4x4 symmetric -> 10 (q00 q01 q02 q03 q11 q12 q13 q22 q23 q33)
    return np.stack([Qm[:, 0, 0], Qm[:, 0, 1], Qm[:, 0, 2], Qm[:, 0, 3], Qm[:, 1, 1], Qm[:, 1, 2], Qm[:, 1, 3],
                     Qm[:, 2, 2], Qm[:, 2, 3], Qm[:, 3, 3]], 1)


def _opt(q, pa, pb):
    a00, a01, a02, b0, a11, a12, b1, a22, b2, c = q
    det = a00 * (a11 * a22 - a12 * a12) - a01 * (a01 * a22 - a12 * a02) + a02 * (a01 * a12 - a11 * a02)
    best = None
    if abs(det) > 1e-12:
        r0, r1, r2 = -b0, -b1, -b2
        x = (r0 * (a11 * a22 - a12 * a12) - a01 * (r1 * a22 - a12 * r2) + a02 * (r1 * a12 - a11 * r2)) / det
        y = (a00 * (r1 * a22 - a12 * r2) - r0 * (a01 * a22 - a12 * a02) + a02 * (a01 * r2 - r1 * a02)) / det
        z = (a00 * (a11 * r2 - r1 * a12) - a01 * (a01 * r2 - r1 * a02) + r0 * (a01 * a12 - a11 * a02)) / det
        mx, my, mz = (pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, (pa[2] + pb[2]) / 2
        L2 = (pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2
        if (x - mx) ** 2 + (y - my) ** 2 + (z - mz) ** 2 <= L2:
            best = (x, y, z)
    cands = [best] if best else [tuple(pa), tuple(pb), ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, (pa[2] + pb[2]) / 2)]
    out = None
    for (x, y, z) in cands:
        e = (a00 * x * x + 2 * a01 * x * y + 2 * a02 * x * z + 2 * b0 * x + a11 * y * y + 2 * a12 * y * z + 2 * b1 * y
             + a22 * z * z + 2 * b2 * z + c)
        if out is None or e < out[0]:
            out = (max(e, 0.0), (x, y, z))
    return out


def _make_field(field):
    if field is None:
        return None
    vol, o, h = field
    nx, ny, nz = vol.shape
    ox, oy, oz = (float(v) for v in o)

    def f(x, y, z):
        gx, gy, gz = (x - ox) / h, (y - oy) / h, (z - oz) / h
        i, j, k = int(gx), int(gy), int(gz)
        if i < 0 or j < 0 or k < 0 or i >= nx - 1 or j >= ny - 1 or k >= nz - 1:
            return 0.0
        fx, fy, fz = gx - i, gy - j, gz - k
        c00 = vol[i, j, k] * (1 - fx) + vol[i + 1, j, k] * fx
        c10 = vol[i, j + 1, k] * (1 - fx) + vol[i + 1, j + 1, k] * fx
        c01 = vol[i, j, k + 1] * (1 - fx) + vol[i + 1, j, k + 1] * fx
        c11 = vol[i, j + 1, k + 1] * (1 - fx) + vol[i + 1, j + 1, k + 1] * fx
        return float((c00 * (1 - fy) + c10 * fy) * (1 - fz) + (c01 * (1 - fy) + c11 * fy) * fz)
    return f


def decimate(V, F, tol=0.025, target_ratio=0.1, min_dot=0.5, field=None):
    fld = _make_field(field)
    V = V.astype(np.float64); F = F.astype(np.int64)
    nv, nf = len(V), len(F)
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    area = np.linalg.norm(n, axis=1) / 2
    nn = n / np.maximum(2 * area[:, None], 1e-20)
    d = -np.einsum('ij,ij->i', nn, V[F[:, 0]])
    p = np.c_[nn, d]
    w = np.maximum(area, 1e-6)
    Kf = _sym10(np.einsum('fi,fj->fij', p, p) * w[:, None, None])
    Q = np.zeros((nv, 10)); W = np.zeros(nv)
    for k in range(3):
        np.add.at(Q, F[:, k], Kf); np.add.at(W, F[:, k], w)
    Qs = Q.tolist(); Ws = W.tolist(); P = V.tolist()
    order = np.argsort(F.ravel(), kind='stable')
    fv = F.ravel()[order]; fid = (order // 3)
    starts = np.searchsorted(fv, np.arange(nv + 1))
    vf = [set(fid[starts[i]:starts[i + 1]].tolist()) for i in range(nv)]
    Fl = F.tolist(); alive_f = [True] * nf; alive_v = [True] * nv; ver = [0] * nv
    E = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]); E.sort(1); E = np.unique(E, axis=0)
    heap = []
    for a, b in E.tolist():
        qa, qb = Qs[a], Qs[b]
        c, _ = _opt([qa[i] + qb[i] for i in range(10)], P[a], P[b])
        heap.append((c / (Ws[a] + Ws[b]) * 3, a, b, 0, 0))
    # forced collapses: very short edges and shortest edge of near-zero-area faces (marching-cubes slivers)
    el = np.stack([np.linalg.norm(V[F[:, 0]] - V[F[:, 1]], axis=1), np.linalg.norm(V[F[:, 1]] - V[F[:, 2]], axis=1),
                   np.linalg.norm(V[F[:, 2]] - V[F[:, 0]], axis=1)], 1)
    sl = np.where((area < 1e-4) | (el.min(1) < 2e-3))[0]
    for fi in sl.tolist():
        k = int(np.argmin(el[fi])); a, b = Fl[fi][k], Fl[fi][(k + 1) % 3]
        heap.append((-1.0, min(a, b), max(a, b), 0, 0))
    heapq.heapify(heap)
    target = int(nf * target_ratio); alive = nf; tol2 = tol * tol

    def nbrs(v):
        s = set()
        for f in vf[v]:
            s.update(Fl[f])
        s.discard(v)
        return s
    while heap and alive > target:
        c, a, b, va, vb = heapq.heappop(heap)
        if c > tol2:
            break
        if not (alive_v[a] and alive_v[b]) or ver[a] != va or ver[b] != vb:
            continue
        shared = vf[a] & vf[b]
        if len(shared) != 2:
            continue
        if len(nbrs(a) & nbrs(b)) != 2:
            continue
        q = [Qs[a][i] + Qs[b][i] for i in range(10)]
        forced = c < 0
        if forced:
            pa_, pb_ = P[a], P[b]
            x = ((pa_[0] + pb_[0]) / 2, (pa_[1] + pb_[1]) / 2, (pa_[2] + pb_[2]) / 2)
        else:
            cc, x = _opt(q, P[a], P[b])
            if fld is not None and abs(fld(*x)) > tol:
                continue
        ok = True
        for v in ((a, b) if not forced else ()):
            for f in vf[v]:
                if f in shared:
                    continue
                t = Fl[f]
                p0, p1, p2 = P[t[0]], P[t[1]], P[t[2]]
                u = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]); s = (p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2])
                n0 = (u[1] * s[2] - u[2] * s[1], u[2] * s[0] - u[0] * s[2], u[0] * s[1] - u[1] * s[0])
                q0 = x if t[0] in (a, b) else p0; q1 = x if t[1] in (a, b) else p1; q2 = x if t[2] in (a, b) else p2
                u = (q1[0] - q0[0], q1[1] - q0[1], q1[2] - q0[2]); s = (q2[0] - q0[0], q2[1] - q0[1], q2[2] - q0[2])
                n1 = (u[1] * s[2] - u[2] * s[1], u[2] * s[0] - u[0] * s[2], u[0] * s[1] - u[1] * s[0])
                l0 = (n0[0] ** 2 + n0[1] ** 2 + n0[2] ** 2) ** 0.5; l1 = (n1[0] ** 2 + n1[1] ** 2 + n1[2] ** 2) ** 0.5
                if l1 < 1e-9 or (l0 > 1e-12 and n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2] < min_dot * l0 * l1):
                    ok = False; break
                e2 = max(u[0] ** 2 + u[1] ** 2 + u[2] ** 2, s[0] ** 2 + s[1] ** 2 + s[2] ** 2,
                         (q2[0] - q1[0]) ** 2 + (q2[1] - q1[1]) ** 2 + (q2[2] - q1[2]) ** 2)
                if l1 / 2 < 0.02 * e2:
                    ok = False; break
                if fld is not None:
                    for (cx, cy, cz) in (((q0[0] + q1[0] + q2[0]) / 3, (q0[1] + q1[1] + q2[1]) / 3, (q0[2] + q1[2] + q2[2]) / 3),
                                         ((q0[0] + q1[0]) / 2, (q0[1] + q1[1]) / 2, (q0[2] + q1[2]) / 2),
                                         ((q1[0] + q2[0]) / 2, (q1[1] + q2[1]) / 2, (q1[2] + q2[2]) / 2),
                                         ((q2[0] + q0[0]) / 2, (q2[1] + q0[1]) / 2, (q2[2] + q0[2]) / 2)):
                        if abs(fld(cx, cy, cz)) > tol * 1.5:
                            ok = False; break
                    if not ok:
                        break
            if not ok:
                break
        if not ok:
            continue
        for f in shared:
            alive_f[f] = False
            for v in Fl[f]:
                vf[v].discard(f)
        alive -= 2
        for f in vf[b]:
            t = Fl[f]; t[t.index(b)] = a; vf[a].add(f)
        vf[b] = set(); alive_v[b] = False
        P[a] = list(x); Qs[a] = q; Ws[a] += Ws[b]; ver[a] += 1
        for nb in nbrs(a):
            qn = Qs[nb]
            c2, _ = _opt([q[i] + qn[i] for i in range(10)], P[a], P[nb])
            heapq.heappush(heap, (c2 / (Ws[a] + Ws[nb]) * 3, a, nb, ver[a], ver[nb]))
    Fo = np.array([Fl[i] for i in range(nf) if alive_f[i]], np.int64)
    Vn = np.array(P)
    used = np.unique(Fo)
    remap = -np.ones(nv, np.int64); remap[used] = np.arange(len(used))
    return Vn[used], remap[Fo]
