"""Closed triangle-mesh primitives (for purchased/provisional hardware not supplied as STEP)."""
import numpy as np


def box(lo, hi):
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = np.array([[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
                  [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]])
    return V, F


def cylinder(p0, p1, r, n=32):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    ax = p1 - p0; L = np.linalg.norm(ax); ax /= L
    a = np.array([1, 0, 0.]) if abs(ax[0]) < 0.9 else np.array([0, 1, 0.])
    u = np.cross(ax, a); u /= np.linalg.norm(u); v = np.cross(ax, u)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.outer(np.cos(t), u) * r + np.outer(np.sin(t), v) * r
    V = np.vstack([p0 + ring, p1 + ring, p0, p1])
    F = []
    c0, c1 = 2 * n, 2 * n + 1
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + i], [j, n + j, n + i], [c0, j, i], [c1, n + i, n + j]]
    return V, np.array(F)


def hexprism(p0, p1, af):
    return cylinder(p0, p1, af / np.sqrt(3), n=6)


def merge(parts):
    Vs, Fs, o = [], [], 0
    for V, F in parts:
        Vs.append(V); Fs.append(F + o); o += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def transform(V, T):
    return V @ T[:3, :3].T + T[:3, 3]
