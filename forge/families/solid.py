"""Small solid-modelling kit on manifold3d: exact booleans in milliseconds, always watertight. Units mm."""
from __future__ import annotations
import math
import numpy as np, trimesh, manifold3d as mf

M = mf.Manifold
CS = mf.CrossSection
SEG = 48


def box(x0, x1, y0, y1, z0, z1): return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def frame(origin=(0, 0, 0), x=(1, 0, 0), z=(0, 0, 1)):
    """4x4: local x, z (y = z cross x) placed in the world."""
    x, z = np.asarray(x, float), np.asarray(z, float); x = x / np.linalg.norm(x); z = z / np.linalg.norm(z)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, origin
    return T


def put(s, T): return s.transform(np.asarray(T, float)[:3, :4])


def along(axis):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    return a, ((1, 0, 0) if abs(a[0]) < .9 else (0, 1, 0))


def cyl(p, axis, r, length, r2=None, seg=SEG):
    """Cylinder or cone from point p along axis."""
    a, h = along(axis); x = np.cross(h, a)
    return put(M.cylinder(length, r, r if r2 is None else r2, seg), frame(p, x, a))


def ball(c, r, s=(1, 1, 1), seg=SEG): return M.sphere(r, seg).scale(s).translate(c)


def rrect(w, h, r, n=8):
    """Rounded rectangle polygon, w along x, h along y, always 4(n+1) points."""
    r = min(r, w / 2 - 1e-3, h / 2 - 1e-3); p = []
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for i in range(n + 1):
            a = math.pi / 2 * (k + i / n); p.append((sx * (w / 2 - r) + r * math.cos(a), sy * (h / 2 - r) + r * math.sin(a)))
    return np.array(p)


def supere(a, b, p=2.5, n=96):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False); c, s = np.cos(t), np.sin(t)
    return np.c_[a * np.sign(c) * np.abs(c) ** (2 / p), b * np.sign(s) * np.abs(s) ** (2 / p)]


def loft(rings):
    """rings: [(Nx2 points, z)], z rising, every ring star-shaped about its mean and with the same N."""
    n = len(rings[0][0]); v = np.concatenate([np.c_[p, np.full(n, z)] for p, z in rings]); k = len(rings)
    c0, c1 = np.r_[rings[0][0].mean(0), rings[0][1]], np.r_[rings[-1][0].mean(0), rings[-1][1]]
    v = np.vstack([v, c0, c1]); i = np.arange(n); j = (i + 1) % n; f = []
    for r in range(k - 1): a, b = r * n, (r + 1) * n; f += [np.c_[a + i, a + j, b + j], np.c_[a + i, b + j, b + i]]
    f += [np.c_[np.full(n, k * n), j, i], np.c_[np.full(n, k * n + 1), (k - 1) * n + i, (k - 1) * n + j]]
    m = M(mf.Mesh(np.asarray(v, np.float32), np.asarray(np.concatenate(f), np.uint32)))
    assert m.status() == mf.Error.NoError and m.volume() > 0, "loft is not a sound solid"
    return m


def prism(pts, z0, z1, c0=0.0, c1=0.0):
    """Straight-sided solid on a polygon, edges chamfered by c0 (bottom) and c1 (top); chamfers need a convex polygon."""
    cs = pts if isinstance(pts, CS) else CS([np.asarray(pts, float)])
    if cs.area() < 0: cs = CS([np.asarray(pts, float)[::-1]])
    s = [cs.extrude(z1 - z0 - c0 - c1).translate((0, 0, z0 + c0))]
    for c, z in ((c0, z0), (c1, z1 - .01)):
        if c: s.append(cs.offset(-c, mf.JoinType.Miter).extrude(.01).translate((0, 0, z)))
    return M.batch_hull(s) if len(s) > 1 else s[0]


def slab(w, d, h, r, c0=.5, c1=.8, at=(0, 0, 0)): return prism(rrect(w, d, r), 0, h, c0, c1).translate(at)


def hull(*s): return M.batch_hull(list(s))


def union(s):
    s = list(s); return M.batch_boolean(s, mf.OpType.Add) if s else M()


def mirror_y(s): return s.mirror((0, 1, 0))


def tm(s):
    """Manifold -> trimesh, dropping crumbs a boolean may leave."""
    parts = s.decompose()
    if len(parts) > 1:
        big = max(p.volume() for p in parts); s = union(p for p in parts if p.volume() > max(1.0, big * 1e-4))
    s = s.simplify(0.004); g = s.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3].astype(float), np.asarray(g.tri_verts), process=False)


_cache = {}


def bought(key, make, tol=.06):
    """Mesh of a build123d solid once per key (in its local frame)."""
    if key not in _cache:
        from ..assembly import to_mesh, to_manifold
        _cache[key] = to_manifold(to_mesh(make(), tol))
    return _cache[key]
