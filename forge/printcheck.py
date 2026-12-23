"""Can this mesh be printed? Every test takes a trimesh in mm and returns a dict of plain values."""
from __future__ import annotations
import numpy as np, trimesh
from . import rules as R

BED_TOUCH = 0.05      # mm: a downward face this close to the lowest point lies on the bed
CORNER = 0.97         # cosine: a ray that leaves through a face not nearly parallel to its start ran into an edge, not a wall


def sound_solid(mesh):
    """One closed body with a positive volume and faces that all look outward. Closed bubbles inside a body are allowed
    and counted as voids (Sesame's own files have them); a second separate body is not."""
    why = []; voids = 0; bodies = 0
    if len(mesh.faces) == 0: return dict(ok=False, why=["empty mesh"], bodies=0, voids=0, volume=0.0)
    if not mesh.is_watertight: why.append("open: the surface has holes")
    if not mesh.is_winding_consistent: why.append("faces disagree about which side is out")
    for s in mesh.split(only_watertight=False):
        if s.is_watertight and s.volume < 0: voids += 1
        else: bodies += 1
    if bodies > 1: why.append(f"{bodies} separate bodies")
    vol = float(mesh.volume)
    if not vol > 0: why.append("volume is not positive")
    return dict(ok=not why, why=why, bodies=bodies, voids=voids, volume=round(vol, 2))


def fits_bed(mesh, printer="Bambu X1C", margin=R.BED_MARGIN, up=(0, 0, 1)):
    """Does it lie inside the printable area less the margin, at any turn about the vertical? turn_deg is the first one that works."""
    m = laid(mesh, up); xy = m.convex_hull.vertices[:, :2]; bx, by, bz = R.BED[printer]; lx, ly = bx - 2 * margin, by - 2 * margin
    x, y, z = map(float, m.extents); turn = None; why = []
    for d in range(0, -180, -3):   # this way a long bar leaves the X1C's blocked front-left corner free
        c, s = np.cos(np.radians(d)), np.sin(np.radians(d)); w, l = np.ptp(xy @ np.array([[c, s], [-s, c]]), axis=0)
        if w <= lx and l <= ly: turn = d; break
    if turn is None: why.append(f"{x:.0f} x {y:.0f} mm does not fit {lx:.0f} x {ly:.0f} at any turn")
    if z > bz: why.append(f"{z:.0f} mm is taller than {bz:.0f}")
    return dict(ok=not why, why=why, size=[round(x, 1), round(y, 1), round(z, 1)], turn_deg=turn)


def laid(mesh, up=(0, 0, 1)):
    """A copy turned so `up` is +z, standing on z = 0 with its middle at x = y = 0."""
    m = mesh.copy(); u = np.asarray(up, float)
    m.apply_transform(trimesh.geometry.align_vectors(u / np.linalg.norm(u), (0, 0, 1)))
    lo, hi = m.bounds; m.apply_translation((-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
    return m


def overhang_report(mesh, up=(0, 0, 1), max_deg=R.MAX_OVERHANG_DEG):
    """share = part of the surface that hangs more than max_deg from vertical and is off the bed. Bridges are not
    recognised, so a flat pocket roof counts here even when it would print; the slicer has the last word."""
    u = np.asarray(up, float); u /= np.linalg.norm(u)
    h = mesh.triangles_center @ u; z0 = float((mesh.vertices @ u).min()); down = -(mesh.face_normals @ u)
    bed = (down > 0.99) & (h < z0 + BED_TOUCH)
    hang = (down > np.sin(np.radians(max_deg)) + 1e-6) & ~bed; area = mesh.area_faces
    return dict(share=round(float(area[hang].sum() / area.sum()), 4), area=round(float(area[hang].sum()), 1), bed_area=round(float(area[bed].sum()), 1),
                height=round(float(np.ptp(mesh.vertices @ u)), 1), faces=np.flatnonzero(hang))


def best_orientation(mesh, n=24):
    """(up, report): the way up with little overhang, a good foot on the bed and little height. Tries the largest flat
    sides of the convex hull plus the six axes."""
    hull = mesh.convex_hull; g = {}
    for nrm, a in zip(np.round(hull.face_normals, 2), hull.area_faces): g[tuple(nrm + 0.0)] = g.get(tuple(nrm + 0.0), 0) + a
    downs = [np.array(k) for k in sorted(g, key=g.get, reverse=True)[:n]] + [s * e for e in np.eye(3) for s in (1.0, -1.0)]
    best = None
    for d in downs:
        up = -d / np.linalg.norm(d); r = overhang_report(mesh, up)
        foot = max(r["bed_area"], 1.0) ** 0.5   # overhang, plus a price for height and for a small foot; the weights [GUESS]
        cost = r["area"] + 0.2 * r["height"] * mesh.area ** 0.5 + 0.01 * mesh.area * r["height"] / foot   # give the poses Sesame's makers show
        if best is None or cost < best[0] - 1e-6: best = (cost, up, r)
    return tuple(float(x) for x in np.round(best[1], 4) + 0.0), best[2]


def min_wall(mesh, n=3000, seed=0):
    """Thinnest wall seen by rays shot inward from n surface points. Only rays that leave through a face nearly parallel
    to the one they entered count: near an edge the distance goes to zero without any thin wall being there.
    `mm` is the 0.5 % quantile, so one odd triangle does not fail a part; `least` is the true minimum of the sample."""
    pts, fid = trimesh.sample.sample_surface(mesh, n, seed=seed)
    nrm = mesh.face_normals[fid]; hit, ray, tri = mesh.ray.intersects_location(pts - nrm * 1e-3, -nrm, multiple_hits=False)
    d = np.linalg.norm(hit - pts[ray], axis=1); ok = (np.einsum("ij,ij->i", mesh.face_normals[tri], -nrm[ray]) > CORNER) & (d > 5e-3)
    if not ok.any(): return dict(ok=True, mm=None, least=None, at=None, thin_share=0.0)
    d, p = d[ok], pts[ray][ok]; q = float(np.quantile(d, 0.005)); k = int(np.argmin(d))
    return dict(ok=q >= R.MIN_WALL - 0.02, mm=round(q, 2), least=round(float(d[k]), 2), at=[round(float(x), 1) for x in p[k]],
                thin_share=round(float((d < R.MIN_WALL - 0.02).sum() / n), 4))
