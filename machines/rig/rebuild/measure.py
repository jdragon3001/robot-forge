"""Steps 3 and 4: millimetres from the printed markers, then the distance to the true object.

scale(out)    (Apple's rebuild only; dense.py works in mm from the start) the marker corners seen in the photos + the solver's own camera poses -> corners in the solver's space -> similarity to
              the printed sheet. The true mesh plays no part. Writes rebuilt.ply (mm) and scale.json.
compare(...)  RIGID alignment only (turn and shift, no scaling), then distances both ways. Points that lie nearer to the flat mat than
              to the object belong to the mat and are left out; of the true surface only the foot it stands on is left out.
              That rule is for Apple's meshes, which hold the mat. It also hides a filled-in underside, so all_mean_mm counts every rebuilt point but the true
              foot: the honest number for dense.py, whose mesh holds no mat.
`uv run --no-sync python -m machines.rig.rebuild.measure <out folder> [apple]`"""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np, trimesh
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from ..testobject import markers, HERE

TRUE = HERE / "proof/owl_true.ply"


def similarity(a, b):
    """s, R, t with s R a + t = b (Umeyama)."""
    ca, cb = a.mean(0), b.mean(0); A, B = a - ca, b - cb; U, S, Vt = np.linalg.svd(B.T @ A / len(a)); D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt; s = np.trace(np.diag(S) @ D) / (A ** 2).sum() * len(a); return s, R, cb - s * R @ ca


def triangulate(rows, f, k1):
    """rows: [(camera R, centre, pixel offsets/size)] -> point and residuals in pixels of the full frame."""
    A, b = np.zeros((3, 3)), np.zeros(3); ds = []
    for R, C, uv in rows:
        r2 = (uv ** 2).sum() / f ** 2; x = uv / f * (1 - k1 * r2); d = R @ np.array([x[0], -x[1], -1.0]); d /= np.linalg.norm(d); P = np.eye(3) - np.outer(d, d); A += P; b += P @ C; ds.append(d)
    X = np.linalg.solve(A, b); res = []
    for R, C, uv in rows: q = R.T @ (X - C); res.append(f * np.array([-q[0] / q[2], q[1] / q[2]]) - uv * (1 - k1 * (uv ** 2).sum() / f ** 2))
    return X, np.array(res)


def scale(out):
    out = Path(out); seen = json.loads((out / "markers.json").read_text()); poses = json.loads((out / "poses.json").read_text()); rows = {}
    for n, v in seen.items():
        if n not in poses: continue
        R = Rotation.from_quat(poses[n]["q_xyzw"]).as_matrix(); C = np.array(poses[n]["t"]); W, H = v["size"]
        for k, c in v["corners"].items():
            for j, p in enumerate(c): rows.setdefault((int(k), j), []).append((R, C, np.array(p) - ((W - 1) / 2, (H - 1) / 2)))
    rows = {k: r for k, r in rows.items() if len(r) >= 4}; f0 = next(iter(seen.values()))["f_px"]
    fun = lambda x: np.concatenate([triangulate(r, x[0] * f0, x[1])[1].ravel() for r in rows.values()])
    fit = least_squares(fun, [1.0, 0.0], loss="soft_l1", diff_step=1e-3); f, k1 = fit.x[0] * f0, fit.x[1]                 # the solver refines the lens but does not tell us: find it back
    known = {i: q for i, _, q in markers()}; pts = {}
    for k, r in rows.items():
        X, e = triangulate(r, f, k1); keep = np.linalg.norm(e, axis=1) < 3 * np.median(np.linalg.norm(e, axis=1)) + .3
        if keep.sum() >= 4: pts[k] = triangulate([a for a, g in zip(r, keep) if g], f, k1)[0]
    a = np.array(list(pts.values())); b = np.array([np.r_[known[k][j], 0] for k, j in pts]); s, R, t = similarity(a, b); e = np.linalg.norm(s * a @ R.T + t - b, axis=1)
    files = sorted((out / "model").rglob("*.obj")); m = trimesh.load(files[0], process=False, force="mesh"); m = trimesh.Trimesh(m.vertices, m.faces, process=False); m.merge_vertices(merge_tex=True, merge_norm=True)
    m.apply_transform(np.block([[s * R, t[:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])); r = np.linalg.norm(m.vertices[:, :2], axis=1); keep = (r < 68) & (m.vertices[:, 2] > -4) & (m.vertices[:, 2] < 125)
    m.update_faces(keep[m.faces].all(1)); m.remove_unreferenced_vertices(); m.export(out / "rebuilt.ply")
    j = dict(photos_used=len(poses), photos_given=len(seen), corners=len(pts), marker_fit_mm=round(float(np.sqrt((e ** 2).mean())), 4), scale_uncertainty_pct=round(float(100 * np.sqrt((e ** 2).mean() / len(e)) / np.sqrt((b ** 2).sum(1).mean())), 4),
             reprojection_px=round(float(np.median(np.abs(fun(fit.x)))), 3), focal_ratio=round(float(fit.x[0]), 5), k1=round(float(k1), 5), mm_per_unit=float(s), faces=len(m.faces))
    (out / "scale.json").write_text(json.dumps(j, indent=1)); print(j); return m, j


def surface(m, n, seed=0): p, f = trimesh.sample.sample_surface(m, n, seed=seed); return np.asarray(p), np.asarray(f)


class Target:
    """Exact distance to a mesh: nearest samples pick the triangles, then point to triangle."""
    def __init__(s, m, n=900_000): s.m = m; s.p, s.f = surface(m, n); s.t = cKDTree(s.p)
    def __call__(s, x, k=6):
        _, i = s.t.query(x, k=k, workers=4); tri = s.m.triangles[s.f[i]]; q = trimesh.triangles.closest_point(tri.reshape(-1, 3, 3), np.repeat(x, k, 0)).reshape(len(x), k, 3); d = np.linalg.norm(q - x[:, None], axis=2); j = d.argmin(1); r = np.arange(len(x))
        return d[r, j], q[r, j], s.f[i[r, j]]


def compare(rebuilt, true=None, n=60_000, align=True):
    true = true if true is not None else trimesh.load(TRUE); T = Target(true); x, _ = surface(rebuilt, n, 1); M = np.eye(4)
    def owned(x, d): return d < np.abs(x[:, 2])                                         # nearer to the object than to the mat plane z = 0
    if align:
        for _ in range(25):
            y = x[::6] @ M[:3, :3].T + M[:3, 3]; d, q, f = T(y); g = owned(y, d) & (d < max(3 * np.median(d), .3)); nrm = true.face_normals[f[g]]; y, q = y[g], q[g]
            J = np.c_[np.cross(y, nrm), nrm]; e = ((q - y) * nrm).sum(1); v = np.linalg.lstsq(J, e, rcond=None)[0]; D = np.eye(4); D[:3, :3] = Rotation.from_rotvec(v[:3]).as_matrix(); D[:3, 3] = v[3:]; M = D @ M
            if np.abs(v).max() < 1e-6: break
    y = x @ M[:3, :3].T + M[:3, 3]; d, _, _ = T(y); g = owned(y, d); every = d[~((y[:, 2] < .3) & (d < .3))]; d = d[g]
    p, f = surface(true, n, 2); up = ~((p[:, 2] < .05) & (true.face_normals[f][:, 2] < -.9)); p = p[up]; r2 = rebuilt.copy(); r2.apply_transform(M); b, _, _ = Target(r2, 500_000)(p)
    size = lambda z: float(np.percentile(z, 99.8) - np.percentile(z, .2))
    return dict(all_mean_mm=round(float(every.mean()), 4), all_p95_mm=round(float(np.percentile(every, 95)), 4), mean_mm=round(float(d.mean()), 4), p95_mm=round(float(np.percentile(d, 95)), 4), max_mm=round(float(d.max()), 3), back_mean_mm=round(float(b.mean()), 4), back_p95_mm=round(float(np.percentile(b, 95)), 4),
                coverage_1mm=round(float((b < 1).mean()), 4), mat_points_left_out=round(float(1 - g.mean()), 3), contact_left_out=round(float(1 - up.mean()), 3), scale_error_pct=round(100 * (best_scale(y[g], T) - 1), 3),
                align_turn_deg=round(float(np.degrees(Rotation.from_matrix(M[:3, :3]).magnitude())), 3), align_shift_mm=round(float(np.linalg.norm(M[:3, 3])), 3))


def best_scale(y, T):
    """Only reported, never used: the size the rebuild would need to fit the truth best."""
    y = y[::4]; s = 1.0; o = np.array([0, 0, 0.])
    for _ in range(12):
        x = y * s; d, q, f = T(x); g = d < max(3 * np.median(d), .3); n = T.m.face_normals[f[g]]; J = np.c_[(x[g] * n).sum(1), n]; v = np.linalg.lstsq(J, ((q[g] - x[g]) * n).sum(1), rcond=None)[0]; s *= 1 + v[0]; y = y + v[1:] / s
        if abs(v[0]) < 1e-6: break
    return s


def keep(out, r):
    """Save this rebuild as the proof that checks/c8_rebuild.py measures again."""
    out = Path(out); p = json.loads((out.parent / "plan.json").read_text()); j = json.loads((out / "scale.json").read_text()); n = len(p["shots"]); trimesh.load(out / "rebuilt.ply").export(HERE / "proof/rebuilt.ply")
    s = dict(photos=n, heights=p["heights"], per=p["per"], res=p["res"], mat=p["mat"], detail="cpu" if j.get("method") == "cpu" else "medium", samples=p["spp"], seed=p["seed"], motor_errors=p["errors"])
    (HERE / "proof/result.json").write_text(json.dumps(dict(set=s, error=r, scale=j), indent=1)); print("kept as the proof")


if __name__ == "__main__":
    out = Path(sys.argv[1]); m = scale(out)[0] if "apple" in sys.argv else trimesh.load(out / "rebuilt.ply"); r = compare(m); (out / "error.json").write_text(json.dumps(r, indent=1)); print(json.dumps(r, indent=1))
    if "keep" in sys.argv: keep(out, r)
