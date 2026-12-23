"""The free path from photos to a mesh in mm: no graphics card, no Apple framework, nothing to build. Runs on Linux and macOS.

1. mask.py has found the printed markers and a first camera pose per photo, in the frame of the printed sheet (mm, z = 0 is the sheet).
2. bundle()   SIFT points on object and sheet join the photos; all poses, one focal length and one lens bend are refined together. The
              marker corners stay nailed to where they are printed: that is where the millimetres come from, and nothing else.
3. sweep      for every photo and pixel, the depth at which the neighbouring photos look the same (normalised correlation of small windows).
              First over all depths at half size, then at full size close to the surface found so far, which also tilts the windows with it.
4. fuse()     depths that at least two other photos confirm are averaged in a voxel grid (signed distance); the surface is where it crosses 0.
The object stands on the sheet, so the grid is closed there with a flat foot at z = 0.
`uv run --no-sync --with opencv-contrib-python python -m machines.rig.rebuild.dense <photos> <out> [length in mm of the printed 100 mm line]`"""
from __future__ import annotations
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
import numpy as np
from ..capture import ROI, outline
from ..testobject import markers

JOBS = int(os.environ.get("RIG_JOBS", 6)); FLIP = np.diag([1., -1, -1, 1])
BOX = np.array([[-ROI["obj_r"] - 2, -ROI["obj_r"] - 2, 0.], [ROI["obj_r"] + 2, ROI["obj_r"] + 2, ROI["obj_h"] + 2]])   # mm: where the object can be


def exp(w):
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(w).as_matrix()


# ---------------------------------------------------------------- 2: poses
def project(X, R, t, f, k1, c):
    """X (n,3), R (n,3,3), t (n,3) -> pixels and Jacobians by (turn, shift, focal, bend) and by point. OpenCV axes: z forward, y down."""
    Y = np.einsum("nij,nj->ni", R, X); Z = Y + t; x, y = Z[:, 0] / Z[:, 2], Z[:, 1] / Z[:, 2]; r2 = x * x + y * y; d = 1 + k1 * r2; n = len(X); iz = 1 / Z[:, 2]
    p = np.c_[f * d * x, f * d * y] + c
    A = np.empty((n, 2, 2)); A[:, 0, 0] = f * (d + 2 * k1 * x * x); A[:, 0, 1] = A[:, 1, 0] = f * 2 * k1 * x * y; A[:, 1, 1] = f * (d + 2 * k1 * y * y)
    B = np.zeros((n, 2, 3)); B[:, 0, 0] = B[:, 1, 1] = iz; B[:, 0, 2] = -x * iz; B[:, 1, 2] = -y * iz; Jt = A @ B
    S = np.zeros((n, 3, 3)); S[:, 0, 1], S[:, 0, 2], S[:, 1, 0], S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = Y[:, 2], -Y[:, 1], -Y[:, 2], Y[:, 0], Y[:, 1], -Y[:, 0]      # d(exp(w) Y)/dw = -[Y]x
    return p, np.concatenate([Jt @ S, Jt], 2), np.stack([np.c_[d * x, d * y], np.c_[f * r2 * x, f * r2 * y]], 2), Jt @ R


def adjust(P, f, k1, c, X, fixed, cam, pt, uv, rounds=25, huber=1.0):
    """Levenberg-Marquardt over poses, focal length, bend and free points. fixed: points that are printed on the sheet."""
    from scipy.sparse import bsr_matrix, csr_matrix
    P = P.copy(); X = X.copy(); m = len(P); n = len(X); lam = 1e-3; nc = 6 * m + 2
    def err(P, f, k1, X): p, Jc, Jg, Jp = project(X[pt], P[cam, :3, :3], P[cam, :3, 3], f, k1, c); return p - uv, Jc, Jg, Jp
    def cost(e): r = np.linalg.norm(e, axis=1); return np.where(r < huber, r * r, 2 * huber * r - huber ** 2).sum()
    e, Jc, Jg, Jp = err(P, f, k1, X); now = cost(e); free = ~fixed[pt]
    for _ in range(rounds):
        w = np.minimum(1, huber / np.maximum(np.linalg.norm(e, axis=1), 1e-9)); J = np.concatenate([Jc, Jg], 2); H = np.zeros((nc, nc)); g = np.zeros(nc)      # 8 columns per observation: its photo's 6, then the 2 shared ones
        ix = np.c_[6 * cam[:, None] + np.arange(6), np.broadcast_to(np.arange(6 * m, nc), (len(cam), 2))]; JJ = np.einsum("nki,nkj,n->nij", J, J, w)
        np.add.at(H, (ix[:, :, None], ix[:, None, :]), JJ); np.add.at(g, ix, np.einsum("nki,nk,n->ni", J, e, w))
        V = np.zeros((n, 3, 3)); b = np.zeros((n, 3)); np.add.at(V, pt[free], np.einsum("nki,nkj,n->nij", Jp, Jp, w)[free]); np.add.at(b, pt[free], np.einsum("nki,nk,n->ni", Jp, e, w)[free])
        W = np.einsum("nki,nkj,n->nij", J, Jp, w); o = np.flatnonzero(free)
        Ws = csr_matrix((W[o].ravel(), (np.repeat(ix[o], 3, 1).ravel(), (3 * pt[o][:, None, None] + np.broadcast_to(np.arange(3), (len(o), 8, 3))).ravel())), (nc, 3 * n))
        while True:
            Vi = np.linalg.inv(V + (lam * np.trace(V, axis1=1, axis2=2)[:, None, None] / 3 + 1e-9) * np.eye(3)); S = H + np.diag(lam * np.diag(H) + 1e-9); q = g.copy()
            WV = Ws @ bsr_matrix((Vi, np.arange(n), np.arange(n + 1)), (3 * n, 3 * n)); S -= (WV @ Ws.T).toarray(); q -= WV @ b.ravel()                # every free point eliminated (Schur)
            d = -np.linalg.solve(S, q); r = b.copy(); np.add.at(r, pt[o], np.einsum("nij,ni->nj", W[o], d[ix[o]])); dX = -np.einsum("nij,nj->ni", Vi, r); dX[fixed] = 0
            P2 = P.copy()
            for i in range(m): D = exp(d[6 * i:6 * i + 3]); P2[i, :3, :3] = D @ P[i, :3, :3]; P2[i, :3, 3] = P[i, :3, 3] + d[6 * i + 3:6 * i + 6]
            new = err(P2, f + d[-2], k1 + d[-1], X + dX); c2 = cost(new[0])
            if c2 < now or lam > 1e6: break
            lam *= 8
        done = now - c2 < 1e-6 * now
        if c2 < now: P, f, k1, X, (e, Jc, Jg, Jp), now = P2, f + d[-2], k1 + d[-1], X + dX, new, c2; lam = max(lam / 6, 1e-9)
        if done: break
    return P, f, k1, X, np.linalg.norm(e, axis=1)


def near(P, lo, hi, k):
    """For each photo the k best partners: rays to the object's middle between lo and hi degrees apart, those nearest 18 degrees first."""
    mid = np.array([0, 0, 45.]); C = np.array([-p[:3, :3].T @ p[:3, 3] for p in P]); d = C - mid; d /= np.linalg.norm(d, axis=1)[:, None]; a = np.degrees(np.arccos(np.clip(d @ d.T, -1, 1))); np.fill_diagonal(a, 999)
    return [[int(j) for j in np.argsort(np.abs(x - 18)) if lo < x[j] < hi][:k] for x in a]


def bundle(photos, seen, log):
    import cv2
    names = sorted(seen); P = np.array([FLIP @ np.linalg.inv(np.array(seen[n]["cam"])) for n in names]); W, H = seen[names[0]]["size"]; f = float(seen[names[0]]["f_px"]); c = np.array([(W - 1) / 2, (H - 1) / 2]); kp, de = [], []
    sift = cv2.SIFT_create(nfeatures=3000, contrastThreshold=.02)
    for n in names:
        g = cv2.imread(str(Path(photos) / n), 0); m = np.zeros_like(g); q = outline(np.array(seen[n]["cam"]), np.eye(4), f, W, H).astype(np.float32); cv2.fillConvexPoly(m, cv2.convexHull(q).astype(np.int32), 255); k, d = sift.detectAndCompute(g, m)
        kp.append(np.array([x.pt for x in k])); d = np.sqrt(d / d.sum(1, keepdims=True)); de.append(d.astype(np.float32))
    base = np.cumsum([0] + [len(k) for k in kp]); up = np.arange(base[-1])
    def root(i):
        while up[i] != i: up[i] = up[up[i]]; i = up[i]
        return i
    K = np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1]]); Ki = np.linalg.inv(K); pairs = {tuple(sorted((i, j))) for i, x in enumerate(near(P, 3, 45, 8)) for j in x}; nm = 0
    for i, j in pairs:
        T = P[j] @ np.linalg.inv(P[i]); t = T[:3, 3]; E = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]) @ T[:3, :3]; F = Ki.T @ E @ Ki
        A = np.c_[kp[i], np.ones(len(kp[i]))].astype(np.float32) @ F.T.astype(np.float32); B = np.c_[kp[j], np.ones(len(kp[j]))].astype(np.float32); off = np.abs(A @ B.T) / np.hypot(A[:, 0], A[:, 1])[:, None]      # pixels from the line where the point must lie
        M = de[i] @ de[j].T; M[off > 4 * W / 1600 + 1] = -1; a = np.arange(len(M)); b = M.argmax(1); s1 = M[a, b].copy(); M[a, b] = -1; s2 = M.max(1); M[a, b] = s1; good = (M.argmax(0)[b] == a) & (s1 > .8) & (1 - s1 < .64 * (1 - s2))     # both ways, clearly better than the second
        for x, y in zip(a[good], b[good]): up[root(base[i] + x)] = root(base[j] + y); nm += 1
    own = np.repeat(np.arange(len(names)), np.diff(base)); allkp = np.vstack(kp); r = np.array([root(i) for i in range(base[-1])]); order = np.argsort(r, kind="stable"); X, cam, pt, uv = [], [], [], []
    for g in np.split(order, np.flatnonzero(np.diff(r[order])) + 1):
        if len(g) < 3 or len(set(own[g])) < len(g): continue                                       # at least three photos, never two points in one photo
        A = np.vstack([np.outer(q, M[2]) - M[:2] for q, M in ((((allkp[k] - c) / f), P[own[k]][:3]) for k in g)]); v = np.linalg.svd(A)[2][-1]; x = v[:3] / v[3]
        if np.hypot(*x[:2]) > 90 or not -5 < x[2] < 130: continue
        cam += own[g].tolist(); pt += [len(X)] * len(g); uv += allkp[g].tolist(); X.append(x)
    known = {i: q for i, _, q in markers()}; nx = len(X); mk = {}
    for a, n in enumerate(names):
        for i, q in seen[n]["corners"].items():
            for j, p in enumerate(q): cam.append(a); pt.append(nx + mk.setdefault((int(i), j), len(mk))); uv.append(p)
    X = np.array(X + [np.r_[known[i][j], 0] for i, j in mk]); fixed = np.arange(len(X)) >= nx; cam, pt, uv = np.array(cam), np.array(pt), np.array(uv); print(f"{nm} matches, {nx} joined points, {len(mk)} marker corners", flush=True)
    k1 = 0.0
    for cut in (6, 2.0, 1.2):                                                                      # drop what does not fit, then fit again
        P, f, k1, X, e = adjust(P, f, k1, c, X, fixed, cam, pt, uv, 6); ok = e < cut * max(1, W / 2400); cnt = np.bincount(pt[ok], minlength=len(X)); ok &= (cnt[pt] >= 3) | fixed[pt]; cam, pt, uv, e = cam[ok], pt[ok], uv[ok], e[ok]
    P, f, k1, X, e = adjust(P, f, k1, c, X, fixed, cam, pt, uv, 12); on = fixed[pt]
    # how well the marker corners, set free, fall back on the sheet: the honest error of the scale
    T = []; Q = []
    for k in np.unique(pt[on]):
        s = pt == k
        if s.sum() < 4: continue
        A = np.vstack([np.outer(q, M[2]) - M[:2] for q, M in zip(((uv[s] - c) / f) * (1 - k1 * (((uv[s] - c) / f) ** 2).sum(1, keepdims=True)), P[cam[s], :3])]); v = np.linalg.svd(A)[2][-1]; T.append(v[:3] / v[3]); Q.append(X[k])
    from .measure import similarity
    T, Q = np.array(T), np.array(Q); s, R, t = similarity(T, Q); d = np.sqrt(((T - Q) ** 2).sum(1).mean())
    log.update(photos_used=len(names), points=int((~fixed).sum()), rays=len(uv), corners=len(T), reprojection_px=round(float(np.median(e[~on])), 3), marker_px=round(float(np.median(e[on])), 3), focal_ratio=round(f / seen[names[0]]["f_px"], 5), k1=round(float(k1), 5),
               marker_fit_mm=round(float(d), 4), scale_from_free_markers=round(float(s), 6)); print(log, flush=True)
    used = np.unique(pt[~on]); return names, P, f, float(k1), c, X[used]


# ---------------------------------------------------------------- 3: depth per photo
_S = {}
def _open(path):
    """What every worker needs, loaded once per process."""
    if _S.get("path") != path:
        import cv2
        cv2.setNumThreads(1); d = dict(np.load(path, allow_pickle=False)); _S.clear(); _S.update(d, path=path, img={})
    return _S


def _image(k, half):
    """Grey photo without lens bend, cut to where the object can be; its matrix; its mask."""
    import cv2
    S = _S
    if (k, half) not in S["img"]:
        f, c = float(S["f"]), S["c"]; g = cv2.imread(str(S["photos"]) + "/" + str(S["names"][k]), 0); H, W = g.shape; K = np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1]]); g = cv2.undistort(g, K, np.array([float(S["k1"]), 0, 0, 0, 0]))
        q = outline(np.linalg.inv(FLIP @ S["P"][k]), np.eye(4), f, W, H); m = np.zeros_like(g); cv2.fillConvexPoly(m, cv2.convexHull(q.astype(np.float32)).astype(np.int32), 1); x0, y0 = np.clip(q.min(0).astype(int) - 8, 0, None); x1, y1 = np.minimum(q.max(0).astype(int) + 8, (W, H))
        g, m = g[y0:y1, x0:x1].astype(np.float32), m[y0:y1, x0:x1]; K = K.copy(); K[0, 2] -= x0; K[1, 2] -= y0
        if half: h, w = g.shape; h -= h % 2; w -= w % 2; g = cv2.resize(g[:h, :w], (w // 2, h // 2), interpolation=cv2.INTER_AREA); m = m[:h:2, :w:2]; K[:2] /= 2; K[0, 2] -= .25; K[1, 2] -= .25
        S["img"][k, half] = g, K, m.astype(bool)
    return S["img"][k, half]


def _rays(K, shape): y, x = np.mgrid[:shape[0], :shape[1]].astype(np.float32); return np.stack([(x - K[0, 2]) / K[0, 0], (y - K[1, 2]) / K[1, 1], np.ones_like(x)]).astype(np.float32)


def _score(k, half, depths, wins):
    """depths: depth maps, or plain numbers for whole planes. Returns, per window size and per depth, the mean of the better half of the neighbours' correlations."""
    import cv2
    S = _S; I, K, m = _image(k, half); ray = _rays(K, I.shape); Kr = np.linalg.inv(K); blur = lambda a, w: cv2.blur(a, (w, w), borderType=cv2.BORDER_REFLECT); I = I - I[m].mean(); N = []; ref = []
    for w in wins: mi = blur(I, w); ref.append((mi, np.maximum(blur(I * I, w) - mi * mi, 0)))
    nb = [j for j in S["nb"][k] if j >= 0][:4 if half else 6]; top = max(2, (len(nb) + 1) // 2); out = [[] for _ in wins]
    for j in nb: J, Kj, _ = _image(j, half); T = S["P"][j] @ np.linalg.inv(S["P"][k]); A = Kj @ T[:3, :3]; N.append((J - J.mean(), A, np.einsum("ij,jhw->ihw", A.astype(np.float32), ray), (Kj @ T[:3, 3])))
    for D in depths:
        s = [[] for _ in wins]
        for J, A, a, b in N:
            if np.isscalar(D): M = A @ Kr * D; M[:, 2] += b; G = cv2.warpPerspective(J, M, (I.shape[1], I.shape[0]), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=-1000)
            else: b = b.astype(np.float32); z = np.maximum(a[2] * D + b[2], 1); G = cv2.remap(J, (a[0] * D + b[0]) / z, (a[1] * D + b[1]) / z, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT, borderValue=-1000)
            GG, IG = G * G, I * G
            for n, (w, (mi, vi)) in enumerate(zip(wins, ref)): mg = blur(G, w); q = (blur(IG, w) - mi * mg) / cv2.sqrt(vi * cv2.max(blur(GG, w) - mg * mg, 0.0) + 9.0); q[mg < -300] = -1; s[n].append(q)
        for n, x in enumerate(s):
            for a in range(min(top, len(x) - 1)):                                             # the `top` best bubble to the front, much faster than a sort
                for b in range(len(x) - 1, a, -1): x[b - 1], x[b] = cv2.max(x[b - 1], x[b]), cv2.min(x[b - 1], x[b])
            t = x[0].copy()
            for y in x[1:top]: t += y
            out[n].append((t / top).astype(np.float32))
    return [np.array(o) for o in out], [v for _, v in ref], m


def _peak(V):
    """Best step, between-step position, its score."""
    b = V.argmax(0); i = np.clip(b, 1, len(V) - 2); t = lambda o: np.take_along_axis(V, (i + o)[None], 0)[0]; a, m, c = t(-1), t(0), t(1); den = a - 2 * m + c
    d = np.where(den < -1e-6, .5 * (a - c) / np.minimum(den, -1e-6), 0); return i + np.clip(d, -1, 1), V.max(0), (b > 0) & (b < len(V) - 1)


def sheet(P, K, shape):
    """Depth map of the printed sheet (the plane z = 0), and where it is."""
    r = np.einsum("ji,jhw->ihw", P[:3, :3], _rays(K, shape)); o = -P[:3, :3].T @ P[:3, 3]; t = -o[2] / np.minimum(r[2], -1e-6); return t.astype(np.float32), (r[2] < -1e-3) & (np.hypot(o[0] + t * r[0], o[1] + t * r[1]) < ROI["plate_r"] - 1)


def coarse(arg):
    path, k = arg; S = _open(path); I, K, _ = _image(k, True); P = S["P"][k]; b = np.array([[x, y, z, 1] for x in (-1, 1) for y in (-1, 1) for z in (0, 1)]) * (ROI["plate_r"] / 1.41, ROI["plate_r"] / 1.41, BOX[1, 2], 1); z = (b @ P.T)[:, 2]; a = np.radians(24)
    z0, z1 = z.min() - 3, z.max() + 3; n = int((1 / z0 - 1 / z1) * K[0, 0] * z.mean() * np.tan(a) / 1.0); inv = np.linspace(1 / z1, 1 / z0, n)               # steps of about one pixel in a neighbour 24 degrees away
    V, vi, m = _score(k, True, [float(1 / q) for q in inv], (9, 5)); D, s = np.zeros(I.shape), np.zeros(I.shape)
    for U, v, least in zip(V, vi, (.7, .75)):                                              # the small window only where the large one straddles an edge
        i, sc, ok = _peak(U); ok &= m & (sc > least) & (v > 6) & (D == 0); D = np.where(ok, 1 / np.interp(i, np.arange(n), inv), D); s = np.where(ok, sc, s)
    t, disc = sheet(P, K, I.shape)                                                          # the sheet is seen at a slant, so it gets its own guess; seeing it proves that the air above it is empty
    for U in _score(k, True, [t], (9, 5))[0]: ok = disc & m & (U[0] > np.maximum(s, .75)); D = np.where(ok, t, D); s = np.where(ok, U[0], s)
    np.savez(Path(path).parent / f"d0_{k}.npz", D=D.astype(np.float32), s=s.astype(np.float32), K=K); return float((D > 0).mean())


def fine(arg):
    path, k, half, reach, step, win = arg; S = _open(path); I, K, m = _image(k, half); G = np.load(Path(path).parent / "grid.npz"); D0, cos = raycast(G["sdf"], G["lo"], float(G["h"]), S["P"][k], K, I.shape); off = np.arange(-reach, reach + 1e-6, step, np.float32); t, disc = sheet(S["P"][k], K, I.shape); mat = (D0 == 0) & disc; D0 = np.where(mat, t, D0); cos = np.where(mat, .5, cos); base = np.where(D0 > 0, D0, 300).astype(np.float32)
    (V,), (vi,), _ = _score(k, half, (base + np.float32(o) for o in off), (win,)); i, s, ok = _peak(V); D = base + np.interp(i, np.arange(len(off)), off); D[~(ok & m & (D0 > 0) & (s > .6) & (vi > 6) & (cos > .15))] = 0
    np.savez(Path(path).parent / f"d1_{k}.npz", D=D.astype(np.float32), s=(s * cos).astype(np.float32), K=K); return float((D > 0).sum() / max(1, (D0 > 0).sum()))


def raycast(sdf, lo, h, P, K, shape):
    """Depth map of the grid's surface seen from one photo, and the cosine between ray and surface."""
    from scipy.ndimage import map_coordinates
    r = _rays(K, shape).reshape(3, -1).T @ P[:3, :3]; o = -P[:3, :3].T @ P[:3, 3]; hi = lo + h * (np.array(sdf.shape) - 1); q = np.where(np.abs(r) < 1e-9, 1e-9, r); a, b = (lo - o) / q, (hi - o) / q; t0, t1 = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
    D = np.zeros(len(r), np.float32); C = np.zeros(len(r), np.float32); act = np.flatnonzero(t1 > t0); t = t0[act].copy(); last = np.full(len(act), 1.0); lt = t.copy(); at = lambda i, t: map_coordinates(sdf, ((o + r[i] * t[:, None] - lo) / h).T, order=1, mode="nearest")
    while len(act):
        v = at(act, t); hit = (v <= 0) & (last > 0); i = act[hit]; w = last[hit] / np.maximum(last[hit] - v[hit], 1e-9); th = lt[hit] + (t[hit] - lt[hit]) * w; D[i] = th
        x = (o + r[i] * th[:, None] - lo) / h; g = np.stack([map_coordinates(sdf, (x + e).T, order=1, mode="nearest") - map_coordinates(sdf, (x - e).T, order=1, mode="nearest") for e in np.eye(3)], 1); C[i] = np.abs((g * r[i]).sum(1)) / np.maximum(np.linalg.norm(g, axis=1) * np.linalg.norm(r[i], axis=1), 1e-9)
        lt, last = t, v; t = t + np.maximum(np.abs(v) * .7, .35 * h); keep = ~hit & (t < t1[act]); act, t, last, lt = act[keep], t[keep], last[keep], lt[keep]
    return D.reshape(shape), C.reshape(shape)


# ---------------------------------------------------------------- 4: one surface from all depths
def confirm(D, K, P, nb, tol, need=2):
    """Keep a depth only where `need` other photos have the same surface point."""
    out = []
    for k in range(len(D)):
        y, x = np.nonzero(D[k]); z = D[k][y, x]; X = np.c_[(x - K[k][0, 2]) / K[k][0, 0] * z, (y - K[k][1, 2]) / K[k][1, 1] * z, z]; X = (X - P[k][:3, 3]) @ P[k][:3, :3]; n = np.zeros(len(z), int)
        for j in nb[k]:
            if j < 0: continue
            Y = X @ P[j][:3, :3].T + P[j][:3, 3]; u = np.round(Y[:, 0] / Y[:, 2] * K[j][0, 0] + K[j][0, 2]).astype(int); v = np.round(Y[:, 1] / Y[:, 2] * K[j][1, 1] + K[j][1, 2]).astype(int); h, w = D[j].shape; g = (u >= 0) & (v >= 0) & (u < w) & (v < h); d = np.zeros(len(z)); d[g] = D[j][v[g], u[g]]; n += (d > 0) & (np.abs(d - Y[:, 2]) < tol)
        q = np.zeros_like(D[k]); g = n >= need; q[y[g], x[g]] = z[g]; out.append(q)
    return out


def fuse(D, Sc, K, P, h, tr, prior=None):
    """Signed distance grid, mm. prior: the grid from the rough pass; only voxels near its surface are measured again."""
    from scipy.ndimage import map_coordinates
    lo = BOX[0] + (0, 0, h / 2); n = np.ceil((BOX[1] - lo) / h).astype(int) + 1; ax = [lo[i] + h * np.arange(n[i]) for i in range(3)]
    if prior is None: X = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3); near_ = np.arange(len(X)); old = None
    else:
        g = np.meshgrid(*[(a - l) / prior[2] for a, l in zip(ax, prior[1])], indexing="ij"); old = map_coordinates(prior[0], g, order=1, mode="nearest", output=np.float32).ravel(); near_ = np.flatnonzero(np.abs(old) < tr + 1); i = np.array(np.unravel_index(near_, n)).T; X = lo + h * i
    s, w, free, back = (np.zeros(len(X), np.float32) for _ in range(4))
    for d, c, k, p in zip(D, Sc, K, P):
        Y = (X @ p[:3, :3].T + p[:3, 3]).astype(np.float32); u = np.round(Y[:, 0] / Y[:, 2] * k[0, 0] + k[0, 2]).astype(np.int32); v = np.round(Y[:, 1] / Y[:, 2] * k[1, 1] + k[1, 2]).astype(np.int32); g = np.flatnonzero((u >= 0) & (v >= 0) & (u < d.shape[1]) & (v < d.shape[0])); z = d[v[g], u[g]]; a = z > 0; g, z = g[a], z[a]
        e = z - Y[g, 2]; free[g] += e > tr; back[g] += e < -tr; b = np.abs(e) <= tr; q = np.maximum(c[v[g[b]], u[g[b]]], .05) ** 2; s[g[b]] += e[b] * q; w[g[b]] += q
    hit = w > (.5 if prior is None else .3); val = np.where(hit, s / np.maximum(w, 1e-6), tr)
    if prior is None: val = np.where(hit & (free < 3 + 2 * w), val, np.where((free >= 2) | (back < 3), tr, -tr)); out = val.reshape(n)
    else: val = np.where(hit & (free < 2 + 2 * w), val, np.where(free >= 2, np.maximum(old[near_], .3 * h), old[near_])); old[near_] = val; out = old.reshape(n)
    foot = int(np.ceil((.7 - lo[2]) / h)); out[:, :, :foot] = out[:, :, foot:foot + 1]                # the last .7 mm above the sheet: straight down
    return out.astype(np.float32), lo, h


def tidy(g, blur):
    """One solid: smooth by `blur` voxels, no floating crumbs, no bubbles inside."""
    from scipy.ndimage import gaussian_filter, label
    s, lo, h = g; s = gaussian_filter(s, blur) if blur else s; L, n = label(s < 0)
    if n > 1: big = np.bincount(L.ravel())[1:].argmax() + 1; s = np.where((s < 0) & (L != big), .5 * h, s)
    L, n = label(s >= 0); air = L[0, 0, -1]; s = np.where((s >= 0) & (L != air), -.5 * h, s).astype(np.float32)
    for _ in range(50):                                                                    # where solid meets solid only along an edge the net would fold: fill it, so the mesh is closed
        bad = np.zeros(s.shape, bool); i = s < 0
        for a, b in ((0, 1), (0, 2), (1, 2)):
            at = lambda x, y: tuple(slice(x, s.shape[k] - 1 + x) if k == a else slice(y, s.shape[k] - 1 + y) if k == b else slice(None) for k in range(3)); p, q, r, t = i[at(0, 0)], i[at(1, 1)], i[at(0, 1)], i[at(1, 0)]
            bad[at(0, 1)] |= p & q & ~r & ~t; bad[at(0, 0)] |= r & t & ~p & ~q
        if not bad.any(): break
        s[bad] = -.05 * h
    return s, lo, h


def surface_net(g):
    """Triangles of the zero surface: one point per crossed voxel, one square per crossed edge. The grid gets a floor at z = 0."""
    s, lo, h = g; s = np.pad(s, 1, constant_values=1.0); lo = lo - h; n = np.array(s.shape); ins = s < 0; c = np.zeros(n - 1, np.float32); p = np.zeros((*(n - 1), 3), np.float32); cor = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)]); sl = lambda o: tuple(slice(a, m - 1 + a) for a, m in zip(o, n))
    for a in cor:
        for ax in range(3):
            if a[ax]: continue
            b = a.copy(); b[ax] = 1; u, v = s[sl(a)], s[sl(b)]; x = (u < 0) != (v < 0); t = np.where(x, u / np.where(x, u - v, 1), 0); c += x
            for q in range(3): p[..., q] += np.where(x, t if q == ax else a[q], 0)
    cell = c > 0; idx = np.full(n - 1, -1); idx[cell] = np.arange(cell.sum()); V = (p[cell] / c[cell][:, None] + np.argwhere(cell)) * h + lo; F = []
    for ax in range(3):
        o = [slice(1, m - 1) for m in n]; o2 = list(o); o[ax] = slice(0, n[ax] - 1); o2[ax] = slice(1, n[ax]); A, B = ins[tuple(o)], ins[tuple(o2)]; e = np.argwhere(A != B); f = A[tuple(e.T)]; e[:, [i for i in range(3) if i != ax]] += 1; b, d = [(1, 2), (2, 0), (0, 1)][ax]; db, dd = np.eye(3, dtype=int)[b], np.eye(3, dtype=int)[d]
        q = np.stack([idx[tuple(x.T)] for x in (e - db - dd, e - dd, e, e - db)], 1); q[~f] = q[~f][:, ::-1]; F += [q[:, [0, 1, 2]], q[:, [0, 2, 3]]]
    import trimesh
    V[:, 2] = np.where(V[:, 2] < h * .6, 0, V[:, 2]); m = trimesh.Trimesh(V, np.vstack(F), process=False); return m


def run(photos, out, line=100.0):
    t0 = time.time(); photos, out = Path(photos), Path(out); seen = json.loads((out / "markers.json").read_text()); log = dict(method="cpu", photos_given=len(list(photos.glob("*.jpg")))); T = lambda: round(time.time() - t0)
    w = out / "dense"; w.mkdir(exist_ok=True); sc = w / "scene.npz"; path = str(sc); fresh = lambda f, than: f.exists() and f.stat().st_mtime > than.stat().st_mtime      # stopped half way: finished steps are kept
    if fresh(sc, out / "markers.json"): z = np.load(sc); names, P, nb = [str(n) for n in z["names"]], z["P"], z["nb"]; log = json.loads(str(z["log"]))
    else:
        names, P, f, k1, c, pts = bundle(photos, seen, log); log["s_poses"] = T(); nb = near(P, 6, 38, 6); nb = np.array([x + [-1] * (6 - len(x)) for x in nb]); np.savez(sc, photos=str(photos), names=np.array(names), P=P, f=f, k1=k1, c=c, nb=nb, pts=pts, log=json.dumps(log, default=float))
    with ProcessPoolExecutor(JOBS, mp_context=get_context("spawn")) as ex:
        def load(tag, tol): z = [np.load(w / f"{tag}_{k}.npz") for k in range(len(names))]; K = [a["K"] for a in z]; return confirm([a["D"] for a in z], K, P, nb, tol), [a["s"] for a in z], K
        list(ex.map(coarse, [(path, k) for k in range(len(names)) if not fresh(w / f"d0_{k}.npz", sc)])); D, S, K = load("d0", 2.0); print(f"{T()} s: rough depths, confirmed by other photos, for {np.mean([(d > 0).mean() for d in D]):.0%} of the pixels", flush=True)
        g = tidy(fuse(D, S, K, P, 1.0, 3.0), 1.0); surface_net(g).export(out / "rough.ply")
        for half, reach, step, win, h, tol, blur in ((True, 4.0, .4, 7, .8, 1.2, .8), (False, 1.2, .15, 11, .5, .6, .7), (False, .6, .1, 9, .4, .35, .6)):
            np.savez(w / "grid.npz", sdf=g[0], lo=g[1], h=g[2]); got = list(ex.map(fine, [(path, k, half, reach, step, win) for k in range(len(names))])); D, S, K = load("d1", tol); g = tidy(fuse(D, S, K, P, h, 3.0 if half else 1.5, g), blur); surface_net(g).export(out / f"pass_{h}.ply"); print(f"{T()} s: within {reach} mm, {np.mean(got):.0%} of the surface pixels measured", flush=True)
    m = surface_net(g); m.apply_scale(line / 100); m.export(out / "rebuilt.ply"); log.update(faces=len(m.faces), watertight=bool(m.is_watertight), mm_per_unit=1.0, printed_line_mm=line, scale_uncertainty_pct=round(abs(log["scale_from_free_markers"] - 1) * 100, 4), s_total=T(), jobs=JOBS); (out / "scale.json").write_text(json.dumps(log, indent=1, default=float)); print(log); return m


if __name__ == "__main__":
    a = sys.argv
    if not (Path(a[2]) / "markers.json").exists(): from .mask import run as mask; mask(a[1], a[2])
    run(a[1], a[2], float(a[3]) if len(a) > 3 else 100.0)
