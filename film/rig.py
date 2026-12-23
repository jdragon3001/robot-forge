"""What the film knows about a machine: items, points, poses, the exploded layout and cameras that frame by themselves.
Metres, z up. Every item matrix carries design-pose world points to where they are in the shot."""
from __future__ import annotations
import collections, json, re
from pathlib import Path
import numpy as np, trimesh
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parent.parent
MM = 1e-3
unit = lambda v: np.asarray(v, float) / max(np.linalg.norm(v), 1e-12)


def ease(x): x = np.clip(x, 0, 1); return x * x * x * (x * (6 * x - 15) + 10)


def trans(v): T = np.eye(4); T[:3, 3] = v; return T


def rot(axis, a, about=(0, 0, 0)):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(unit(axis) * a).as_matrix(); c = np.asarray(about, float); T[:3, 3] = c - T[:3, :3] @ c
    return T


class Rig:
    def __init__(self, name):
        self.name = name; self.dir = ROOT / "machines" / name / "build"
        self.d = json.loads((self.dir / "machine.json").read_text()); p = self.dir / "robot.json"
        self.robot = json.loads(p.read_text()) if p.exists() else {"joints": [j["name"] for j in self.d["joints"]]}
        p = self.dir / "bom.json"; self.bom = json.loads(p.read_text()) if p.exists() else None
        self.items = self.d["items"]; self.n = len(self.items); self.idx = {i["name"]: k for k, i in enumerate(self.items)}
        self.links = self.d["links"]; self.joint_of = {j["child"]: j for j in self.d["joints"]}; self.root = self.d["root"]
        sc = trimesh.load(self.dir / "machine.glb"); pts = collections.defaultdict(list)
        for g in sc.graph.nodes_geometry:
            T, geo = sc.graph[g]; pts[g.rsplit("|", 1)[0]].append(trimesh.transform_points(sc.geometry[geo].vertices, T))
        self.pts = []
        for i in self.items:
            v = np.vstack(pts[i["name"]])
            try: v = trimesh.convex.convex_hull(v).vertices
            except Exception: pass
            if len(v) > 160: v = v[np.linspace(0, len(v) - 1, 160).astype(int)]
            self.pts.append(np.asarray(v, float))
        self.lo = np.array([p.min(0) for p in self.pts]); self.hi = np.array([p.max(0) for p in self.pts]); self.c = (self.lo + self.hi) / 2
        self.screw = np.array([i["kind"] == "screw" for i in self.items]); self.step = np.array([i["step"] for i in self.items])
        self.link = [i["link"] for i in self.items]
        self.origin = np.asarray(self.d.get("meta", {}).get("root_origin", (0, 0, 0)), float) * MM
        self.stand_q = {**self.d.get("stand", {})}
        P = self.world(self.pose(self.stand_q)); lo, hi = P.min(0), P.max(0)
        self.home = trans([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
        self.size = hi - lo; self.R = float(np.linalg.norm(self.size) / 2)       # half diagonal: the unit of every distance

    # ---- poses
    def fk(self, q=None):
        q = q or {}; T = {self.root: np.eye(4)}
        for l in self.links[1:]:
            j = self.joint_of[l]; T[l] = T[j["parent"]] @ rot(j["axis"], q.get(j["name"], 0.0), np.asarray(j["origin"], float) * MM)
        return T

    def pose(self, q=None, root=None):
        T = self.fk(q); r = np.eye(4) if root is None else root
        return np.array([r @ T[l] for l in self.link])

    def standing(self, q=None): return self.pose(self.stand_q if q is None else {**self.stand_q, **q}, self.home)

    def world(self, M, only=None):
        ks = range(self.n) if only is None else only
        return np.vstack([self.pts[k] @ M[k][:3, :3].T + M[k][:3, 3] for k in ks])

    def track(self, npz):
        """Recorded physics -> (t, item matrices [F,N,4,4], root positions)."""
        z = np.load(npz); names = self.robot["joints"]; out = []; root = []
        for p, w, q in zip(z["root_pos"], z["root_quat"], z["q"]):
            T = np.eye(4); T[:3, :3] = Rot.from_quat([w[1], w[2], w[3], w[0]]).as_matrix(); T[:3, 3] = p; T = T @ trans(-self.origin)
            out.append(self.pose(dict(zip(names, map(float, q))), T)); root.append(T)
        return np.asarray(z["t"], float), np.array(out), np.array(root)

    # ---- exploded view
    def way(self, k):
        """Unit direction in which an item leaves (link frame)."""
        i = self.items[k]; v = np.asarray(i["explode"], float)
        if np.linalg.norm(v) < 1e-6: v = np.asarray(i["insert"][0], float)
        return unit(v) if np.linalg.norm(v) > 1e-6 else np.zeros(3)

    def layout(self, M0, gap=0.10, rounds=200):
        """Offsets (world, m) which pull every item clear of every other, parts of one limb staying together."""
        if hasattr(self, "_lay"): return self._lay
        R, off = self.R, np.zeros((self.n, 3)); body = [k for k in range(self.n) if not self.screw[k]]
        P = [self.pts[k] @ M0[k][:3, :3].T + M0[k][:3, 3] for k in range(self.n)]; C = np.array([(p.min(0) + p.max(0)) / 2 for p in P])
        rootk = [k for k in body if self.link[k] == self.root] or body; mid = np.mean([C[k] for k in rootk], 0)
        out = {self.root: np.zeros(3)}
        for l in self.links[1:]:                                       # each limb moves out along the ground
            ks = [k for k in body if self.link[k] == l]; par = out[self.joint_of[l]["parent"]]
            c = np.mean([C[k] for k in ks], 0) - mid if ks else np.zeros(3); c[2] *= 0.15
            out[l] = par + (unit(c) * 0.30 * R if np.linalg.norm(c) > 0.05 * R else 0)
        W = np.array([M0[k][:3, :3] @ self.way(k) for k in range(self.n)]); rank = collections.defaultdict(int)
        for k in sorted(body, key=lambda k: (self.step[k], k)):
            key = (self.link[k], tuple(np.round(W[k]).astype(int))); rank[key] += 1
            off[k] = out[self.link[k]] + W[k] * R * (0.16 + 0.17 * rank[key])
            if k == rootk[0] or np.allclose(W[k], 0): off[k] = out[self.link[k]]
        g = gap * R
        for _ in range(rounds):                                        # push overlapping neighbours apart
            hit = False
            for a in range(len(body)):
                for b in range(a + 1, len(body)):
                    i, j = body[a], body[b]; li, hi_, lj, hj = P[i].min(0) + off[i], P[i].max(0) + off[i], P[j].min(0) + off[j], P[j].max(0) + off[j]
                    o = np.minimum(hi_, hj) - np.maximum(li, lj) + g
                    if (o <= 0).any(): continue
                    hit = True; mv, st = (j, i) if (self.step[j], j) > (self.step[i], i) else (i, j)
                    rel = C[mv] + off[mv] - C[st] - off[st]; d = W[mv]
                    if d @ rel < -0.2 * np.linalg.norm(rel) or not d.any(): ax = int(np.argmin(o)); d = np.eye(3)[ax] * (1 if rel[ax] >= 0 else -1)
                    off[mv] += d * 0.05 * R
            if not hit: break
        for k in np.flatnonzero(self.screw):
            i = self.items[k]; j = self.idx.get((i.get("joins") or [None])[0]); base = off[j] if j is not None else out[self.link[k]]
            off[k] = base + W[k] * R * (0.17 + 0.05 * ((k * 7) % 5) / 5)
        self._lay = off; return off

    def order(self):
        """Taking apart: last step first, screws before the parts which they hold."""
        return sorted(range(self.n), key=lambda k: (-self.step[k], not self.screw[k], -k))

    # ---- flat lay
    def groups(self):
        """Same things together: [(label, kind, [item index])], big to small, screws last."""
        g = collections.OrderedDict()
        for k, i in enumerate(self.items):
            key = ("s", i.get("size_code")) if i["kind"] == "screw" else ("b", i["part"] or i["name"]) if i["kind"] != "printed" else ("p", re.sub(r"(^|_)(fl|fr|rl|rr|bl|br|hl|hr|l|r|left|right|front|back|\d+|[lr]\d)(?=_|$)", "", i["name"]).strip("_") or i["name"], *np.round(np.sort(i["size"]) / 1.5))
            g.setdefault(key, []).append(k)
        area = lambda ks: np.prod(np.sort(self.hi[ks[0]] - self.lo[ks[0]])[1:])
        return [(k[1], {"s": "screw", "b": "bought", "p": "printed"}[k[0]], v) for k, v in sorted(g.items(), key=lambda x: ("pbs".index(x[0][0]), -area(x[1])))]

    def flat(self, aspect=1.5, gap=None):
        """Every piece lying on the floor in tidy blocks. -> matrices, [(label, kind, ks, lo xy, hi xy)]"""
        gap = gap or 0.055 * self.R; M = [None] * self.n; blocks = []
        for label, kind, ks in self.groups():
            tiles = []
            for k in ks:
                e = self.hi[k] - self.lo[k]; ax = np.argsort(e)            # thin side up, long side along y
                up = np.eye(3)[ax[0]]; lng = np.eye(3)[ax[2]]
                if kind == "screw": up = -np.asarray(self.items[k]["axis"], float); up = unit(up); lng = up; up = unit(np.cross(lng, [0.3, 0.5, 0.8]))
                Rm = np.array([np.cross(lng, up), lng, up])
                if np.linalg.det(Rm) < 0: Rm[0] *= -1
                p = self.pts[k] @ Rm.T; lo, hi = p.min(0), p.max(0); tiles.append((k, Rm, lo, hi - lo))
            w, h = max(t[3][0] for t in tiles), max(t[3][1] for t in tiles); g = gap * (0.45 if kind == "screw" else 0.8); n = len(ks)
            cols = min(range(1, n + 1), key=lambda c: abs(np.log((c * (w + g)) / (np.ceil(n / c) * (h + g)) / 1.7)) + 0.6 * (c * int(np.ceil(n / c)) - n) / n)
            rows = int(np.ceil(n / cols)); blocks.append((label, kind, tiles, cols, rows, w, h, g, cols * (w + g) - g, rows * (h + g) - g))
        best = None
        for W in np.linspace(max(b[8] for b in blocks), sum(b[8] + gap * 2 for b in blocks), 80):   # shelves of blocks
            rows, cur, x = [], [], 0
            for b in blocks:
                if cur and x + b[8] > W: rows.append(cur); cur, x = [], 0
                cur.append(b); x += b[8] + 2 * gap
            rows.append(cur); H = sum(max(b[9] for b in r) + 2.6 * gap for r in rows); Wr = max(sum(b[8] + 2 * gap for b in r) for r in rows)
            s = max(Wr / aspect, H)
            if best is None or s < best[0]: best = (s, rows, Wr, H)
        _, rows, Wr, H = best; y = H / 2; info = []
        for r in rows:
            h = max(b[9] for b in r); free = Wr - sum(b[8] for b in r); sp = free / len(r); x = -Wr / 2 + sp / 2
            for label, kind, tiles, cols, nr, w, hh, g, bw, bh in r:
                y0 = y - (h - bh) / 2
                for n, (k, Rm, lo, e) in enumerate(tiles):
                    cx = x + (n % cols) * (w + g) + w / 2; cy = y0 - (n // cols) * (hh + g) - hh / 2
                    T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = [cx - lo[0] - e[0] / 2, cy - lo[1] - e[1] / 2, -lo[2]]; M[k] = T
                info.append((label, kind, [t[0] for t in tiles], (x, y0 - bh), (x + bw, y0))); x += bw + sp
            y -= h + 2.6 * gap
        return np.array(M), info


# ---- cameras. A camera is a dict: target, az, el (degrees), dist, lens (mm on a 36 mm wide film), roll
def basis(az, el):
    a, e = np.radians(az), np.radians(el); back = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])   # from target to camera
    right = np.array([-np.sin(a), np.cos(a), 0]); return right, np.cross(back, right), back


def fit(P, az, el, lens=70, box=(-0.8, 0.8, -0.8, 0.8), res=(1920, 1080), zoom=1.0):
    """Camera from this side which puts all points inside box (x0, x1, y0, y1; -1..1 of the picture)."""
    r, u, b = basis(az, el); X, Y, Z = P @ r, P @ u, P @ b; f = lens / 18.0; fy = f * res[0] / res[1]; c = P.mean(0)
    # inside the box: x0 <= f (X-ex)/(ez-Z) <= x1, the same for y. Smallest ez, then centre.
    def need(V, ff, a0, a1):   # e >= V - a1 (ez-Z)/ff ; e <= V - a0 (ez-Z)/ff
        A = V + a1 * Z / ff; B = V + a0 * Z / ff; ez = (A.max() - B.min()) * ff / (a1 - a0)
        return ez, A.max(), a1 / ff, B.min(), a0 / ff
    nx, ny = need(X, f, box[0], box[1]), need(Y, fy, box[2], box[3]); ez = max(nx[0], ny[0], Z.max() + 1e-3)
    mid = lambda n: ((n[1] - n[2] * ez) + (n[3] - n[4] * ez)) / 2
    eye = r * mid(nx) + u * mid(ny) + b * ez; d = max((eye - c) @ b, 1e-3)
    return dict(target=eye - b * d, az=az, el=el, dist=d / zoom, lens=lens, roll=0.0)


def cam_path(keys, F, fps=30, smooth=True):
    """keys: [(second, camera)] -> per frame [eye3, quat wxyz, lens]. Eased, no stops at the keys in between."""
    from scipy.interpolate import PchipInterpolator
    t = np.array([k[0] for k in keys], float); V = np.array([[*k[1]["target"], k[1]["az"], k[1]["el"], np.log(k[1]["dist"]), k[1]["lens"], k[1].get("roll", 0)] for k in keys], float)
    x = np.arange(F) / fps
    if len(keys) == 1: V = np.repeat(V, F, 0)
    else: V = PchipInterpolator(t, V, axis=0)(np.clip(x, t[0], t[-1]))
    out = []
    for v in V:
        r, u, b = basis(v[3], v[4]); a = np.radians(v[7]); r, u = r * np.cos(a) + u * np.sin(a), u * np.cos(a) - r * np.sin(a)
        q = Rot.from_matrix(np.array([r, u, b]).T).as_quat(); out.append([*(v[:3] + b * np.exp(v[5])), q[3], q[0], q[1], q[2], v[6]])
    return np.array(out)


def project(P, cam, res):
    """World points -> pixels, for one row of cam_path."""
    Rm = Rot.from_quat([cam[4], cam[5], cam[6], cam[3]]).as_matrix(); L = (np.atleast_2d(P) - cam[:3]) @ Rm; s = cam[7] / 36 * res[0]
    return np.c_[res[0] / 2 + s * L[:, 0] / -L[:, 2], res[1] / 2 - s * L[:, 1] / -L[:, 2]]
