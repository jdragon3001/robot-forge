"""The storyboard: every shot as numbers (item matrices, camera, lights, mood, sounds, words) for any machine."""
from __future__ import annotations
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation as Rot
from . import faces as FC
from .rig import FPS, Rig, basis, cam_path, ease, fit, unit, MM

MOOD = {m: i for i, m in enumerate(FC.MOODS)}


def pack(M):
    """[F,N,4,4] -> [F,N,7] location + quaternion wxyz without sign flips."""
    F, N = M.shape[:2]; q = Rot.from_matrix(M[..., :3, :3].reshape(-1, 3, 3)).as_quat().reshape(F, N, 4)[..., [3, 0, 1, 2]]
    for f in range(1, F): q[f] *= np.where((q[f] * q[f - 1]).sum(-1, keepdims=True) < 0, -1, 1)
    return np.concatenate([M[..., :3, 3], q], -1)


def about(turn, c, move, M0):
    """Turn a resting matrix about the point c, then move it: [F,4,4]."""
    A = turn.as_matrix(); O = np.tile(np.eye(4), (len(A), 1, 1)); O[:, :3, :3] = A @ M0[:3, :3]; O[:, :3, 3] = A @ (M0[:3, 3] - c) + c + move; return O


def ramp(t, a, b, lo=0.0, hi=1.0): return lo + (hi - lo) * ease((t - a) / max(b - a, 1e-6))
def plural(n, s): return f"{n} {s}" + ("" if n == 1 else "s")


class Film:
    def __init__(self, name):
        self.rig = r = Rig(name); self.shots, self.data = [], {}; self.R = r.R; self.M0 = r.standing(); self.P0 = r.world(self.M0); self.mid = (self.P0.min(0) + self.P0.max(0)) / 2
        self.faces = FC.find(r); self.big = [k for k in range(r.n) if not r.screw[k]]

    def add(self, name, M, cam, focus, fstop=8.0, mood="open", hub=None, lights=None, words=(), sounds=(), layers=0.0, rod=None):
        F = len(M); C = np.asarray(cam); focus = np.broadcast_to(focus, (F, 3)); back = Rot.from_quat(C[:, [4, 5, 6, 3]]).as_matrix()[:, :, 2]
        C = np.c_[C, np.maximum(((C[:, :3] - focus) * back).sum(1), 0.01), np.broadcast_to(fstop, F)]
        md = np.full(F, MOOD["open"])
        for t0, t1, m in ([(0, 1e6, mood)] if isinstance(mood, str) else mood): md[int(t0 * FPS):int(min(t1 * FPS, F))] = MOOD[m]
        self.data |= {f"{name}.items": pack(M), f"{name}.cam": C, f"{name}.mood": md, f"{name}.hub": np.broadcast_to(np.zeros(3) if hub is None else hub, (F, 3)).copy()}
        for k, v in (lights or {}).items(): self.data[f"{name}.light.{k}"] = np.broadcast_to(np.asarray(v, float), F).copy()
        if rod is not None: self.data[f"{name}.rod"] = rod
        b = back[len(back) // 2]; turn = float(np.arctan2(b[1], b[0]))      # the lamps stand where this shot's camera wants them
        self.shots.append(dict(name=name, F=F, turn=turn, words=list(words), sounds=list(sounds), layers=layers))

    def still(self, s): return np.repeat(self.M0[None], int(s * FPS), 0)

    def front(self):
        if self.faces: k, c, u, v = self.faces[0]; return (self.M0[k] @ np.r_[c, 1])[:3]
        return self.mid

    # ---- 1
    def reveal(self, s=5.0):
        d = self.rig.d; F = int(s * FPS); t = np.arange(F) / FPS; b = (-0.62, 0.86, -0.72, 0.66)
        cam = cam_path([(0, fit(self.P0, 52, 7, 70, b, zoom=1.12)), (s, fit(self.P0, 26, 13, 70, b))], F)
        on = ramp(t, 1.5, 3.6); L = dict(rimL=1.1 * ramp(t, 0.2, 2.0), rimR=0.9 * ramp(t, 0.8, 2.6), top=0.1 * ramp(t, 0.3, 1.5) + 0.9 * on, key=on, fill=on)
        self.add("1_reveal", self.still(s), cam, self.front(), 9, mood=[(0, 1.9, "blink"), (1.9, 3.7, "open"), (3.7, 3.82, "blink"), (3.82, 99, "open")], lights=L,
                 words=[(2.0, s - 0.15, [["Meet ", ""], [d["title"] + ".", "a"]], "title")], sounds=[(0.2, "swell", 1), (1.9, "chirp", 1)])

    # ---- 2
    def close(self):
        r, R = self.rig, self.R; js = [j for j in r.d["joints"] if j.get("servo")]
        if self.faces:
            s = 2.8; F = int(s * FPS); k, c, u, v = self.faces[0]; M = self.M0[k][:3, :3]; c = self.front(); u, v = M @ u, M @ v; n = unit(np.cross(u, v))
            az, el = np.degrees(np.arctan2(n[1], n[0])), np.degrees(np.arcsin(n[2])); P = np.array([c + a * u + b * v for a in (-1, 1) for b in (-1, 1)]); bx = (-0.36, 0.36, -0.5, 0.5)
            cam = cam_path([(0, fit(P, az + 24, el + 5, 85, bx)), (s, fit(P, az + 10, el + 1, 85, bx, zoom=1.10))], F)
            self.add("2a_face", self.still(s), cam, c, 14, mood=[(0, .9, "open"), (.9, 1.02, "blink"), (1.02, 1.7, "open"), (1.7, 99, "happy")], layers=1.0, lights=dict(key=0.55, fill=0.7, top=0.7), sounds=[(1.7, "chirp", 1)])
        if not js: return
        s = 4.0; F = int(s * FPS); t = np.arange(F) / FPS; l = max(r.links[1:], key=self.leaf); ch = []
        while l != r.root: ch.append(r.joint_of[l]); l = r.joint_of[l]["parent"]
        M = np.empty((F, r.n, 4, 4)); env = ramp(t, 0.2, 0.9) * (1 - ramp(t, s - 0.9, s - 0.1))
        for f in range(F):                     # the nearest limb flexes joint by joint, inside its own limits
            q = {}
            for n, j in enumerate(ch):
                q0 = r.stand_q.get(j["name"], 0); a = min(j["hi"] - q0, q0 - j["lo"], 0.55) * 0.85; q[j["name"]] = q0 + max(a, 0.0) * env[f] * np.sin(2 * np.pi * (t[f] - 0.2) / 1.75 + n * 1.35)
            M[f] = r.pose({**r.stand_q, **q}, r.home)
        ks = [k for k in range(r.n) if r.link[k] in {j["child"] for j in ch}]; P = np.vstack([r.world(M[f], ks) for f in range(0, F, 10)]); c = (P.min(0) + P.max(0)) / 2; az = np.degrees(np.arctan2(c[1], c[0])) if np.linalg.norm(c[:2]) > 0.1 * R else 30
        bx = (-0.42, 0.42, -0.88, 0.74); cam = cam_path([(0, fit(P, az + 48, 10, 85, bx)), (s, fit(P, az + 66, 15, 85, bx, zoom=1.08))], F); n = len(js)
        self.add("2b_joints", M, cam, c + 0.15 * R * basis(az, 15)[2], 9, lights=dict(key=0.85), layers=0.35, words=[(0.35, s - 0.15, [[f"{n} ", "a"], ["tiny motors." if n > 1 else "tiny motor.", ""]], "title"), (0.7, s - 0.15, [[f"{plural(len(r.links) - 1, 'moving link')}, {round(r.d['mass_g'])} grams", "g"]], "sub")],
                 sounds=[(0.25 + 0.875 * i, "servo", 0.8 if i % 2 else 1.0) for i in range(4)])

    def hold_all(self, M, keys, lens, box, mix, every=5, sig=9):
        """A camera that turns through (second, az, el) and always has every piece in the picture: it leaves early and comes in late."""
        F = len(M); ks = np.unique(np.r_[np.arange(0, F, every), F - 1]); kt, ka, ke = np.array(keys, float).T; az, el = (PchipInterpolator(kt, v)(np.clip(np.arange(F) / FPS, kt[0], kt[-1])) for v in (ka, ke)); T, D = [], []
        for f in ks: c = fit(self.rig.world(M[f]), az[f], el[f], lens, tuple(box(mix[f]))); T.append(c["target"]); D.append(c["dist"])
        n = max(3, int(24 / every)) | 1; pad = lambda v: gaussian_filter1d(v, sig / every * 1.6, axis=0, mode="nearest"); D = pad(maximum_filter1d(np.array(D), n)); T = pad(np.array(T))
        return cam_path([(f / FPS, dict(target=T[i], az=az[f], el=el[f], dist=D[i], lens=lens)) for i, f in enumerate(ks)], F)

    def leaf(self, l):
        """How near a limb is to the front left camera (picks the limb for the close-up)."""
        ks = [k for k in range(self.rig.n) if self.rig.link[k] == l]
        if not ks: return -9
        c = np.mean([(self.M0[k] @ np.r_[self.rig.c[k], 1])[:3] for k in ks], 0); return c[0] * 0.8 + c[1] - c[2] * 0.7

    # ---- 3
    def explode(self, out_s=3.2, hold=3.6, back=2.9, tail=0.8, head=0.3):
        r, R = self.rig, self.R; off = r.layout(self.M0); order = r.order(); s = head + out_s + hold + back + tail; F = int(s * FPS); t = np.arange(F) / FPS
        w = np.array([0.45 if r.screw[k] else 1.6 for k in order]); at = np.r_[0, np.cumsum(w)[:-1]] / w.sum(); dur, durb = 1.35, 0.72
        e = np.zeros((F, r.n)); land = []; start = {}
        for a, k in zip(at, order):
            t1 = start[k] = head + a * (out_s - dur + 0.6); t2 = head + out_s + hold + (1 - a) * (back - durb); x = np.clip((t - t2) / durb, 0, 1)
            e[:, k] = np.where(t < t2, ease((t - t1) / dur), 1 - ease(x * 0.62) / ease(0.62)); land.append((t2 + durb, k))       # home: gathers speed, snaps in
        lift_all = max(0.0, 0.16 * R - min((r.pts[k] @ self.M0[k][:3, :3].T + self.M0[k][:3, 3] + off[k])[:, 2].min() for k in range(r.n)))
        lift = lift_all * ramp(t, head, head + out_s * 0.8) * (1 - ramp(t, head + out_s + hold + back * 0.35, head + out_s + hold + back + 0.1))
        rng = np.random.default_rng(3); ph = rng.uniform(0, 2 * np.pi, (r.n, 4)); fr = rng.uniform(0.11, 0.2, (r.n, 4)); axs = Rot.random(r.n, random_state=3).as_rotvec(); C0 = np.array([(self.M0[k] @ np.r_[r.c[k], 1])[:3] for k in range(r.n)])
        nod = np.zeros(F)                      # the whole robot gives a little when a part lands
        for tl, k in land:
            if not r.screw[k]: u = np.clip(t - tl + 0.06, 0, None); nod -= 0.004 * R * np.exp(-u * 11) * np.sin(u * 42) * (u > 0)
        M = np.empty((F, r.n, 4, 4)); J = [r.idx.get((i.get("joins") or [None])[0]) for i in r.items]
        for k in range(r.n):
            i = r.items[k]; Rm = self.M0[k][:3, :3]; way = [Rm @ (np.asarray(p, float) * MM) for p in i["insert"][1:]][::-1]
            j = J[k] if r.screw[k] else None; own = off[k] - (off[j] if j is not None else 0); base = e[:, [j]] * off[j] if j is not None else 0
            pts = np.array([np.zeros(3), *[p for p in way if 1e-6 < np.linalg.norm(p) < 0.8 * np.linalg.norm(own)], own]); L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
            path = np.stack([np.interp(e[:, k] * L[-1], L, pts[:, a]) for a in range(3)], 1) if L[-1] > 0 else np.zeros((F, 3))
            if len(pts) > 2: path = gaussian_filter1d(path, 1.6, axis=0, mode="nearest")
            fl = e[:, k] ** 2; bob = np.stack([np.sin(2 * np.pi * fr[k, a] * t + ph[k, a]) for a in range(3)], 1) * [0.008, 0.008, 0.016] * R * fl[:, None]
            D = path + base + bob; D[:, 2] += lift + nod
            tilt = np.radians(7 if r.screw[k] else 3.5) * fl * np.sin(2 * np.pi * fr[k, 3] * t + ph[k, 3]); dist = np.linalg.norm(path, axis=1)
            if r.screw[k]: ax = -(Rm @ unit(i["axis"])); spin = 2 * np.pi * 5 * (1 - np.exp(-dist / (0.09 * R))) + 0.7 * np.cumsum(fl) / FPS
            turn = Rot.from_rotvec(unit(axs[k]) * tilt[:, None])
            if r.screw[k]: turn = turn * Rot.from_rotvec(ax * spin[:, None])
            M[:, k] = about(turn, C0[k], D, self.M0[k])
        tE = head + out_s; top = tE + hold; b0 = (-0.5, 0.8, -0.72, 0.60); b1 = (-0.88, 0.90, -0.88, 0.60)
        cam = self.hold_all(M, [(0, 34, 14), (tE * 0.85, 42, 15), (top, 74, 19), (s, 88, 15)], 60, lambda x: np.array(b0) * (1 - x) + np.array(b1) * x, ramp(t, head, tE) * (1 - ramp(t, top + 0.4, s)))
        ns = int(r.screw.sum()); np_ = r.n - ns; sounds = [(tl, "tick" if r.screw[k] else "snap", float(np.clip(np.prod(np.sort(r.hi[k] - r.lo[k])[1:]) ** 0.5 / (0.6 * R), 0.25, 1))) for tl, k in land]
        sounds += [(head, "whoosh", 1), *[(start[k] + 0.12, "tick", 0.3) for k in order if r.screw[k]]]
        foc = np.array([np.mean([(M[f, k] @ np.r_[r.c[k], 1])[:3] for k in self.big], 0) for f in range(F)]); count = [[f"{np_} ", "a"], ["parts.", ""]] + ([[f" {ns} ", "a"], ["screws." if ns != 1 else "screw.", ""]] if ns else [])
        self.add("3_explode", M, cam, foc, 16, lights=dict(top=1.1, key=0.9, fill=1.4), words=[(head + 0.5, tE + 1.4, [["Every ", ""], ["part.", "a"]], "title"), (tE + 1.7, top - 0.1, count, "title"), (top + 0.5, s - 0.1, [["Back in ", ""], ["order.", "a"]], "title")], sounds=sounds, mood=[(0, .3, "open"), (.3, s - .75, "blink"), (s - .75, 99, "happy")])

    # ---- 4, 5
    def take(self, file, t0, s):
        """A piece of recorded physics at the frame rate of the film."""
        t, M, root = self.rig.track(self.rig.dir / file); X = pack(M); F = int(s * FPS); u = np.clip(t0 + np.arange(F) / FPS, t[0], t[-1]); i = np.clip(np.searchsorted(t, u, "right") - 1, 0, len(t) - 2); a = ((u - t[i]) / (t[i + 1] - t[i]))[:, None, None]
        Y = X[i] * (1 - a) + X[i + 1] * a; q = Y[..., 3:] / np.linalg.norm(Y[..., 3:], axis=-1, keepdims=True); O = np.tile(np.eye(4), (F, X.shape[1], 1, 1)); O[..., :3, 3] = Y[..., :3]
        O[..., :3, :3] = Rot.from_quat(q[..., [1, 2, 3, 0]].reshape(-1, 4)).as_matrix().reshape(F, -1, 3, 3); return root, O

    def follow(self, M, keys, sig=14):
        """Camera keys made on the first pose, carried along by the smoothed path of the robot."""
        c = np.array([(lambda P: (P.min(0) + P.max(0)) / 2)(self.rig.world(m, self.big)) for m in M]); c = gaussian_filter1d(c, sig, axis=0, mode="nearest"); c[:, 2] = c[:, 2].mean(); C = cam_path(keys, len(M)); C[:, :3] += c - c[0]; return C, c

    def walk(self, s=7.0):
        t = np.load(self.rig.dir / "walk.npz")["t"]; t0 = min(0.6, max(0, t[-1] - s)); s = min(s, t[-1] - t0); root, M = self.take("walk.npz", t0, s); d = root[-1][:3, 3] - root[0][:3, 3]; far = float(np.linalg.norm(d[:2])); hd = np.degrees(np.arctan2(d[1], d[0]))
        P = self.rig.world(M[0]); b = (-0.45, 0.62, -0.62, 0.45); C, c = self.follow(M, [(0, fit(P, hd + 58, 5, 50, b)), (s * 0.55, fit(P, hd + 30, 8, 50, b)), (s, fit(P, hd + 14, 10, 50, b, zoom=1.12))])
        hub = c.copy(); hub[:, 2] = 0; sp = far / (t[-1] - t[0]) * 100
        self.add("4_walk", M, C, c, 7, hub=hub, words=[(0.5, s - 0.2, [["It ", ""], ["walks.", "a"]], "title"), (1.0, s - 0.2, [[f"{sp:.0f} cm/s in physics simulation", "g"]], "sub")], sounds=[(x, "servo", 0.55) for x in np.arange(0.1, s - 0.4, 0.42)] + [(x, "step", 0.6) for x in self.steps(M)], mood=[(0, 3, "open"), (3, 3.12, "blink"), (3.12, 99, "open")])

    def steps(self, M):
        """Times when a foot comes down (from the recording)."""
        r = self.rig; T = []
        for f in r.d.get("feet") or []:
            k = next((k for k in range(r.n) if r.link[k] == f["link"]), None)
            if k is None: continue
            z = np.array([(m[k] @ np.r_[np.asarray(f["pos"]) * MM, 1])[2] for m in M]) - f["r"] * MM; low = z < z.min() + 0.0015; T += [i / FPS for i in range(1, len(z)) if low[i] and not low[i - 1]]
        T = sorted(T); return [x for i, x in enumerate(T) if i == 0 or x - T[i - 1] > 0.08]

    def shove(self, s=4.6):
        z = np.load(self.rig.dir / "shove.npz"); t, root = z["t"], z["root_pos"]; v = gaussian_filter1d(np.gradient(root, axis=0) / np.gradient(t)[:, None], 1.0, axis=0); hz = 1 / np.median(np.diff(t)); lag = max(2, int(0.1 * hz)); v[: int(0.5 * hz)] = 0
        dv = (v[lag:] - v[:-lag])[:, :2]; i = int(np.argmax(np.linalg.norm(dv, axis=1))); tp = float(t[i] + 0.02); push = unit([*dv[i], 0]); t0 = max(0, tp - 1.25); s = min(s, t[-1] - t0); T, M = self.take("shove.npz", t0, s)
        fell = T[-1][2, 2] < 0.75; P = np.vstack([self.rig.world(M[0]), self.rig.world(M[-1])]); az0 = np.degrees(np.arctan2(push[1], push[0])); side = min((az0 + 62, az0 - 62), key=lambda a: abs((a + 180) % 360 - 180)); b = (-0.40, 0.70, -0.66, 0.55)
        C, c = self.follow(M, [(0, fit(P, side, 9, 60, b)), (s, fit(P, side + 10, 11, 60, b, zoom=1.12))], 20)
        ks = [k for k in self.big if self.rig.link[k] == self.rig.root]; F = len(M); im = (tp - t0) * FPS; f0 = int(im); rod = np.zeros((F, 7)); B = self.rig.world(M[f0], ks); zc = (B[:, 2].min() + B[:, 2].max()) / 2; mid = (B.min(0) + B.max(0)) / 2; near = B[np.abs(B[:, 2] - zc) < 0.35 * np.ptp(B[:, 2]) + 1e-3]; hit = mid + push * ((near - mid) @ push).min(); hit[2] = zc
        k0 = ks[0]; carried = np.array([((m[k0] @ np.linalg.inv(M[f0][k0]) @ np.r_[hit, 1])[:3] - hit) @ push for m in M]); f = np.arange(F); end = im + 0.13 * FPS       # touches, goes along for 0.13 s, pulls back
        x = np.where(f < im, -1.6 * self.R * (1 - ease(f / im)), np.where(f <= end, np.maximum(carried, 0), np.interp(end, f, np.maximum(carried, 0)) - 2.6 * self.R * ease((f - end) / (0.9 * FPS))))
        q = Rot.from_matrix(np.array([-push, np.cross([0, 0, 1], -push), [0, 0, 1]]).T).as_quat(); rod[:, :3] = hit + push * x[:, None]; rod[:, 3:] = q[[3, 0, 1, 2]]; hub = c.copy(); hub[:, 2] = 0; w = [(0.3, im / FPS + 0.3, [["Give it a ", ""], ["shove.", "a"]], "title")]
        if not fell: w.append((im / FPS + 0.75, s - 0.15, [["Still ", ""], ["standing.", "a"]], "title"))
        self.add("5_shove", M, C, c, 9, hub=hub, rod=rod, words=w, sounds=[(im / FPS, "thud", 1), (im / FPS + 0.08, "servo", 1), (im / FPS + 0.5, "servo", 0.6)], mood=[(0, im / FPS, "open"), (im / FPS, im / FPS + 1.1, "wide"), (im / FPS + 1.1, 99, "open" if fell else "happy")])

    # ---- 6
    def flatlay(self, s=5.6):
        r, R = self.rig, self.R; Mf, info = r.flat(1.35); F = int(s * FPS); t = np.arange(F) / FPS; M = np.empty((F, r.n, 4, 4)); sounds = []; tiles = [k for g in info for k in g[2]]; C1 = np.array([(Mf[k] @ np.r_[r.c[k], 1])[:3] for k in range(r.n)])
        w = np.array([0.35 if r.screw[k] else 1 for k in tiles]); at = 0.15 + 2.1 * np.r_[0, np.cumsum(w)[:-1]] / w.sum(); hide = np.zeros((F, r.n), bool)
        for a, k in zip(at, tiles):
            h = 1 - ease(np.clip((t - a) / 0.62, 0, 1) * 0.7) / ease(0.7); hide[:, k] = t < a - 0.02
            M[:, k] = about(Rot.from_rotvec(unit([0.4, 0.7, 0.2]) * 0.5 * h[:, None]), C1[k], np.array([0, 0, 1.3 * R]) * h[:, None], Mf[k])
            sounds.append((a + 0.56, "tick" if r.screw[k] else "snap", 0.3 if r.screw[k] else 0.5))
        P = r.world(Mf); b = (-0.30, 0.94, -0.90, 0.90); cam = cam_path([(0, fit(P, -90, 74, 70, b)), (s, fit(P, -90, 84, 70, b))], F); bom = r.bom; w = []
        if bom:
            miss = bom.get("missing_prices"); w = [(0.4, s - 0.15, [["All of it.", ""]], "title"), (0.6, s - 0.15, dict(to=bom["share_usd"], t0=0.6, t1=2.9), "price"), (3.0, s - 0.15, [["for the parts with a known price" if miss else f"parts used in one robot, with {bom['printed_g']:.0f} g of filament", "g"]], "sub3")]
        self.add("6_flatlay", M, cam, P.mean(0), 22, mood="happy", lights=dict(top=1.0, key=0.6, rimL=0.35, rimR=0.35, fill=1.5), words=w, sounds=sounds); self.data["6_flatlay.hide"] = hide

    # ---- 7
    def end(self, s=4.2):
        F = int(s * FPS); t = np.arange(F) / FPS; b = (-0.05, 0.88, -0.66, 0.62); cam = cam_path([(0, fit(self.P0, 24, 9, 85, b)), (s, fit(self.P0, 32, 10, 85, b, zoom=0.95))], F); d = self.rig.d; bom = self.rig.bom
        bits = ([f"${bom['share_usd']:.0f} in parts"] if bom and not bom.get("missing_prices") else []) + [f"{round(d['mass_g'])} g", f"{sum(1 for i in d['items'] if i['kind'] == 'printed')} printed parts"]; out = 1 - ramp(t, s - 0.7, s - 0.05); walks = (self.rig.dir / "walk.npz").exists()
        self.add("7_end", self.still(s), cam, self.front(), 9, mood=[(0, 1.6, "open"), (1.6, 1.72, "blink"), (1.72, 99, "happy")], lights={k: out for k in ("top", "key", "rimL", "rimR", "fill")},
                 words=[(0.2, s - 0.1, [[d["title"], "a"]], "card"), (0.6, s - 0.1, [["Print it. Build it." + (" Watch it walk." if walks else ""), ""]], "card2"), (1.0, s - 0.1, [["   ".join(bits), "g"]], "card3")], sounds=[(0.1, "swell", 0.6), (1.72, "chirp", 1)])

    def board(self, only=None):
        for name, fn, need in (("1", self.reveal, None), ("2", self.close, None), ("3", self.explode, None), ("4", self.walk, "walk.npz"), ("5", self.shove, "shove.npz"), ("6", self.flatlay, None), ("7", self.end, None)):
            if only and name not in only: continue
            if need and not (self.rig.dir / need).exists(): print(f"shot {name} left out: no {need} (recorded physics) in {self.rig.dir}"); continue
            fn()
        return self


def write(film: Film, out: Path, engine="eevee", samples=32, res=(1920, 1080), style="studio", blur=True, exposure=0.0, **kw):
    """-> job.json for stage.py"""
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=True); np.savez(out / "job.npz", **film.data); im = FC.write(out / "face")
    fs = [dict(item=int(k), c=c.tolist(), u=u.tolist(), v=v.tolist(), images=im) for k, c, u, v in film.faces]
    job = dict(npz=str(out / "job.npz"), machine=str(film.rig.dir / "machine.json"), glb=str(film.rig.dir / "machine.glb"), R=film.R, res=list(res), engine=engine, samples=samples, fps=FPS, style=style, blur=blur, exposure=exposure, faces=fs, shots=film.shots, out=str(out / "frames"), **kw)
    (out / "job.json").write_text(json.dumps(job, indent=1, default=float)); return out / "job.json"
