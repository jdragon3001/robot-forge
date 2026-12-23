"""The storyboard: every shot as numbers (item matrices, camera, lights, mood, sounds, words) for any machine."""
from __future__ import annotations
import json, re, sys
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation as Rot
from . import faces as FC
from .rig import FPS, Rig, basis, cam_path, ease, fit, project, unit, MM

LEAN = sys.platform != "darwin"      # no GPU: every shot is built from as few different frames as it can be (held, looped or played back)
MOOD = {m: i for i, m in enumerate(FC.MOODS)}


# lengths in seconds. short: about 32 s from 300 pictures, for a computer without a GPU
LONG = dict(reveal=5.0, face=2.8, joints=4.0, loop=1.75, out=3.2, turn=1.5, walk=5.0 if LEAN else 7.0, shove=4.0 if LEAN else 4.6, wait=1.25, flat=5.6, drop=2.1, guest=4.6, end=4.2)
SHORT = dict(reveal=4.4, face=2.0, joints=2.8, loop=1.2, out=2.4, turn=0.65, walk=2.9, shove=2.5, wait=0.65, flat=3.8, drop=0.6, guest=2.8, end=3.6)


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
    def __init__(self, name, short=False):
        self.T = SHORT if short else LONG
        self.rig = r = Rig(name); self.shots, self.data = [], {}; self.short = r.d["title"].split(",")[0]; self.R = r.R; self.M0 = r.standing(); self.P0 = r.world(self.M0); self.mid = (self.P0.min(0) + self.P0.max(0)) / 2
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
        if LEAN: self.data[f"{name}.box"] = self.box(M, C, rod)
        self.shots.append(dict(name=name, F=F, turn=turn, words=list(words), sounds=list(sounds), layers=layers, play=[[f, f, 0.0, 1.0, 1.0] for f in range(F)]))

    def box(self, M, C, rod):
        """The part of the picture with something in it, mirror image in the floor included: x0 x1 y0 y1, 0..1 from below."""
        out = []
        for f in range(len(M)):
            P = self.rig.world(M[f])
            if rod is not None: ax = Rot.from_quat(rod[f][[4, 5, 6, 3]]).apply([1, 0, 0]); P = np.vstack([P, rod[f][:3] + ax * np.linspace(0, 3 * self.R, 20)[:, None]])
            P = np.vstack([P, P * [1, 1, -1]]); back = Rot.from_quat(C[f][[4, 5, 6, 3]]).as_matrix()[:, 2]
            if ((C[f][:3] - P) @ back).min() < 0.05 * self.R: out.append([0, 1, 0, 1]); continue
            q = project(P, C[f], (1.0, 0.5625)) / [1, 0.5625]; x0, y0 = q.min(0) - 0.04; x1, y1 = q.max(0) + 0.04; out.append([max(x0, 0), min(x1, 1), max(1 - y1, 0), min(1 - y0, 1)])
        return np.clip(np.array(out), 0, 1)

    def pick(self, frames, play, scale=1):
        """Keep only these frames of the newest shot. play: one row per film frame [frame a, frame b, share of b, brightness, zoom], counted in the kept frames."""
        s = self.shots[-1]
        for k in [k for k in self.data if k.startswith(s["name"] + ".")]: self.data[k] = self.data[k][frames]
        s |= dict(F=len(frames), play=[list(map(float, r)) for r in play], scale=scale)

    def still(self, s): return np.repeat(self.M0[None], int(s * FPS), 0)

    def front(self):
        if self.faces: k, c, u, v = self.faces[0]; return (self.M0[k] @ np.r_[c, 1])[:3]
        return self.mid

    # ---- 1
    def reveal(self):
        s = self.T["reveal"]
        d = self.rig.d; F = int(s * FPS); t = np.arange(F) / FPS; b = (-0.62, 0.86, -0.72, 0.66)
        cam = cam_path([(0, fit(self.P0, 52, 7, 70, b, zoom=1.12)), (s, fit(self.P0, 26, 13, 70, b))], F)
        on = ramp(t, 1.5, 3.6); L = dict(rimL=1.1 * ramp(t, 0.2, 2.0), rimR=0.9 * ramp(t, 0.8, 2.6), top=0.1 * ramp(t, 0.3, 1.5) + 0.9 * on, key=on, fill=on)
        self.add("1_reveal", self.still(s), cam, self.front(), 9, mood=[(0, 1.9, "blink"), (1.9, 3.7, "open"), (3.7, 3.82, "blink"), (3.82, 99, "open")], lights=L,
                 words=[(2.0, s - 0.15, [["Meet ", ""], [self.short + ".", "a"]], "title")], sounds=[(0.2, "swell", 1), (1.9, "chirp", 1)])
        if LEAN:                               # rims only, then all lamps, then eyes open; the light grows between the pictures
            self.data["1_reveal.cam"][:] = self.data["1_reveal.cam"][int(0.7 * F)]; self.data["1_reveal.box"][:] = self.data["1_reveal.box"][int(0.7 * F)]; full = F - 1; dark = int(1.4 * FPS)
            for l in L: self.data[f"1_reveal.light.{l}"][dark] = 1.0 if l.startswith("rim") else 0.0; self.data[f"1_reveal.light.{l}"][int(1.8 * FPS)] = 1
            z = 1 + 0.07 * t / s; w = ramp(t, 1.2, 1.9); g = ramp(t, 0.15, 1.4); self.pick([dark, int(1.8 * FPS), full], [(2, 2, 0, 1, z[f]) if x >= 1.9 and not 3.7 <= x < 3.82 else (0, 1, w[f] if x < 1.9 else 1, g[f], z[f]) for f, x in enumerate(t)], 1.5)

    # ---- 2
    def close(self):
        r, R = self.rig, self.R; js = [j for j in r.d["joints"] if j.get("servo")]
        if self.faces:
            s = self.T["face"]; F = int(s * FPS); k, c, u, v = self.faces[0]; M = self.M0[k][:3, :3]; c = self.front(); u, v = M @ u, M @ v; n = unit(np.cross(u, v))
            az, el = np.degrees(np.arctan2(n[1], n[0])), np.degrees(np.arcsin(n[2])); P = np.array([c + a * u + b * v for a in (-1, 1) for b in (-1, 1)]); bx = (-0.36, 0.36, -0.5, 0.5)
            cam = cam_path([(0, fit(P, az + 24, el + 5, 85, bx)), (s, fit(P, az + 10, el + 1, 85, bx, zoom=1.10))], F)
            self.add("2a_face", self.still(s), cam, c, 14, mood=[(0, .9, "open"), (.9, 1.02, "blink"), (1.02, 1.7, "open"), (1.7, 99, "happy")], layers=1.0, lights=dict(key=0.55, fill=0.7, top=0.7), sounds=[(1.7, "chirp", 1)])
            if LEAN:
                f0 = int(0.5 * F); x = np.arange(F) / FPS
                for w in ("cam", "box"): self.data[f"2a_face.{w}"][:] = self.data[f"2a_face.{w}"][f0]
                self.pick([0, int(.95 * FPS), F - 1], [(i, i, 0, 1, 1 + 0.06 * y / s) for y in x for i in [2 if y >= 1.7 else 1 if .9 <= y < 1.02 else 0]], 1.5)
        if not js: return
        s = self.T["joints"]; F = int(s * FPS); t = np.arange(F) / FPS; l = max(r.links[1:], key=self.leaf); ch = []
        while l != r.root: ch.append(r.joint_of[l]); l = r.joint_of[l]["parent"]
        M = np.empty((F, r.n, 4, 4)); env = np.ones(F) if LEAN else ramp(t, 0.2, 0.9) * (1 - ramp(t, s - 0.9, s - 0.1))
        for f in range(F):                     # the nearest limb flexes joint by joint, inside its own limits
            q = {}
            for n, j in enumerate(ch):
                q0 = r.stand_q.get(j["name"], 0); a = min(j["hi"] - q0, q0 - j["lo"], 0.55) * 0.85; q[j["name"]] = q0 + max(a, 0.0) * env[f] * np.sin(2 * np.pi * (t[f] - 0.2) / self.T["loop"] + n * 1.35)
            M[f] = r.pose({**r.stand_q, **q}, r.home)
        ks = [k for k in range(r.n) if r.link[k] in {j["child"] for j in ch}]; P = np.vstack([r.world(M[f], ks) for f in range(0, F, 10)]); c = (P.min(0) + P.max(0)) / 2; az = np.degrees(np.arctan2(c[1], c[0])) if np.linalg.norm(c[:2]) > 0.1 * R else 30
        bx = (-0.42, 0.42, -0.88, 0.74); cam = cam_path([(0, fit(P, az + 48, 10, 85, bx)), (s, fit(P, az + 66, 15, 85, bx, zoom=1.08))], F); n = len(js)
        self.add("2b_joints", M, cam, c + 0.15 * R * basis(az, 15)[2], 9, lights=dict(key=0.85), layers=0.35, words=[(0.35, s - 0.15, [[f"{n} ", "a"], ["tiny motors." if n > 1 else "tiny motor.", ""]], "title"), (0.7, s - 0.15, [[f"{plural(len(r.links) - 1, 'moving link')}, {round(r.d['mass_g'])} grams", "g"]], "sub")],
                 sounds=[(0.25 + self.T["loop"] / 2 * i, "servo", 0.8 if i % 2 else 1.0) for i in range(4)])
        if LEAN:                               # one swing, looped
            n = round(self.T["loop"] * FPS); [self.data.__setitem__(f"2b_joints.{w}", np.repeat(self.data[f"2b_joints.{w}"][[n // 2]], F, 0)) for w in ("cam",)]
            self.data["2b_joints.box"] = np.tile([*self.data["2b_joints.box"].min(0)[[0]], self.data["2b_joints.box"].max(0)[1], self.data["2b_joints.box"].min(0)[2], self.data["2b_joints.box"].max(0)[3]], (F, 1)); self.pick(list(range(n)), [(f % n, f % n, 0, 1, 1 + 0.05 * f / F) for f in range(F)])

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
    def explode(self, hold=3.6, back=2.9, tail=0.8, head=0.3):
        r, R = self.rig, self.R; out_s = self.T["out"]; off = r.layout(self.M0); order = r.order(); turn = head + out_s + self.T["turn"]; s = turn if LEAN else head + out_s + hold + back + tail; F = int(s * FPS); t = np.arange(F) / FPS; total = 2 * F / FPS
        if LEAN: b = 0.9; t = np.where(t > s - b, s - b + (t - s + b) - (t - s + b) ** 2 / (2 * b), t)      # played there and back again: everything slows to a stop at the turn
        w = np.array([0.45 if r.screw[k] else 1.6 for k in order]); at = np.r_[0, np.cumsum(w)[:-1]] / w.sum(); dur, durb = 1.35, 0.72
        e = np.zeros((F, r.n)); land = []; start = {}
        for a, k in zip(at, order):
            t1 = start[k] = head + a * (out_s - dur + 0.6); t2 = head + out_s + hold + (1 - a) * (back - durb); x = np.clip((t - t2) / durb, 0, 1)
            if LEAN: x = np.clip((t - t1) / 1.0, 0, 1); e[:, k] = 1 - ease((1 - x) * 0.62) / ease(0.62); land.append((total - t1, k)); continue      # backwards this gathers speed and snaps in
            e[:, k] = np.where(t < t2, ease((t - t1) / dur), 1 - ease(x * 0.62) / ease(0.62)); land.append((t2 + durb, k))       # home: gathers speed, snaps in
        lift_all = max(0.0, 0.16 * R - min((r.pts[k] @ self.M0[k][:3, :3].T + self.M0[k][:3, 3] + off[k])[:, 2].min() for k in range(r.n)))
        lift = lift_all * ramp(t, head, head + out_s * 0.8) * (1 if LEAN else 1 - ramp(t, head + out_s + hold + back * 0.35, head + out_s + hold + back + 0.1))
        rng = np.random.default_rng(3); ph = rng.uniform(0, 2 * np.pi, (r.n, 4)); fr = rng.uniform(0.11, 0.2, (r.n, 4)); axs = Rot.random(r.n, random_state=3).as_rotvec(); C0 = np.array([(self.M0[k] @ np.r_[r.c[k], 1])[:3] for k in range(r.n)])
        nod = np.zeros(F)                      # the whole robot gives a little when a part lands
        for tl, k in land:
            if not r.screw[k] and not LEAN: u = np.clip(t - tl + 0.06, 0, None); nod -= 0.004 * R * np.exp(-u * 11) * np.sin(u * 42) * (u > 0)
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
        tE = head + out_s; top = tE + hold; b0 = (-0.5, 0.8, -0.72, 0.62); b1 = (-0.74, 0.94, -0.94, 0.78)
        keys = [(0, 34, 14), (s * 0.55, 46, 16), (s - 0.2, 60, 18), (s, 60, 18)] if LEAN else [(0, 34, 14), (tE * 0.85, 42, 15), (top, 74, 19), (s, 88, 15)]
        cam = self.hold_all(M, keys, 60, lambda x: np.array(b0) * (1 - x) + np.array(b1) * x, ramp(t, head, tE) * (1 if LEAN else 1 - ramp(t, top + 0.4, s)))
        if LEAN: top = total - tE - 0.3; s = total
        ns = int(r.screw.sum()); np_ = r.n - ns; sounds = [(tl, "tick" if r.screw[k] else "snap", float(np.clip(np.prod(np.sort(r.hi[k] - r.lo[k])[1:]) ** 0.5 / (0.6 * R), 0.25, 1))) for tl, k in land]
        sounds += [(head, "whoosh", 1), *[(start[k] + 0.12, "tick", 0.3) for k in order if r.screw[k]]]
        foc = np.array([np.mean([(M[f, k] @ np.r_[r.c[k], 1])[:3] for k in self.big], 0) for f in range(F)]); count = [[f"{np_} ", "a"], ["parts.", ""]] + ([[f" {ns} ", "a"], ["screws." if ns != 1 else "screw.", ""]] if ns else [])
        c0, c1, c2 = (0.4, 0.33 * s, 0.68 * s) if LEAN else (head + 0.5, tE + 1.4, top + 0.4)
        self.add("3_explode", M, cam, foc, 16, lights=dict(top=1.1, key=0.9, fill=1.4), words=[(c0, c1, [["Every ", ""], ["part.", "a"]], "title"), (c1 + 0.1, c2, count, "title"), (c2 + 0.1, s - 0.1, [["Back in ", ""], ["order.", "a"]], "title")], sounds=sounds, mood=[(0, .3, "happy" if LEAN else "open"), (.3, s - .75, "blink"), (s - .75, 99, "happy")])
        if LEAN: self.pick(list(range(F)), [(i, i, 0, 1, 1) for i in [*range(F), *range(F - 1, -1, -1), *[0] * int(0.4 * FPS)]])

    # ---- 4, 5
    def take(self, file, t0, s):
        """A piece of recorded physics at the frame rate of the film."""
        t, M, root = self.rig.track(self.rig.dir / file); X = pack(M); F = int(s * FPS); u = np.clip(t0 + np.arange(F) / FPS, t[0], t[-1]); i = np.clip(np.searchsorted(t, u, "right") - 1, 0, len(t) - 2); a = ((u - t[i]) / (t[i + 1] - t[i]))[:, None, None]
        Y = X[i] * (1 - a) + X[i + 1] * a; q = Y[..., 3:] / np.linalg.norm(Y[..., 3:], axis=-1, keepdims=True); O = np.tile(np.eye(4), (F, X.shape[1], 1, 1)); O[..., :3, 3] = Y[..., :3]
        O[..., :3, :3] = Rot.from_quat(q[..., [1, 2, 3, 0]].reshape(-1, 4)).as_matrix().reshape(F, -1, 3, 3); return root, O

    def follow(self, M, keys, sig=14):
        """Camera keys made on the first pose, carried along by the smoothed path of the robot."""
        c = np.array([(lambda P: (P.min(0) + P.max(0)) / 2)(self.rig.world(m, self.big)) for m in M]); c = gaussian_filter1d(c, sig, axis=0, mode="nearest"); c[:, 2] = c[:, 2].mean(); C = cam_path(keys, len(M)); C[:, :3] += c - c[0]; return C, c

    def walk(self):
        s = self.T["walk"]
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

    def shove(self):
        s = self.T["shove"]
        z = np.load(self.rig.dir / "shove.npz"); t, root = z["t"], z["root_pos"]; v = gaussian_filter1d(np.gradient(root, axis=0) / np.gradient(t)[:, None], 1.0, axis=0); hz = 1 / np.median(np.diff(t)); lag = max(2, int(0.1 * hz)); v[: int(0.5 * hz)] = 0
        dv = (v[lag:] - v[:-lag])[:, :2]; i = int(np.argmax(np.linalg.norm(dv, axis=1))); tp = float(t[i] + 0.02); push = unit([*dv[i], 0]); t0 = max(0, tp - self.T["wait"]); s = min(s, t[-1] - t0); T, M = self.take("shove.npz", t0, s)
        fell = T[-1][2, 2] < 0.75; P = np.vstack([self.rig.world(M[0]), self.rig.world(M[-1])]); az0 = np.degrees(np.arctan2(push[1], push[0])); side = min((az0 + 62, az0 - 62), key=lambda a: abs((a + 180) % 360 - 180)); b = (-0.40, 0.70, -0.66, 0.55)
        C, c = self.follow(M, [(0, fit(P, side, 9, 60, b)), (s, fit(P, side + 10, 11, 60, b, zoom=1.12))], 20)
        ks = [k for k in self.big if self.rig.link[k] == self.rig.root]; F = len(M); im = (tp - t0) * FPS; f0 = int(im); rod = np.zeros((F, 7)); B = self.rig.world(M[f0], ks); zc = (B[:, 2].min() + B[:, 2].max()) / 2; mid = (B.min(0) + B.max(0)) / 2; near = B[np.abs(B[:, 2] - zc) < 0.35 * np.ptp(B[:, 2]) + 1e-3]; hit = mid + push * ((near - mid) @ push).min(); hit[2] = zc
        k0 = ks[0]; carried = np.array([((m[k0] @ np.linalg.inv(M[f0][k0]) @ np.r_[hit, 1])[:3] - hit) @ push for m in M]); f = np.arange(F); end = im + 0.13 * FPS       # touches, goes along for 0.13 s, pulls back
        x = np.where(f < im, -1.6 * self.R * (1 - ease(f / im)), np.where(f <= end, np.maximum(carried, 0), np.interp(end, f, np.maximum(carried, 0)) - 2.6 * self.R * ease((f - end) / (0.9 * FPS))))
        q = Rot.from_matrix(np.array([-push, np.cross([0, 0, 1], -push), [0, 0, 1]]).T).as_quat(); rod[:, :3] = hit + push * x[:, None]; rod[:, 3:] = q[[3, 0, 1, 2]]; hub = c.copy(); hub[:, 2] = 0; w = [(0.1, im / FPS + 0.55, [["Give it a ", ""], ["shove.", "a"]], "title")]
        if not fell: w.append((im / FPS + 0.75, s - 0.15, [["Still ", ""], ["standing.", "a"]], "title"))
        self.add("5_shove", M, C, c, 9, hub=hub, rod=rod, words=w, sounds=[(im / FPS, "thud", 1), (im / FPS + 0.08, "servo", 1), (im / FPS + 0.5, "servo", 0.6)], mood=[(0, im / FPS, "open"), (im / FPS, im / FPS + 1.1, "wide"), (im / FPS + 1.1, 99, "open" if fell else "happy")])

    # ---- 6
    def flatlay(self):
        s = self.T["flat"]
        r, R = self.rig, self.R; Mf, info = r.flat(1.35); F = int(s * FPS); t = np.arange(F) / FPS; M = np.empty((F, r.n, 4, 4)); sounds = []; tiles = [k for g in info for k in g[2]]; C1 = np.array([(Mf[k] @ np.r_[r.c[k], 1])[:3] for k in range(r.n)])
        w = np.array([0.35 if r.screw[k] else 1 for k in tiles]); at = 0.1 + self.T["drop"] * np.r_[0, np.cumsum(w)[:-1]] / w.sum(); hide = np.zeros((F, r.n), bool)
        for a, k in zip(at, tiles):
            h = 1 - ease(np.clip((t - a) / 0.62, 0, 1) * 0.7) / ease(0.7); hide[:, k] = t < a - 0.02
            M[:, k] = about(Rot.from_rotvec(unit([0.4, 0.7, 0.2]) * 0.5 * h[:, None]), C1[k], np.array([0, 0, 1.3 * R]) * h[:, None], Mf[k])
            sounds.append((a + 0.56, "tick" if r.screw[k] else "snap", 0.3 if r.screw[k] else 0.5))
        P = r.world(Mf); b = (-0.30, 0.94, -0.90, 0.90); cam = cam_path([(0, fit(P, -90, 74 if not LEAN else 82, 70, b)), (s, fit(P, -90, 84 if not LEAN else 82, 70, b))], F); bom = r.bom; w = []
        if bom:
            miss = bom.get("missing_prices"); w = [(0.4, s - 0.15, [["All of it.", ""]], "title"), (0.6, s - 0.15, dict(to=bom["share_usd"], t0=0.6, t1=0.5 * s), "price"), (0.52 * s, s - 0.15, [["for the parts with a known price" if miss else f"parts used in one robot, with {bom['printed_g']:.0f} g of filament", "g"]], "sub3")]
        self.add("6_flatlay", M, cam, P.mean(0), 22, mood="happy", lights=dict(top=1.0, key=0.6, rimL=0.35, rimR=0.35, fill=1.5), words=w, sounds=sounds); self.data["6_flatlay.hide"] = hide
        if LEAN: n = min(F, int((max(at) + 0.62) * FPS) + 2); self.data["6_flatlay.box"][:] = [0, 1, 0, 1]; self.pick(list(range(n)), [(min(f, n - 1),) * 2 + (0, 1, 1 + 0.04 * f / F) for f in range(F)])

    # ---- 7
    def end(self):
        s = self.T["end"]
        F = int(s * FPS); t = np.arange(F) / FPS; b = (-0.05, 0.88, -0.66, 0.62); cam = cam_path([(0, fit(self.P0, 24, 9, 85, b)), (s, fit(self.P0, 32, 10, 85, b, zoom=0.95))], F); d = self.rig.d; bom = self.rig.bom
        bits = ([f"${bom['share_usd']:.0f} in parts"] if bom and not bom.get("missing_prices") else []) + [f"{round(d['mass_g'])} g", f"{sum(1 for i in d['items'] if i['kind'] == 'printed')} printed parts"]; out = 1 - ramp(t, s - 0.7, s - 0.05); walks = (self.rig.dir / "walk.npz").exists()
        self.add("7_end", self.still(s), cam, self.front(), 9, mood=[(0, 1.6, "open"), (1.6, 1.72, "blink"), (1.72, 99, "happy")], lights=(L := {k: out for k in ("top", "key", "rimL", "rimR", "fill")}),
                 words=[(0.2, s - 0.1, [[self.short, "a"]], "card"), (0.6, s - 0.1, [["Print it. Build it." + (" Watch it walk." if walks else ""), ""]], "card2"), (1.0, s - 0.1, [["   ".join(bits), "g"]], "card3")], sounds=[(0.1, "swell", 0.6), (1.72, "chirp", 1)])
        if LEAN:
            for w in ("cam", "box"): self.data[f"7_end.{w}"][:] = self.data[f"7_end.{w}"][int(0.4 * F)]
            for k in L: self.data[f"7_end.light.{k}"][:] = 1
            self.pick([0, int(1.65 * FPS), F - 1], [(i, i, 0, out[f], 1.06 - 0.06 * f / F) for f in range(F) for i in [2 if t[f] >= 1.72 else 1 if t[f] >= 1.6 else 0]], 1.5)

    # ---- a guest: another machine, for one beat of somebody else's film
    def guest(self):
        """A machine made from a typed idea looks around, shyly. Words come from its own brief."""
        s = self.T["guest"]; r = self.rig; p = r.dir.parent / "brief.json"; idea = json.loads(p.read_text()).get("idea", "") if p.exists() else ""; F = int(s * FPS); t = np.arange(F) / FPS; js = [j for j in r.d["joints"] if j.get("servo")]; n = F // 2 if LEAN else F; x = 0.5 - 0.5 * np.cos(np.pi * np.arange(F) / (n - 1))
        M = np.array([r.pose({**r.stand_q, **{j["name"]: (j["lo"] * 0.75 + (j["hi"] - j["lo"]) * 0.6 * v) if i == 0 else j["hi"] * 0.5 * np.sin(np.pi * v) for i, j in enumerate(js)}}, r.home) for v in x])
        P = np.vstack([r.world(M[0]), r.world(M[n // 2])]); b = (-0.05, 0.80, -0.70, 0.72); cam = cam_path([(0, fit(P, 30, 8, 80, b)), (s, fit(P, 30 if LEAN else 14, 8, 80, b))], F)
        self.add("6b_guest", M, cam, self.front(), 11, mood=[(0, 1.1, "open"), (1.1, 1.24, "blink"), (1.24, 99, "open")], words=[(0.3, s - 0.15, [["Or type ", ""], ["your own.", "a"]], "title"), (0.3, s - 0.15, [["\u201c" + re.split(r"(?<=[.!?])\s", idea)[0] + "\u201d", "g"]], "quote"), (0.8, s - 0.15, [[f"{self.short}: designed from that idea, not yet built", "g"]], "note")], sounds=[(0.05, "servo", 0.6), (s / 2, "servo", 0.6)])
        if LEAN: self.pick(list(range(n)), [(i, i, 0, 1, 1 + 0.04 * f / F) for f, i in enumerate([*range(n), *range(n - 1, -1, -1)][:F])])
        return self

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
