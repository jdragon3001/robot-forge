"""Pictures for the printed guide: one per assembly step, the exploded view, the labelled parts sheet.
uv run python -m film.stills <machine> [--steps 1,2]   -> machines/<m>/build/guide/{step_<n>,exploded,flatlay}.png"""
from __future__ import annotations
import argparse, collections, hashlib, re, shutil
from pathlib import Path
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import binary_dilation
from . import shots, words
from .make import MAC, blender
from .rig import MM, ROOT, Rot, basis, cam_path, fit, project, rot, trans, unit

INK = (28, 30, 34)
SIDE, ABOVE, BELOW = ("from the side", (0, -1, 0.12)), ("from above", (0.02, 0, 1)), ("from below", (0.02, 0, -1))
MORE = {("tuck", 6): [ABOVE], ("tuck", 12): [ABOVE], ("tuck", 18): [ABOVE], ("mochi", 3): [BELOW], ("mochi", 8): [SIDE], ("mochi", 11): [ABOVE]}      # second looks that a first-time builder asked for; the last step always gets side and above
ALONE = {("mochi", 11): "lid"}      # built on the table on this piece, away from the robot: the rest is not drawn, and this piece lies still
FRONT = {("sesame", 4), ("sesame", 6), ("sesame", 8)}      # later steps depend on front, rear, left and right
BENCH = {("tuck", 2): ["servo_hub"], ("mochi", 2): ["esp32", "jack"]}      # steps done on the table before the piece goes in: show the piece itself, both faces
SIZE = (1600, 1200)
font = lambda s, b=True: ImageFont.truetype(str(words.FONT / ("Geist-Bold.ttf" if b else "Geist-Regular.ttf")), s)
from forge.guide import PLAIN, pretty      # "rear left upper leg", the same names as in the guide and the app


def name_of(rig, k):
    i = rig.items[k]
    if i["kind"] == "screw": return f"{i['size_code']} screw"
    if i["name"] in PLAIN: return PLAIN[i["name"]]
    if i.get("part") and (p := ROOT / "parts" / f"{i['part']}.yaml").exists():
        n = yaml.safe_load(p.read_text()).get("name") or i["part"]; n = re.split(r"[,(;]", n)[0].strip(); return n if len(n) < 34 else pretty(i["part"])
    return pretty(i["name"])


def like(rig):
    """Robots of one family share their steps, so they share the extra looks: any walker is like tuck, any shelf pet like mochi."""
    return rig.name if rig.name in ("sesame", "rig") else "tuck" if "servo_hub" in rig.idx else "mochi" if (rig.d.get("meta") or {}).get("skin") == "lamp" else rig.name


class Sheet:
    def __init__(self, name):
        self.film = shots.Film(name); self.rig = self.film.rig; self.jobs, self.data, self.draw, self.strip = [], {}, {}, {}
        a = words.accent(self.rig.d); self.acc = tuple(int(c * 0.82) for c in a)

    def still(self, name, M, state, cam, res=SIZE, tool=None, draw=None, rgb=50):
        C = cam_path([(0, cam)], 1); self.data |= {f"{name}.items": shots.pack(M[None]), f"{name}.cam": C, f"{name}.state": np.asarray(state)}
        if tool is not None: self.data[f"{name}.tool"] = tool
        self.jobs.append(dict(name=name, F=1, res=list(res), rgb=rgb)); self.draw[name] = (C[0], res, draw)

    def small(self, of, label, M, state, ks, az, el):
        name = f"{of}_{'abcd'[len(self.strip.setdefault(of, []))]}"; self.strip[of].append((label, name)); self.still(name, M, state, fit(self.rig.world(M, ks), az, el, 110, (-0.88, 0.88, -0.88, 0.88), (560, 420)), res=(560, 420), rgb=100)

    def bench(self, s, names):
        """A piece alone on the table, front and back."""
        r = self.rig; ks = [r.idx[n] for n in names if n in r.idx]
        if not ks: return print("no such piece:", names)
        M = np.tile(np.eye(4), (r.n, 1, 1)); state = np.zeros(r.n); x = 0.0; name = f"step_{s['n']}"
        for k in ks:                           # flat, one beside the other
            Rm = r.rest(k); p = r.pts[k] @ Rm.T; M[k][:3, :3] = Rm; M[k][:3, 3] = [x - p[:, 0].min(), -(p[:, 1].min() + p[:, 1].max()) / 2, -p[:, 2].min()]; x += np.ptp(p[:, 0]) + 0.012; state[k] = 2

        def names_(d, pj): boxes = []; [tag(d, (q[:, 0].max(), q[:, 1].mean()), name_of(r, k), boxes) for k in ks for q in [pj(r.world(M, [k]))]]
        self.still(name, M, state, fit(r.world(M, ks), -60, 48, 110, (-0.62, 0.55, -0.62, 0.62), SIZE), draw=names_)
        self.small(name, "one face", M, state, ks, -90, 89); self.small(name, "other face", M, state, ks, -90, -89)

    def lay_open(self, M0, n):
        """A lid that would hide the work lies turned over beside it (meta.open, as in the app)."""
        o = ((self.rig.d.get("meta") or {}).get("open") or {}).get(str(n))
        if not o: return
        at = np.array(o["at"], float) * MM; T = np.eye(4); T[:3, :3] = Rot.from_rotvec(np.pi * np.asarray(o["axis"], float)).as_matrix(); T[:3, 3] = at - T[:3, :3] @ at
        for k in range(self.rig.n):
            if self.rig.sub[k] == o["sub"]: M0[k] = T @ M0[k]

    # ---- one assembly step
    def step(self, s):
        r = self.rig; n = s["n"];M0 = r.pose(s.get("q") or {}); self.lay_open(M0, n); joining = {nm for nm, sb in r.subs.items() if sb["step"] == n}; bench = {r.sub[k] for k in range(r.n) if r.step[k] == n and r.sub[k]}
        new = [k for k in range(r.n) if r.step[k] == n]; moved = [k for k in range(r.n) if r.sub[k] in joining and r.step[k] < n]; built = [k for k in range(r.n) if r.step[k] <= n and (r.join[k] <= n or r.sub[k] in bench)]      # the rest still lies on the bench
        if not new and not moved: return self.bench(s, BENCH[like(r), n]) if (like(r), n) in BENCH else print(f"step {n} ({s['title']}): nothing to show, no picture")
        base_ = r.idx.get(ALONE.get((like(r), n))); built = new if base_ is not None else built
        over = np.asarray(s.get("view") or (1, -1, .7), float)[2] < -0.2; turn = np.diag([1.0, -1.0, -1.0, 1.0])      # a step seen from below is done with the piece turned over, as in the app
        if over: M0 = np.array([turn @ x for x in M0])
        state = np.array([0 if k not in built else 2 if k in new or k in moved else 1 for k in range(r.n)]); off = np.zeros((r.n, 3)); paths = {}
        for k in sorted(new, key=lambda k: bool(r.screw[k])):
            i = r.items[k]; Rm = M0[k][:3, :3]; pts = [Rm @ (np.asarray(p, float) * MM) for p in i["insert"]][::-1]; pts = np.array([np.zeros(3), *[p for p in pts if np.linalg.norm(p) > 1e-6]]); L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
            if L[-1] == 0 or k == base_: continue
            d = unit(pts[1]); ext = np.ptp(r.pts[k] @ Rm.T @ d); base = np.zeros(3)
            if r.screw[k]: j = r.idx.get((i.get("joins") or [None])[0]); base = off[j] if j in new else base; want = ext * 1.5 + 0.007
            else: want = min(max(ext * 0.7 + 0.010, 0.016), 0.75 * r.R) if r.step[k] > min(r.step) else 0.0
            want = min(want, L[-1]); q = [np.array([np.interp(x, L, pts[:, a]) for a in range(3)]) for x in np.linspace(0, want, 24)]; off[k] = q[-1] + base; paths[k] = (np.array(q), base)
        self.block = {}
        for nm in joining:                     # a finished piece goes on as one block
            ks = [k for k in moved if r.sub[k] == nm]
            if not ks: continue
            v = M0[ks[0]][:3, :3] @ (np.asarray(r.subs[nm]["insert"][0], float) * MM); d = unit(v); q = r.world(M0, ks) @ d; v = d * min(np.linalg.norm(v), max(0.5 * np.ptp(q), 0.02)); c = r.world(M0, ks); c = (c.min(0) + c.max(0)) / 2; self.block[nm] = (c, v, np.ptp(q))
            for k in ks: off[k] = v
        M = np.array([trans(off[k]) @ M0[k] for k in range(r.n)]); v = np.asarray(s.get("view") or (1, -1, 0.7), float) * ((1, -1, -1) if over else (1, 1, 1)); az, el = np.degrees(np.arctan2(v[1], v[0])), np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1]))); el = float(np.clip(el, -75, 80))
        P = np.vstack([r.world(M, new + moved), r.world(M0, new + moved)]); box = (-0.86, 0.86, -0.84, 0.84); cam = fit(P, az, el, 110, box, SIZE); whole = fit(np.vstack([r.world(M0, built), P]), az, el, 110, box, SIZE)
        if cam["dist"] < 0.62 * whole["dist"]: 
            for w in (0.45, 0.3, 0.15, 0.0):   # step back and look a little towards the whole, as long as the new parts stay in the picture
                c = {**cam, "dist": 0.62 * whole["dist"], "target": np.asarray(cam["target"]) * (1 - w) + np.asarray(whole["target"]) * w}; q = project(P, cam_path([(0, c)], 1)[0], SIZE)
                if q.min() > 30 and q[:, 0].max() < SIZE[0] - 30 and q[:, 1].max() < SIZE[1] - 30: break
            cam = c
        tool = tl = None; back = basis(az, el)[2]; sc = [k for k in new if r.screw[k]]
        if sc:
            tl = max(sc, key=lambda k: (M0[k][:3, 3] + r.c[k]) @ back - 0.3 * abs(unit(M0[k][:3, :3] @ -np.asarray(r.items[k]["axis"], float)) @ back) * r.R); i = r.items[tl]; out = unit(M0[tl][:3, :3] @ -np.asarray(i["axis"], float))
            top = (M[tl] @ np.r_[np.asarray(i["head"], float) * MM, 1])[:3]; top = top + out * max(((r.pts[tl] @ M[tl][:3, :3].T + M[tl][:3, 3] - top) @ out).max() - 0.0004, 0); q, _ = Rot.align_vectors([out], [[0, 0, 1]]); q = q.as_quat(); tool = np.r_[top, q[3], q[:3]]
        name = f"step_{n}"; self.still(name, M, state, cam, tool=tool, draw=lambda d, pj, block=self.block: (self.marks(d, pj, new, M0, M, paths, tl, block), self.front(d, pj, M0, built, over) if (like(r), n) in FRONT else None))
        st = np.where(state > 0, 2, 0); self.small(name, "finished", M0, st, built, az, el); looks = MORE.get((like(r), n), []) + ([SIDE, ABOVE] if n == max(x["n"] for x in r.d["steps"]) else [])
        for label, v in looks: v = np.asarray(v, float) * ((1, -1, -1) if over else (1, 1, 1)); self.small(name, label, M0, st, built, np.degrees(np.arctan2(v[1], v[0])), float(np.clip(np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1]))), -89, 89)))

    def front(self, d, pj, M0, built, over):
        """An arrow on the table that says which way is front."""
        P = self.rig.world(M0, built); c = P.mean(0); a, b = pj(np.array([c, c + (0.3 * np.ptp(P[:, 0]), 0, 0)])); u = (b - a) / np.hypot(*(b - a)); at = np.array([SIZE[0] - 250, SIZE[1] - 170])      # always in the corner, where no camera cuts it off
        arrow(d, at - u * 75, at + u * 75, INK); d.text(tuple(at + (95, 20)), "front", font=font(38), fill=INK, stroke_width=6, stroke_fill=(255, 255, 255))

    def marks(self, d, pj, new, M0, M, paths, tl, block):
        r = self.rig; cnt = collections.Counter(name_of(r, k) for k in new); said = set(); boxes = []
        for k in new:
            if k not in paths: continue
            q, base = paths[k]; c = (M0[k] @ np.r_[r.c[k], 1])[:3]; p = pj(c + base + q)
            if r.screw[k]:                       # dashed line from the tip to the hole
                ax = M0[k][:3, :3] @ unit(r.items[k]["axis"]); tip = (r.pts[k] @ M0[k][:3, :3].T + M0[k][:3, 3]) @ ax; end = c + ax * (tip.max() - c @ ax); a, b = pj(end + base + q[-1])[0], pj(end + base)[0]; dash(d, a, b, self.acc)
            elif np.linalg.norm(q[-1]) > 1e-6:
                e = unit(q[-1]); h = np.ptp(r.pts[k] @ M0[k][:3, :3].T @ e) / 2; arrow(d, pj(np.array([c + base + q[-1] - e * h * 0.35]))[0], pj(np.array([c + base + q[0] + e * min(h * 0.1, 0.003)]))[0], self.acc)
        side = lambda s: re.sub(r"(?i)[ _]([lr]\d|fl|fr|rl|rr|left|right|\d+)$", "", s); many = collections.Counter(side(b) for b in block)
        for nm, (c, v, h) in block.items():
            e = unit(v); arrow(d, pj(np.array([c + v - e * h * 0.1]))[0], pj(np.array([c - e * h * 0.1]))[0], self.acc); t = side(nm)
            if t not in said: said.add(t); q = pj(r.world(M, [k for k in range(r.n) if r.sub[k] == nm])); tag(d, (q[:, 0].max(), q[:, 1].mean()), (f"{many[t]} x " if many[t] > 1 else "") + t, boxes)
        place = lambda k: pj(r.world(M, [k])).mean(0); kinds = {}; seen = lambda k: 60 < place(k)[0] < SIZE[0] - 60 and 60 < place(k)[1] < SIZE[1] - 60
        for k in new:      # a second kind of screw gets a name too, far from the first one's
            if r.screw[k] and tl is not None and name_of(r, k) != name_of(r, tl) and seen(k): kinds[name_of(r, k)] = max(kinds.get(name_of(r, k), k), k, key=lambda i: np.hypot(*(place(i) - place(tl))))
        for k in ([tl] if tl is not None else []) + [*kinds.values()] + [k for k in new if not r.screw[k]]:
            nm = name_of(r, k)
            if nm in said or (len(said) > 4 and not r.screw[k]): continue
            said.add(nm); q = pj(r.world(M, [k])); lo, hi = q.min(0), q.max(0); text = (f"{cnt[nm]} x " if cnt[nm] > 1 else "") + nm; tag(d, (hi[0], (lo[1] + hi[1]) / 2), text, boxes)

    # ---- everything
    def exploded(self):
        f = self.film; r = self.rig; off = r.layout(f.M0); M = np.array([trans(off[k]) @ f.M0[k] for k in range(r.n)]); self.still("exploded", M, np.full(r.n, 2), fit(r.world(M), 40, 20, 80, (-0.93, 0.93, -0.93, 0.93), (2400, 1600)), res=(2400, 1600))

    def flatlay(self):
        r = self.rig; M, info = r.flat(1.42, gap=0.085 * r.R); P = r.world(M)

        self.legend = []

        def draw(d, pj):
            for label, kind, ks, lo, hi in info:       # a number under each kind; the names stand in a list below, so they never collide
                p = pj(np.array([[(lo[0] + hi[0]) / 2, lo[1], 0]]))[0]; self.legend.append((f"{len(ks)} x " if len(ks) > 1 else "") + (name_of(r, ks[0]) if kind != "printed" else re.sub(r"^(front|rear) (left|right) ", "", pretty(label)) if len(ks) > 1 else pretty(label))); t = str(len(self.legend)); f = font(38); x, y = p[0], p[1] + 32
                d.ellipse((x - 27, y - 27, x + 27, y + 27), fill=INK); d.text((x, y), t, font=f, fill=(255, 255, 255), anchor="mm")
        self.still("flatlay", M, np.full(r.n, 2), fit(P, -90, 89.5, 120, (-0.95, 0.95, -0.90, 0.95), (2400, 1600)), res=(2400, 1600), draw=draw)

    def render(self, out, kind=None):
        self.film.data, self.film.shots = self.data, self.jobs; job = shots.write(self.film, out, "eevee" if MAC else "cycles", 24 if MAC else 10, SIZE, style="guide", blur=False, minutes=22); fr = job.parent / "frames"; dest = self.rig.dir / "guide"; dest.mkdir(exist_ok=True)
        h = hashlib.sha1((ROOT / "film/stage.py").read_bytes() + (self.rig.dir / "machine.glb").read_bytes() + b"".join(np.round(np.asarray(self.data[k], float), 6).tobytes() + k.encode() for k in sorted(self.data))).hexdigest(); mark = job.parent / "key"
        if not mark.exists() or mark.read_text() != h: shutil.rmtree(fr, ignore_errors=True); mark.write_text(h)      # pictures already made are kept when nothing has changed
        blender(job, 4, kind); done = {}
        for j in self.jobs:
            C, res, draw = self.draw[j["name"]]; im = compose(fr, j["name"])
            if draw: draw(ImageDraw.Draw(im), lambda P, C=C, res=res: project(P, C, res))
            done[j["name"]] = im
        small = {n for v in self.strip.values() for _, n in v}
        for n, im in done.items():
            if n in small: continue
            if (row := self.strip.get(n)):     # below the picture: how it looks when finished, and other sides
                page = Image.new("RGB", (im.width, im.height + 380), (255, 255, 255)); page.paste(im, (0, 0)); d = ImageDraw.Draw(page); w = 440
                for i, (label, nm) in enumerate(row): x = 24 + i * (w + 24); y = im.height; page.paste(done[nm].resize((w, 330), Image.LANCZOS), (x, y)); d.rounded_rectangle((x, y, x + w, y + 330), 12, outline=(190, 193, 200), width=3); d.text((x + 14, y + 334), label, font=font(30, False), fill=INK)
                im = page
            if n == "flatlay": im = self.listed(im)
            save(im, dest / f"{n}.png")
        if self.whole:                          # a step that lost its picture must not keep an old one from another numbering
            for f in dest.glob("step_*.png"):
                if f.stem not in done: f.unlink()

    def listed(self, im):
        cols = 3; rows = -(-len(self.legend) // cols); page = Image.new("RGB", (im.width, im.height + rows * 58 + 50), (255, 255, 255)); page.paste(im, (0, 0)); d = ImageDraw.Draw(page)
        for i, t in enumerate(self.legend): x, y = 60 + (i // rows) * 780, im.height + 20 + (i % rows) * 58; d.text((x + 50, y), str(i + 1), font=font(40), fill=INK, anchor="ra"); d.text((x + 72, y), t, font=font(40, False), fill=INK)
        return page


def save(im, path, wide=1000, limit=170_000):
    """Small enough to keep in the repository: 256 colours or fewer, under 170 KB. Fewer than 128 turn a green shell blue."""
    wide = 1200 if im.width > 2000 else wide
    for w, n in ((wide, 256), (wide, 160), (wide, 128), (wide * 0.85, 128), (wide * 0.75, 128)):
        im.resize((round(w), round(im.height * w / im.width)), Image.LANCZOS).quantize(n, kmeans=2, dither=Image.Dither.NONE).save(path, optimize=True)
        if path.stat().st_size < limit: break
    print(f"{path}  {path.stat().st_size / 1000:.0f} KB", flush=True)


def compose(folder, name):
    """White paper, soft shading, ink lines where one part ends or a surface turns."""
    ids, nr = (np.asarray(Image.open(folder / f"{name}_{x}.png").convert("RGBA")).astype(np.int16) for x in ("id", "nrm")); im = Image.open(folder / f"{name}_rgb.png").convert("RGBA"); full = max(im.width, 560) if im.width <= 560 or MAC else ids.shape[1]
    paper = Image.new("RGBA", im.size, (255, 255, 255, 255)); paper.alpha_composite(im); im = paper.convert("RGB"); im = im if im.width == full else im.resize((full, round(full * im.height / im.width)), Image.BICUBIC); rgb = np.asarray(im).astype(np.float32) / 255; two = ids.shape[1] // full

    def edge(x, th): e = np.zeros(x.shape[:2], bool); dx = np.abs(np.diff(x, axis=1)).max(-1) > th; dy = np.abs(np.diff(x, axis=0)).max(-1) > th; e[:, 1:] |= dx; e[1:] |= dy; return e
    out, crease = binary_dilation(edge(ids, 3), iterations=1), edge(nr[..., :3], 46); down = lambda e: e[: rgb.shape[0] * two, : rgb.shape[1] * two].reshape(rgb.shape[0], two, rgb.shape[1], two).mean((1, 3)).astype(np.float32)[..., None]
    rgb = rgb * (1 - 0.45 * down(crease)); rgb = rgb * (1 - 0.85 * down(out)) + 0.85 * down(out) * 0.10; return Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8))


def dash(d, a, b, col):
    n = np.linalg.norm(b - a)
    if n < 6: return
    u = (b - a) / n
    for x in np.arange(0, n, 16): p, q = a + u * x, a + u * min(x + 9, n); d.line((*p, *q), fill=(255, 255, 255), width=8); d.line((*p, *q), fill=col, width=4)


def arrow(d, a, b, col, w=9):
    n = np.linalg.norm(b - a)
    if n < 24: return
    u = (b - a) / n; v = np.array([-u[1], u[0]]); h = min(38, n * 0.55); neck = b - u * h
    for g, c in ((5, (255, 255, 255)), (0, col)): d.line((*a, *(neck + u * 3)), fill=c, width=w + 2 * g); d.polygon([tuple(b + u * g * 1.8), tuple(neck + v * (h * 0.52 + g * 1.5) - u * g), tuple(neck - v * (h * 0.52 + g * 1.5) - u * g)], fill=c)


def tag(d, at, text, boxes):
    """Name beside the part, never over another name or the border."""
    f = font(38); w = d.textlength(text, font=f); x = min(at[0] + 46, SIZE[0] - w - 36); y = float(np.clip(at[1] - 22, 20, SIZE[1] - 70))
    while any(x < b[2] + 8 and x + w > b[0] - 8 and y < b[3] + 8 and y + 50 > b[1] - 8 for b in boxes): y += 12
    boxes.append((x - 12, y - 4, x + w + 12, y + 50, text)); d.line((at[0] + 4, at[1], x - 12, y + 20), fill=INK, width=3)
    for a, b, c, e, t in boxes: d.rounded_rectangle((a, b, c, e), 8, fill=(255, 255, 255), outline=INK, width=3); d.text((a + 12, b + 4), t, font=f, fill=INK)      # all names again, so that no line crosses one


def main():
    a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--steps"); a.add_argument("--kind", choices=["quick", "cpu"], help="lane of the shared queue"); a = a.parse_args(); s = Sheet(a.machine); only = {int(x) for x in a.steps.split(",")} if a.steps else None
    for st in s.rig.d["steps"]:
        if only is None or st["n"] in only: s.step(st)
    s.whole = only is None
    if s.whole: s.exploded(); s.flatlay()
    s.render(ROOT / ".tmp/film" / f"{a.machine}_stills", a.kind)


if __name__ == "__main__": main()
