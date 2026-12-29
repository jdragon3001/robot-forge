"""One command from a machine to its film.
python -m film.make <machine> [--draft] [--only 1,3] [--out DIR] [--engine eevee|cycles] [--size 1920x1080] [--samples N] [--no-render] [--guest MACHINE] [--short] [--minutes N]
With a GPU (Mac): EEVEE, 1920x1080, 30 fps. Without one: Cycles on the processor, few samples and a denoiser, 1280x720 enlarged to 1920x1080 under sharp captions, 24 fps.
Rendered frames are kept: run it again and it goes on where it stopped (a changed machine or storyboard starts fresh)."""
from __future__ import annotations
import argparse, hashlib, json, shutil, subprocess, sys, time
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter, zoom
from . import shots, sound, words
from .rig import ROOT
from forge.tools import MAC, need

HEAVY = ROOT.parent.parent / "plans/tools/heavy"      # a queue for a shared computer, used where there is one
BLENDER = need("blender")


def blender(job, mem=10, kind=None):
    q = [str(HEAVY), "--kind", "gpu" if MAC else kind or "cpu", "--mem", str(mem), "--"] if HEAVY.exists() else []
    p = subprocess.Popen([*q, "nice", "-n", "10", BLENDER, "-b", "--factory-startup", *(["-t", "3"] if kind == "quick" and not MAC else []), "-P", str(ROOT / "film/stage.py"), "--", str(job)], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); tail = []
    for l in p.stdout:
        tail = (tail + [l])[-40:]
        if l.startswith(("SHOT", "FRAME", "STILL", "Traceback", "Error")): print("  " + l.strip(), flush=True)
    if p.wait() == 0 and any("STAGE MORE" in l for l in tail): return blender(job, mem, kind)
    if p.returncode or not any(l.startswith("STAGE DONE") for l in tail): raise SystemExit("Blender stopped:\n" + "".join(tail))


def frame(folder, row, t, shot, k, acc, rng, res):
    """One film frame: a kept picture, or a mix of two, pushed in a little, then glow, grain and words."""
    i, j, share, gain, z = row; w, h = res

    def get(n):
        im = Image.open(folder / f"{shot['name']}_{int(n):04d}.png").convert("RGB"); W, H = im.size
        return np.asarray(im if (W, H) == (w, h) and z == 1 else im.resize((w, h), Image.LANCZOS, box=(W * (0.5 - 0.5 / z), H * (0.5 - 0.5 / z), W * (0.5 + 0.5 / z), H * (0.5 + 0.5 / z)))).astype(np.float32) / 255
    a = get(i)
    if share > 0 and i != j: a = a * (1 - share) + get(j) * share
    a = a * gain; s = a[: h // 8 * 8, : w // 8 * 8].reshape(h // 8, 8, w // 8, 8, 3).mean((1, 3)); b = np.clip(s.max(-1, keepdims=True) - 0.72, 0, 1) * s * 2.2      # light spills a little around what glows
    b = gaussian_filter(b, (3.2 * k, 3.2 * k, 0)) + 0.6 * gaussian_filter(b, (10 * k, 10 * k, 0)); b = zoom(b, (h / b.shape[0], w / b.shape[1], 1), order=1); a = 1 - (1 - a) * (1 - np.clip(0.55 * b, 0, 1))
    a += rng[int(t * 1000) % len(rng)]                                    # fine grain: black gradients do not band
    return (np.clip(words.put(np.clip(a, 0, 1), shot["words"], t, k, acc), 0, 1) * 255 + 0.5).astype(np.uint8)


def assemble(reel, out, res, mp4, crf=16):
    """reel: [(shot, folder of its pictures, accent colour)] in film order."""
    fps = shots.FPS; n = sum(len(s["play"]) for s, _, _ in reel); k = res[0] / 1920; rng = np.random.default_rng(1).normal(0, 0.0045, (7, res[1], res[0], 1)).astype(np.float32); ev, cuts, at = [], [], 0.0
    for s, _, _ in reel: cuts.append(at); ev += [(at + t, kind, g) for t, kind, g in s["sounds"]]; at += len(s["play"]) / fps
    sound.mix(out / "sound.wav", n / fps, ev, cuts)
    p = subprocess.Popen(["nice", "-n", "10", "ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{res[0]}x{res[1]}", "-r", str(fps), "-i", "-", "-i", str(out / "sound.wav"), "-threads", "4", "-c:v", "libx264", "-preset", "medium", "-crf", str(crf), "-vf", "scale=out_color_matrix=bt709", "-pix_fmt", "yuv420p", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-c:a", "aac", "-b:a", "192k", "-shortest", "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE)
    for s, fr, acc in reel:
        for f, row in enumerate(s["play"]): p.stdin.write(frame(fr, row, f / fps, s, k, acc, rng, res).tobytes())
    p.stdin.close()
    if p.wait(): raise SystemExit("ffmpeg failed")
    return n / fps


def prepare(film, out, engine, samples, size, minutes):
    """Job file plus a check which pictures are still good: a shot's pictures go only when that shot has changed."""
    job = shots.write(film, out, engine, samples, size, minutes=minutes); fr = out / "frames"; fr.mkdir(exist_ok=True); stage = (ROOT / "film/stage.py").read_bytes() + (film.rig.dir / "machine.glb").read_bytes()
    for s in film.shots:
        h = hashlib.sha1(stage + json.dumps([size, engine, s["layers"], samples, s.get("scale", 1), s["turn"]]).encode())
        for k in sorted(film.data):
            if k.startswith(s["name"] + "."): h.update(np.round(np.asarray(film.data[k], float), 6).tobytes())
        mark = out / f"{s['name']}.key"
        if not mark.exists() or mark.read_text() != h.hexdigest(): [p.unlink() for p in fr.glob(f"{s['name']}_*.png")]; mark.write_text(h.hexdigest())
    return job


def main():
    a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--draft", action="store_true"); a.add_argument("--only"); a.add_argument("--short", action="store_true", help="about 32 s in place of 45"); a.add_argument("--minutes", type=float, default=7, help="longest turn in the shared queue"); a.add_argument("--guest", help="another machine, shown for one beat before the end"); a.add_argument("--out"); a.add_argument("--size"); a.add_argument("--engine", default="eevee" if MAC else "cycles"); a.add_argument("--samples", type=int); a.add_argument("--no-render", action="store_true"); a = a.parse_args(); t0 = time.time()
    base = Path(a.out) if a.out else ROOT / "machines" / a.machine / "build/film"; out = (base / ("draft" if a.draft else "final")).resolve(); cyc = a.engine == "cycles"; res = ((1280, 720) if cyc else (960, 540)) if a.draft else (1920, 1080)
    size = tuple(map(int, a.size.split("x"))) if a.size else (640, 360) if a.draft and cyc else (1280, 720) if cyc and not MAC else res; res = size if MAC and a.size else res; samples = a.samples or ((4 if a.draft else 8 if not MAC else 32) if cyc else 16 if a.draft else 48)
    films = [(shots.Film(a.machine, a.short).board(set(a.only.split(",")) if a.only else None), out)]
    if a.guest: films.append((shots.Film(a.guest, a.short).guest(), out / "guest"))
    jobs = [prepare(f, o, a.engine, samples, size, a.minutes) for f, o in films]; reel = [(s, o / "frames", words.accent(f.rig.d)) for f, o in films for s in f.shots]; reel.sort(key=lambda x: x[0]["name"])      # names begin with the place in the film
    n = sum(len(s["play"]) for s, _, _ in reel); print(f"{len(reel)} shots, {n / shots.FPS:.1f} s of film, {sum(s['F'] for s, _, _ in reel)} pictures to make at {size[0]}x{size[1]}, {samples} samples", flush=True); t1 = time.time()
    if not a.no_render: [blender(j, 4) for j in jobs]
    t2 = time.time(); mp4 = out.parent / f"{a.machine}{'_draft' if a.draft else ''}.mp4"; s = assemble(reel, out, res, mp4, 20 if a.draft else 16)
    print(f"{mp4}  {s:.1f} s; render and waiting {t2 - t1:.0f} s, captions and encoding {time.time() - t2:.0f} s, all {time.time() - t0:.0f} s")


if __name__ == "__main__": main()
