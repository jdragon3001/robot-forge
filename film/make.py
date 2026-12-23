"""One command from a machine to its film.
python -m film.make <machine> [--draft] [--only 1,3] [--out DIR] [--engine eevee|cycles] [--size 1920x1080] [--samples N] [--no-render]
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

HEAVY = ROOT.parent.parent / "plans/tools/heavy"
BLENDER = need("blender")


def blender(job, mem=10):
    q = [str(HEAVY), "--kind", "gpu" if MAC else "cpu", "--mem", str(mem), "--"] if HEAVY.exists() else []
    p = subprocess.Popen([*q, "nice", "-n", "10", BLENDER, "-b", "--factory-startup", "-P", str(ROOT / "film/stage.py"), "--", str(job)], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); tail = []
    for l in p.stdout:
        tail = (tail + [l])[-40:]
        if l.startswith(("SHOT", "FRAME", "STILL", "Traceback", "Error")): print("  " + l.strip(), flush=True)
    if p.wait() == 0 and any("STAGE MORE" in l for l in tail): return blender(job, mem)
    if p.returncode or not any("STAGE DONE" in l for l in tail): raise SystemExit("Blender stopped:\n" + "".join(tail))


def frame(path, t, shot, k, acc, rng, res):
    im = Image.open(path).convert("RGB"); im = im if im.size == tuple(res) else im.resize(res, Image.LANCZOS)
    a = np.asarray(im).astype(np.float32) / 255; h, w = a.shape[:2]
    s = a[: h // 8 * 8, : w // 8 * 8].reshape(h // 8, 8, w // 8, 8, 3).mean((1, 3)); b = np.clip(s.max(-1, keepdims=True) - 0.72, 0, 1) * s * 2.2      # light spills a little around what glows
    b = gaussian_filter(b, (3.2 * k, 3.2 * k, 0)) + 0.6 * gaussian_filter(b, (10 * k, 10 * k, 0)); b = zoom(b, (h / b.shape[0], w / b.shape[1], 1), order=1); a = 1 - (1 - a) * (1 - np.clip(0.55 * b, 0, 1))
    a += rng.normal(0, 0.0045, (h, w, 1)).astype(np.float32)                                    # fine grain: black gradients do not band
    return (np.clip(words.put(np.clip(a, 0, 1), shot["words"], t, k, acc), 0, 1) * 255 + 0.5).astype(np.uint8)


def assemble(film, out, res, mp4, crf=16):
    fps = shots.FPS; n = sum(s["F"] for s in film.shots); k = res[0] / 1920; acc = words.accent(film.rig.d); rng = np.random.default_rng(1); ev, cuts, at = [], [], 0.0
    for s in film.shots: cuts.append(at); ev += [(at + t, kind, g) for t, kind, g in s["sounds"]]; at += s["F"] / fps
    sound.mix(out / "sound.wav", n / fps, ev, cuts)
    p = subprocess.Popen(["nice", "-n", "10", "ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{res[0]}x{res[1]}", "-r", str(fps), "-i", "-", "-i", str(out / "sound.wav"), "-threads", "4", "-c:v", "libx264", "-preset", "medium", "-crf", str(crf), "-vf", "scale=out_color_matrix=bt709", "-pix_fmt", "yuv420p", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-c:a", "aac", "-b:a", "192k", "-shortest", "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE)
    for s in film.shots:
        for f in range(s["F"]): p.stdin.write(frame(out / "frames" / f"{s['name']}_{f:04d}.png", f / fps, s, k, acc, rng, res).tobytes())
    p.stdin.close()
    if p.wait(): raise SystemExit("ffmpeg failed")
    return n / fps


def main():
    a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--draft", action="store_true"); a.add_argument("--only"); a.add_argument("--out"); a.add_argument("--size"); a.add_argument("--engine", default="eevee" if MAC else "cycles"); a.add_argument("--samples", type=int); a.add_argument("--no-render", action="store_true"); a = a.parse_args(); t0 = time.time()
    film = shots.Film(a.machine).board(set(a.only.split(",")) if a.only else None); base = Path(a.out) if a.out else ROOT / "machines" / a.machine / "build/film"; out = (base / ("draft" if a.draft else "final")).resolve(); cyc = a.engine == "cycles"; res = (960, 540) if a.draft else (1920, 1080)
    size = tuple(map(int, a.size.split("x"))) if a.size else (640, 360) if a.draft and cyc else (1280, 720) if cyc and not MAC else res
    job = shots.write(film, out, a.engine, a.samples or ((6 if a.draft else 16) if cyc else 16 if a.draft else 48), size, minutes=7); fr = out / "frames"; fr.mkdir(exist_ok=True); stage = (ROOT / "film/stage.py").read_bytes() + (film.rig.dir / "machine.glb").read_bytes()
    for s in film.shots:                       # frames of a shot are thrown away only when that shot has changed
        h = hashlib.sha1(stage + json.dumps([size, a.engine, s["layers"], json.loads(job.read_text())["samples"]]).encode())
        for k in sorted(film.data):
            if k.startswith(s["name"] + "."): h.update(np.round(np.asarray(film.data[k], float), 6).tobytes())
        mark = out / f"{s['name']}.key"
        if not mark.exists() or mark.read_text() != h.hexdigest(): [p.unlink() for p in fr.glob(f"{s['name']}_*.png")]; mark.write_text(h.hexdigest())
    n = sum(s["F"] for s in film.shots); print(f"{len(film.shots)} shots, {n} frames, {n / shots.FPS:.1f} s of film"); t1 = time.time()
    if not a.no_render: blender(job)
    t2 = time.time(); mp4 = out.parent / f"{a.machine}{'_draft' if a.draft else ''}.mp4"; s = assemble(film, out, res, mp4, 20 if a.draft else 16)
    print(f"{mp4}  {s:.1f} s; render and waiting {t2 - t1:.0f} s, captions and encoding {time.time() - t2:.0f} s, all {time.time() - t0:.0f} s")


if __name__ == "__main__": main()
