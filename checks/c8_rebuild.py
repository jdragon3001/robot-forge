"""C8: photos taken the way the rig takes them rebuild a 100 mm object within 0.5 mm.
`uv run python checks/c8_rebuild.py`         measures the saved rebuild again and plants faults (about a minute)
`uv run python checks/c8_rebuild.py --full`  renders, rebuilds and measures from nothing (an hour or so, through the heavy queue)"""
import json, subprocess, sys, time
from pathlib import Path
import numpy as np, trimesh
R = Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R))
from machines.rig.rebuild import measure as M

LIMIT = dict(mean_mm=.5, back_mean_mm=.5, coverage_1mm=.95, scale_error_pct=.5)
def verdict(r): return [k for k, v in LIMIT.items() if (r[k] < v if k.startswith("coverage") else abs(r[k]) > v)]
bad = []
def say(ok, what):
    print(("ok   " if ok else "FAIL ") + what, flush=True)
    if not ok: bad.append(what)

P = R / "machines/rig/proof"; best = json.loads((P / "result.json").read_text())
if "--full" in sys.argv:
    b = best["set"]; subprocess.run(["bash", str(R / "machines/rig/rebuild/run.sh"), "c8full", str(b["heights"]), str(b["per"]), str(b["res"]), b["mat"], b["detail"], "77"], check=True, cwd=R)
    mesh = trimesh.load(R / ".tmp/rig/sets/c8full/out/rebuilt.ply")
else: mesh = trimesh.load(P / "rebuilt.ply")
true = trimesh.load(M.TRUE); t0 = time.time(); show = lambda r: f"mean {r['mean_mm']} mm, 95% under {r['p95_mm']} mm; back {r['back_mean_mm']} / {r['back_p95_mm']} mm; {r['coverage_1mm']:.1%} covered; size off by {r['scale_error_pct']}%"
r = M.compare(mesh, true); say(not verdict(r), f"{best['set']['photos']} photos, {best['set']['mat']} mat: " + show(r))
print("     aligned by turning {} degrees and shifting {} mm, never by scaling; left out: the foot it stands on ({:.1%} of the surface)".format(r["align_turn_deg"], r["align_shift_mm"], r["contact_left_out"]))
q = M.compare(mesh, true, align=False, n=30000); say(not verdict(q), "with no alignment at all, straight from the printed markers: " + show(q))

def plant(what, change, **k):
    g = mesh.copy(); g = change(g) or g; r = M.compare(g, true, n=30000, **k); say(bool(verdict(r)), f"{what} is caught ({', '.join(verdict(r)) or 'nothing'}): " + show(r))
plant("a rebuild 1% too big", lambda g: g.apply_scale(1.01))
plant("a rebuild shifted by 1 mm, where the markers put it", lambda g: g.apply_translation((.7, .7, .2)), align=False)
def blur(g):       # a hand-worked surface smeared by about 1 mm: every vertex moved 1 mm out, as a too-thick rebuild would be
    g.vertices = g.vertices + g.vertex_normals * 1.0
plant("a surface 1 mm too fat", blur)
def rough(g): g.vertices = g.vertices + np.random.default_rng(0).normal(0, 1.0, g.vertices.shape)
plant("a surface with 1 mm of noise", rough)
plant("a missing back half", lambda g: (g.update_faces(g.triangles_center[:, 0] > 0), g)[1])
print(f"{time.time() - t0:.0f} s"); sys.exit(bool(bad))
