"""C8: photos taken the way the rig takes them rebuild a 100 mm object within 0.5 mm.
`uv run python checks/c8_rebuild.py`         measures the saved rebuild again and plants faults (about a minute)
`uv run python checks/c8_rebuild.py --full`  renders, rebuilds and measures from nothing (an hour or so)"""
import json, subprocess, sys, time
from pathlib import Path
import numpy as np, trimesh
R = Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R))
from machines.rig.rebuild import measure as M

# Pass or fail follows the plan's limit, 0.5 mm on average, taken both ways, and the size. The coverage goal is the rig team's own: it is printed as MISSED, never hidden.
# This split was made after the first result was known (DECISIONS.md); the goal itself was not lowered.
LIMIT = dict(all_mean_mm=.5, back_mean_mm=.5, scale_error_pct=.5); GOAL = .95
def verdict(r): return [k for k, v in LIMIT.items() if abs(r[k]) > v]
bad = []
def say(ok, what):
    print(("ok   " if ok else "FAIL ") + what, flush=True)
    if not ok: bad.append(what)

P = R / "machines/rig/proof"; best = json.loads((P / "result.json").read_text())
if "--full" in sys.argv:
    b = best["set"]; subprocess.run(["bash", str(R / "machines/rig/rebuild/run.sh"), "c8full", str(b["heights"]), str(b["per"]), str(b["res"]), b["mat"], b["detail"], "77"], check=True, cwd=R)
    mesh = trimesh.load(R / ".tmp/rig/sets/c8full/out/rebuilt.ply")
elif not (P / "rebuilt.ply").exists(): sys.exit("The saved rebuild (17 MB) is not in git. Make it again with --full: it needs Blender and about an hour.")
else: mesh = trimesh.load(P / "rebuilt.ply")
true = trimesh.load(M.TRUE); t0 = time.time(); show = lambda r: f"every point {r['all_mean_mm']} mm; without points nearer to the mat: mean {r['mean_mm']} mm, 95% under {r['p95_mm']} mm; back {r['back_mean_mm']} / {r['back_p95_mm']} mm; {r['coverage_1mm']:.1%} covered; size off by {r['scale_error_pct']}%"
def judge(what, r):
    v = verdict(r); say(not v, f"{what}: {r['all_mean_mm']} mm from rebuilt to true, {r['back_mean_mm']} mm from true to rebuilt, on average (the plan's limit: 0.5). {', '.join(v)} " + show(r))
    print(("ok   our own goal" if r["coverage_1mm"] >= GOAL else "MISSED, our own goal") + f": {r['coverage_1mm']:.1%} of {GOAL:.0%} of the true surface is within 1 mm of the rebuild"); return set(v)
r = M.compare(mesh, true); clean = {True: judge(f"{best['set']['photos']} photos, {best['set']['mat']} mat, best turn and shift", r)}
print("     aligned by turning {} degrees and shifting {} mm, never by scaling; left out: the foot it stands on ({:.1%} of the surface)".format(r["align_turn_deg"], r["align_shift_mm"], r["contact_left_out"]))
q = M.compare(mesh, true, align=False, n=30000); clean[False] = judge("no alignment at all, straight from the printed markers", q)

def plant(what, change, **k):
    g = mesh.copy(); g = change(g) or g; r = M.compare(g, true, n=30000, **k); new = [x for x in verdict(r) if x not in clean[k.get("align", True)]]      # a limit that the unspoiled model already misses proves nothing
    say(bool(new), f"{what} is caught ({', '.join(new) or 'by no limit that the unspoiled model keeps'}): " + show(r))
plant("a rebuild 1% too big", lambda g: g.apply_scale(1.01))
plant("a rebuild shifted by 1 mm, where the markers put it", lambda g: g.apply_translation((.7, .7, .2)), align=False)
def blur(g):       # a hand-worked surface smeared by about 1 mm: every vertex moved 1 mm out, as a too-thick rebuild would be
    g.vertices = g.vertices + g.vertex_normals * 1.0
plant("a surface 1 mm too fat", blur)
def rough(g): g.vertices = g.vertices + np.random.default_rng(0).normal(0, 1.0, g.vertices.shape)
plant("a surface with 1 mm of noise", rough)
plant("a missing back half", lambda g: (g.update_faces(g.triangles_center[:, 0] > 0), g)[1])
print(f"{time.time() - t0:.0f} s, {len(bad)} failed"); sys.exit(bool(bad))
