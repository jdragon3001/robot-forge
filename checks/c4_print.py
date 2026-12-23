"""C4: good and bad meshes are sorted correctly, mass matches the slicer, and every machine becomes plates.
Slices through forge.plates, which skips a machine whose meshes have not changed.
--meshes: only the mesh tests, no slicer. Machine names as arguments: only those machines."""
import json, sys; sys.path.insert(0, ".")
from pathlib import Path
import trimesh
from forge import plates, rules
from forge.assembly import load
from forge.printcheck import best_orientation, fits_bed, min_wall, overhang_report, sound_solid

bad = 0
def say(ok, *t):
    global bad; bad += not ok; print("ok  " if ok else "FAIL", *t, flush=True)

box = trimesh.creation.box
def holed(): m = box((20, 20, 20)); m.update_faces([k > 0 for k in range(12)]); return m
def flipped():
    m = box((20, 20, 20)); f = m.faces.copy(); f[0] = f[0][::-1]; return trimesh.Trimesh(m.vertices, f, process=False)
def pair(): return trimesh.util.concatenate([box((9, 9, 9)), box((9, 9, 9)).apply_translation((20, 0, 0))])
def bubble():
    v = box((5, 5, 5)); v.invert(); return trimesh.util.concatenate([box((20, 20, 20)), v])
TESTS = dict(sound=lambda m: sound_solid(m)["ok"], bed=lambda m: fits_bed(m)["ok"], wall=lambda m: min_wall(m)["ok"])
CASES = [   # name, mesh, the tests that must fail
    ("cube", box((20, 20, 20)), set()), ("tube", trimesh.creation.annulus(8, 10, 20), set()), ("cube with a bubble", bubble(), set()),
    ("280 mm bar, fits diagonally", box((280, 10, 10)), set()), ("open", holed(), {"sound"}), ("one face flipped", flipped(), {"sound"}),
    ("two bodies", pair(), {"sound"}), ("0.3 mm wall", box((40, 0.3, 20)), {"wall"}), ("0.3 mm tube", trimesh.creation.annulus(9.7, 10, 20), {"wall"}),
    ("300 x 100 plate", box((300, 100, 5)), {"bed"}), ("300 mm tall", box((20, 20, 300)), {"bed"}), ("400 mm long", box((400, 20, 20)), {"bed"}),
]
for name, m, want in CASES:
    got = {k for k, f in TESTS.items() if not f(m)}; say(got == want, f"{name}: fails {sorted(got) or 'nothing'}")

tee = trimesh.util.concatenate([box((10, 10, 20)), box((40, 10, 5)).apply_translation((0, 0, 12.5))])
up, r = best_orientation(tee); say(overhang_report(tee)["share"] > .1 and r["share"] < .02, f"T shape: overhang {overhang_report(tee)['share']:.0%} upright, {r['share']:.0%} turned to {up}")
wedge = trimesh.creation.extrude_polygon(__import__("shapely").Polygon([(0, 0), (30, 0), (30, 8), (8, 8), (8, 20), (0, 20)]), 6)
turn = wedge.copy().apply_transform(trimesh.transformations.euler_matrix(.4, 1.1, -.7)); mir = turn.copy(); mir.apply_scale((-1, 1, 1))
chir = trimesh.boolean.union([wedge, box((6, 6, 10)).apply_translation((4, 4, 8))]); cm = chir.copy(); cm.apply_scale((-1, 1, 1))
cr = cm.copy().apply_transform(trimesh.transformations.euler_matrix(1.0, .3, .5))
say(plates.twin(wedge, turn) == "identical" and plates.twin(wedge, mir) == "identical" and plates.twin(chir, cr) == "mirrored" and plates.twin(wedge, box((20, 18, 10))) is None, "twins: turned, mirrored and different parts told apart")

only = [a for a in sys.argv[1:] if not a.startswith("--")]
for d in [] if "--meshes" in sys.argv else sorted(Path("machines").iterdir()):
    if only and d.name not in only: continue
    if not (d / "design.py").exists(): continue
    try: r = plates.write(load(d.name))
    except Exception as e: say(False, f"{d.name}: {type(e).__name__}: {str(e)[:200]}"); continue
    t = r["totals"]; off = [(abs(p["grams_estimate"] / p["grams"] - 1), n) for n, p in r["parts"].items() if p.get("grams")]
    worst = max(off, default=(1, "nothing sliced")); est = sum(p.get("grams_estimate", 0) for p in r["parts"].values())
    say(r["ok"], f"{d.name}: {t['parts']} parts, {t['beds']} beds, {t['grams']} g, {t['hours']} h, ${t['filament_usd']}; estimate off by {100 * (est / (t['parts_grams'] or 1) - 1):+.1f}% in total, worst {100 * worst[0]:.0f}% ({worst[1]})", *r["problems"])
    thin = [n for n, p in r["parts"].items() if p.get("thin_wall")]
    if thin: print("note", d.name, "walls under two lines:", ", ".join(thin))
sys.exit(bool(bad))
