"""C2 for the rig: it goes together, the gears mesh, the camera sees the object and nothing else of the rig, the servo can hold the phone,
and planted faults are caught. Writes machines/rig/build/walk.json, the holding load that forge.power reads.
`uv run python checks/c2_rig.py`"""
import json, math, sys, time
from pathlib import Path
import numpy as np, trimesh
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from forge.assembly import load, part
from forge.fit import Fit, EPS_VOL
from forge.families import turntable as tt

t0 = time.time(); bad = []
def say(ok, what):
    print(("ok   " if ok else "FAIL ") + what, flush=True)
    if not ok: bad.append(what)

m = load("rig"); f = Fit(m); r = f.all(); open("machines/rig/build/fit.json", "w").write(json.dumps(r, indent=1, default=float)); s = tt.RigSpec(); z = tt.layout(s); J = {j.name: j for j in m.joints}
say(r["ok"], f"fit: {r['items']} items, {r['screws']} screws, {r['poses_tested']} poses" + ("" if r["ok"] else " " + json.dumps({k: v for k, v in r.items() if isinstance(v, list) and v}, default=str)[:3000]))

# gears turn together: the free sweep in forge.fit cannot know that, so it is told to look away and this looks instead
def mesh(fit, arms, off=0.0, slip=0.0):
    out = 0.0
    for a in arms: T = m.fk(dict(arm=a, pinion=tt.RATIO * a + off + slip)); out = max(out, fit.overlap("pinion", "inner_arm", T["pinion"], T["arm"]))
    return out
arms = np.r_[np.linspace(J["arm"].lo, J["arm"].hi, 21), np.linspace(0, 2 * math.pi / tt.Z2, 9)]
v = mesh(f, arms); say(v < EPS_VOL, f"gear teeth roll without biting at {len(arms)} arm angles (worst {v:.2f} mm3)")
play = next((d for d in np.arange(.25, 12, .25) if mesh(f, [0], math.radians(d)) > .3 and mesh(f, [0], -math.radians(d)) > .3), None)
say(play is not None and play / tt.RATIO < 1.5, f"teeth meet after {play} degrees of the small gear: {play and round(play / tt.RATIO, 2)} degrees of play at the arm")
say(mesh(f, [0], math.pi / tt.Z1) > 5, "a small gear put on half a tooth wrong is caught")

# the camera: right distance, looking at the middle, view free
aim = np.array([0, 0, z.zp]); P = tt.camera_poses(m, 3, 4); dist = [np.linalg.norm(c[:3, 3] - aim) for _, c, _ in P]; off = [np.linalg.norm(np.cross(aim - c[:3, 3], -c[:3, 2])) for _, c, _ in P]
say(np.ptp(dist) < 1e-6 and abs(dist[0] - s.lens_r) < 1e-6 and max(off) < 1e-6, f"lens {dist[0]:.0f} mm from the middle of the object at every height, aimed at it")
def blocked(m, items=None):
    a = np.linspace(0, 2 * np.pi, 16, endpoint=False); see = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), np.full(16, h)] for r, h in ((84, z.plate + .3), (60, z.plate + 1), (60, z.plate + 60), (60, z.plate + 120), (30, z.plate + 120))]); out = {}
    for q, C, _ in P[::4]:
        T = m.fk(q); o = C[:3, 3]; d = see - o; L = np.linalg.norm(d, axis=1)
        for i in m.items:
            if i.kind == "screw" or i.link == "plate" or i.name == "phone": continue
            g = m.mesh(i).copy(); g.apply_transform(T[i.link]); h, ray, _ = g.ray.intersects_location(np.repeat(o[None], len(d), 0), d / L[:, None])
            if len(h) and (np.linalg.norm(h - o, axis=1) < L[ray] - .5).any(): out[i.name] = out.get(i.name, 0) + 1
    return out
say(not blocked(m), f"nothing of the rig stands between lens and object {blocked(m) or ''}")
def behind(m, h=120):
    """Share of the view past a 120 mm tall object, at the lowest camera, that ends on the dark wall or the plate, not in the room."""
    q, C, _ = P[0]; o = C[:3, 3]; y, k = np.meshgrid(np.linspace(-60, 60, 13), np.linspace(1, h, 12)); see = np.c_[0 * y.ravel(), y.ravel(), z.plate + k.ravel()]; d = see - o; d /= np.linalg.norm(d, axis=1)[:, None]
    hit = np.zeros(len(d), bool)
    for n in ("cove", "plate"): hit[np.unique(m.mesh(n).ray.intersects_location(np.repeat(o[None], len(d), 0), d)[1])] = True
    return hit.mean()
say(behind(m) == 1, f"{behind(m):.0%} of the view past a 120 x 120 mm object ends on the dark wall or the plate at {s.low:.0f} degrees")

# holding the phone
stall = np.interp(5.0, [4.8, 6.0], [part("mg90s")["servo"]["stall_nm"][k] for k in ("4.8", "6.0")]); EFF = .85        # printed spur gear, [GUESS]
H = np.linspace(J["arm"].lo, J["arm"].hi, s.heights); load_ = [abs(tt.arm_load(m, a)) / tt.RATIO / EFF / stall for a in H]
say(np.mean(load_) < .6 and max(load_) < .8, f"servo holds the phone at {np.mean(load_):.0%} of stall on average, {max(load_):.0%} at worst ({', '.join(f'{x:.0%}' for x in load_)} from low to high)")
no = [i for i in m.items if i.name == "shot"][0]; keep = no.mass_g; no.mass_g = 0; bare = [abs(tt.arm_load(m, a)) / tt.RATIO / EFF / stall for a in H]; no.mass_g = keep
say(np.mean(bare) > .6, f"without the shot the same check fails ({np.mean(bare):.0%} on average)")
b = Path("machines/rig/build"); b.mkdir(exist_ok=True); (b / "walk.json").write_text(json.dumps(dict(what="share of servo stall torque needed to hold the arm; nothing walks", torque_frac=round(float(np.mean(load_)), 3), worst=round(float(max(load_)), 3), gear_efficiency_guess=EFF)))

# it stands: weight inside the feet at both ends of the arm's travel
feet = trimesh.points.PointCloud([m.mesh(i).bounds.mean(0) for i in m.items if i.name.startswith("foot_")]).vertices[:, :2]
def margin(q):
    T = m.fk(q); M = sum(m.mass(i) for i in m.items); c = sum(m.mass(i) * (T[i.link] @ np.r_[m.mesh(i).center_mass, 1])[:2 + 2] for i in m.items)[:2] / M
    from shapely import Polygon, Point
    g = Polygon(feet).convex_hull; return (1 if g.contains(Point(c)) else -1) * g.exterior.distance(Point(c)), c
k = {n: margin(m.poses[n]) for n in ("low", "high")}; say(min(v[0] for v in k.values()) > 25, "weight stays inside the feet by " + ", ".join(f"{v[0]:.0f} mm ({n})" for n, v in k.items()))

# phones from 65 to 85 mm
et = tt.arm_frame(z)[:3, 1]; c = f.solid["cradle"]
for w in (65, 85):
    T = np.eye(4); T[:3, 3] = et * (w - 72); j = f.move(f.solid["jaw"], T); v = (j ^ c).volume() + sum((j ^ f.solid[f"scr_jaw_{k}"]).volume() for k in (0, 1)); say(v < 1, f"jaw reaches a {w} mm phone ({v:.1f} mm3 in the way)")
beds = [i.name for i in m.printed if not __import__("forge.printcheck", fromlist=["x"]).fits_bed(m.mesh(i), up=i.print_up or (0, 0, 1))["ok"]]; say(not beds, f"every part fits a 256 mm bed {beds}")

# the proof must be able to fail
g = Fit(m, inflate={"servo_lift": .5}); say(any("servo_lift" in (x["a"], x["b"]) for x in g.static()), "a servo 0.5 mm too big is caught")
g = Fit(m, inflate={"plate": 2.5}); say(any("plate" in (x["a"], x["b"]) for x in g.sweep(3, 9)), "a plate 2.5 mm too big is caught")
m2 = load("rig"); next(i for i in m2.items if i.name == "cove").shape.apply_transform(trimesh.transformations.rotation_matrix(math.pi, (0, 0, 1))); m2.__dict__.pop("_mesh", None); say(bool(blocked(m2)), "a dark wall on the wrong side, in front of the lens, is caught")
print(f"{time.time() - t0:.0f} s"); sys.exit(bool(bad))
