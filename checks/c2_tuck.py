"""C2 for Tuck: the fit proof passes, and the same proof fails when a part is made too big or a design rule is broken.
`uv run python checks/c2_tuck.py` (a minute or two on a quiet machine)"""
import json, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from forge.assembly import load
from forge.fit import Fit

t0 = time.time(); bad = []
def say(ok, what):
    print(("ok   " if ok else "FAIL ") + what, flush=True)
    if not ok: bad.append(what)

m = load("tuck"); f = Fit(m); r = f.all()
say(r["ok"], f"fit: {r['items']} items, {r['screws']} screws, {r['poses_tested']} poses" + ("" if r["ok"] else " " + json.dumps({k: v for k, v in r.items() if isinstance(v, list) and v}, default=str)[:1500]))

# the numbers in the brief
T = m.fk(m.stand); com = sum(m.mass(i) * m.mesh(i).center_mass for i in m.items) / sum(m.mass(i) for i in m.items); P = np.array([x.pos for x in m.feet])
say(m.total_mass() <= 480, f"mass {m.total_mass():.0f} g of 480")
say(m.spec["belly_clear_mm"]["value"] >= 12, f"belly clears the floor by {m.spec['belly_clear_mm']['value']} mm")
say(m.spec["foot_lift_mm"]["value"] >= 15, f"feet lift {m.spec['foot_lift_mm']['value']} mm")
say(abs(com[0]) < P[:, 0].max() * .5 and abs(com[1]) < P[:, 1].max() * .5, f"centre of mass {com.round(1)} well inside the feet at x +-{P[:, 0].max():.0f}, y +-{P[:, 1].max():.0f}")
ears = {s.name: f.bite(s) for s in m.screws if s.name.startswith("scr_servo_")}
say(min(ears.values()) >= 5, f"{len(ears)} servo ear screws hold {min(ears.values()):.2f} mm of thread or more")
def held(m):      # mm of the leg's plastic squeezed between the middle screw's head and the horn, at the thinnest of 24 places round the screw
    out = {}
    for s in m.screws:
        if not (s.name.startswith("scr_horn_") and s.name.endswith("_c")): continue
        a = np.array(s.axis, float); x = np.cross(a, (0, 0, 1) if abs(a[2]) < .9 else (1, 0, 0)); x /= np.linalg.norm(x); y = np.cross(a, x); parts = [i for i in m.printed if i.link == s.link]; d = np.arange(.05, 4, .1)
        ring = np.array([np.array(s.head) + 2.1 * (np.cos(t) * x + np.sin(t) * y) + k * a for t in np.linspace(0, 2 * np.pi, 24, endpoint=False) for k in d]); hit = np.any([m.mesh(i).contains(ring) for i in parts], axis=0).reshape(24, -1)
        out[s.name] = float(hit.sum(1).min() * .1)
    return out
h = held(m); say(len(h) == 9 and min(h.values()) >= 1.6, f"{len(h)} middle screws hold their leg or head by {min(h.values()):.1f} mm of plastic against the metal shaft")
import manifold3d as mf
_man = lambda a: mf.Manifold(mf.Mesh(np.asarray(a.vertices, np.float32), np.asarray(a.faces, np.uint32)))
def gap(m):       # legs against the tray one degree past the end of travel, where the walk really goes
    lo = 9.0; tr = _man(m.mesh(m.by_name["tray"]))
    for l in ("fl", "fr", "rl", "rr"):
        for hip in (-46, -30, 46):
            for knee in (-5, 30, 65):
                Q = m.fk({f"{l}_hip": np.radians(hip), f"{l}_knee": np.radians(knee)})
                for i in (f"upper_{l}", f"lower_{l}"): lo = min(lo, tr.min_gap(_man(m.mesh(m.by_name[i])).transform(np.asarray(Q[m.by_name[i].link])[:3, :4]), 3.0))
    return lo
say(gap(m) >= .4, f"legs keep {gap(m):.2f} mm from the tray one degree past the end of their travel")
beds = [i.name for i in m.printed if not all(np.sort(m.mesh(i).extents)[:2] < 246)]; say(not beds, "every part fits a 256 mm bed " + str(beds))

# the proof must be able to fail
g = Fit(m, inflate={"lower_fl": 0.8}); s = g.static() + g.sweep(3, 20); say(any("lower_fl" in (x["a"], x["b"]) for x in s), "a lower leg 0.8 mm too fat is caught")
g = Fit(m, inflate={"servo_rr_hip": 0.5}); say(any("servo_rr_hip" in (x["a"], x["b"]) for x in g.static()), "a servo 0.5 mm too big is caught")
m4 = load("tuck"); from forge.families.solid import box, tm; t = m4.by_name["tray"]; t.shape = tm(f.solid["tray"] - box(14.0, 16.4, 20, 40, 30, 60)); m4.__dict__.pop("_mesh", None); say(any(x["screw"] == "scr_servo_fl_hip_0" for x in Fit(m4).grip()), "the open screw holes of the first tray are caught")
m2 = load("tuck"); w = next(x for x in m2.wires if "knee" in x.name); w.length = 60; say(bool(Fit(m2).wires()), "a lead that is too short is caught")
print(f"{time.time() - t0:.0f} s"); sys.exit(bool(bad))
