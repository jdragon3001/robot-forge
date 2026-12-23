"""C2 for Tuck: the fit proof passes, and the same proof fails when a part is made too big or a design rule is broken.
`uv run python checks/c2_tuck.py` (a minute or two on a quiet machine)"""
import json, os, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
if hasattr(os, "sched_setaffinity"): os.sched_setaffinity(0, sorted(os.sched_getaffinity(0))[-2:])      # Linux: manifold3d spins on every core it sees
from forge.assembly import load, Screw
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
def bite(s):      # mm of thread inside the printed part it screws into
    last = m.by_name[s.joins[-1]]; g = m.mesh(last); a = np.asarray(s.axis); L = float(s.size.split("x")[1]); u = np.cross(a, (0, 0, 1) if abs(a[2]) < .9 else (1, 0, 0)); u /= np.linalg.norm(u)
    n = np.arange(.25, L, .25); rad = float(s.size[1:].split("x")[0]) / 2 + .15
    return .25 * sum(np.all(g.contains([np.asarray(s.head) + a * t + rad * v for v in (u, -u, np.cross(a, u), -np.cross(a, u))])) for t in n)
ears = {s.name: bite(s) for s in m.screws if s.name.startswith("scr_servo_")}
say(min(ears.values()) >= 5, f"{len(ears)} servo ear screws hold {min(ears.values()):.2f} mm of thread or more")
beds = [i.name for i in m.printed if not all(np.sort(m.mesh(i).extents)[:2] < 246)]; say(not beds, "every part fits a 256 mm bed " + str(beds))

# the proof must be able to fail
g = Fit(m, inflate={"lower_fl": 0.8}); s = g.static() + g.sweep(3, 20); say(any("lower_fl" in (x["a"], x["b"]) for x in s), "a lower leg 0.8 mm too fat is caught")
g = Fit(m, inflate={"servo_rr_hip": 0.5}); say(any("servo_rr_hip" in (x["a"], x["b"]) for x in g.static()), "a servo 0.5 mm too big is caught")
m2 = load("tuck"); w = next(x for x in m2.wires if "knee" in x.name); w.length = 60; say(bool(Fit(m2).wires()), "a lead that is too short is caught")
print(f"{time.time() - t0:.0f} s"); sys.exit(bool(bad))
