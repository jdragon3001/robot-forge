"""C2 for the turntable family: any RigSpec inside its declared ranges goes together, and repair() mends one that does not.
`uv run python checks/c2_rig_family.py [how many] [seed]`   the corners of the ranges first, then random ones; about 40 s each on one core."""
import dataclasses, json, random, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from forge.families import turntable as tt
from forge.fit import Fit
from forge.printcheck import sound_solid, fits_bed
from forge.make import clean_spec

F = {f.name: f.metadata for f in dataclasses.fields(tt.RigSpec) if "lo" in f.metadata}; n = int(sys.argv[1]) if len(sys.argv) > 1 else 4; rnd = random.Random(int(sys.argv[2]) if len(sys.argv) > 2 else 5); bad = 0
def report(s):
    m = tt.build(s); f = Fit(m); r = dict(static=f.static(), sweep=f.sweep(5, 60), order=f.order(), held=f.held(), wires=f.wires()); r["print"] = [i.name for i in m.printed if not (sound_solid(m.mesh(i))["ok"] and fits_bed(m.mesh(i), up=i.print_up or (0, 0, 1))["ok"])]; return r
def pick(k):
    if k < 2: return {a: b["hi" if k else "lo"] for a, b in F.items()}                                  # all small, all large
    if k == 2: return {a: b["hi" if a in ("lens_r", "high", "cove_h") else "lo"] for a, b in F.items()}
    if k == 3: return {a: b["lo" if a in ("lens_r", "high", "cove_h") else "hi"] for a, b in F.items()}
    return {a: rnd.randint(b["lo"], b["hi"]) if isinstance(getattr(tt.RigSpec(), a), int) else round(rnd.uniform(b["lo"], b["hi"]), 1) for a, b in F.items()}
def lines(r): return [str({k: v for k, v in x.items() if k != "q"} if isinstance(x, dict) else x) for v in r.values() for x in v]
for k in range(n):
    t = time.time(); s, notes = clean_spec(tt.RigSpec, pick(k)); r = report(s); w = lines(r); bad += bool(w); print("FAIL" if w else "ok  ", json.dumps({a: getattr(s, a) for a in F}), *w[:8], f"{time.time() - t:.0f} s", flush=True)
# repair: a spec outside the ranges that hits itself must come back whole, by repair() alone
s = dataclasses.replace(tt.RigSpec(), high=84.0, cove_h=150.0); was = lines(r := report(s)); steps = 0
while lines(r) and steps < 6 and (q := tt.repair(s, dict(fit=r))) and q != s: s, steps = q, steps + 1; r = report(s)
ok = bool(was) and not lines(r); bad += not ok; print("ok  " if ok else "FAIL", f"a spec outside the ranges has {len(was)} findings; after {steps} repairs {len(lines(r))}", *(lines(r) or was)[:4]); sys.exit(bool(bad))
