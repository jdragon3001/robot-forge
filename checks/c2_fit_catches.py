"""C2, first half: the fit proof must pass a good assembly and catch every planted fault."""
import sys; sys.path.insert(0, ".")
from forge.fit import Fit
from machines.toy.design import build
want = {None: None, "no_pilot": "static", "open_pilot": "grip", "tight_pocket": "static", "arm_hits": "sweep", "servo_first": None, "lid_over_screw": "screw_access", "short_wire": "wires"}
bad = 0
for f, key in want.items():
    r = Fit(build(f)).all(quick=True); hit = [k for k, v in r.items() if isinstance(v, list) and v]
    ok = (not hit) if key is None else key in hit
    bad += not ok; print("ok  " if ok else "FAIL", f or "good assembly", "->", {k: r[k] for k in hit} if hit else "clean")
r = Fit(build(), {"arm": 1.5}).all(quick=True); ok = not r["ok"]; bad += not ok
print("ok  " if ok else "FAIL", "arm enlarged by 1.5 mm ->", r["static"][:2], r["sweep"][:2])
sys.exit(bool(bad))
