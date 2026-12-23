"""C6: over fresh random walks the motors average under 60% of stall, and the supply covers every motor stalled at once plus 25%.

.venv/bin/python checks/c6_motors.py [machine, default tuck] [--seed N]
Load is judged twice: against the data sheet's stall torque, and against what each random, often weak, motor can really do.
Planted faults (a robot three times as heavy; a converter of half the size) must fail. Sesame's supply is a real, documented
fault of that design (machines/sesame/FINDINGS.md, "The power supply is thin"): shown, and not counted against us."""
import argparse, copy, secrets, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(ROOT), str(ROOT / "checks")]
from c5_walk import controller  # noqa: E402
from forge import power as P, train as T  # noqa: E402
from forge.assembly import load  # noqa: E402

LIMIT = .6; KNOWN = {"sesame": "machines/sesame/FINDINGS.md, 'The power supply is thin'"}


def supply(m):
    p = P.power(m); return p["ok_converter"] and p["ok_battery"], p


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("machine", nargs="?", default="tuck"); a.add_argument("--seed", type=int); o = a.parse_args(); t0 = time.time(); seed = o.seed if o.seed is not None else secrets.randbelow(10**9); bad = 0
    def say(ok, text):
        global bad; bad += not ok; print(f"{'PASS' if ok else 'FAIL'}  {text}", flush=True)
    r = T.evaluate(controller(o.machine), 100, seed=seed); load_ = max(r["torque_frac"], r["own_frac"])
    say(load_ < LIMIT, f"{o.machine} motors average {r['torque_frac']:.0%} of data-sheet stall and {r['own_frac']:.0%} of their own stall over {round(r['success'] * 100)} walks (limit 60%), seed {seed}")
    print(f"      hardest-working joint {r['joint_frac']:.0%}; worst robot {r['own_frac_worst']:.0%}, its worst joint {r['own_joint_worst']:.0%} of its own stall; winding settles at {r['steady_C']:.0f} C, worst {r['steady_C_worst']:.0f} C")
    f = T.evaluate(controller(o.machine), 25, seed=seed + 1, dr=dict(mass=(3., 3.)), time_limit=12.); g = T.evaluate(controller(o.machine), 25, seed=seed + 1, dr=dict(mass=(3., 3.)), time_limit=12., raw=True); worst = max(f["torque_frac"], float(g["own"].mean()))
    say(worst >= LIMIT, f"planted fault, three times the weight: {worst:.0%} of stall, the check {'refuses it' if worst >= LIMIT else 'did not notice'}")
    m = load(o.machine); ok, p = supply(m); text = f"supply: {p['worst_case_a']} A with every motor stalled, {p['needed_a']} A with 25% margin; converters give {p['converter_a']} A, battery {p['battery_a']} A of {p['battery_needed_a']} A needed"
    if o.machine in KNOWN and not ok: print(f"KNOWN {text}. A documented fault of the original design: {KNOWN[o.machine]}")
    else:
        say(ok, text)
        weak = copy.deepcopy(m.supply); m.supply = {k: v for k, v in weak.items() if k not in ("rails", "buck", "buck_qty")} | dict(i_max=p["needed_a"] / 2); caught = not supply(m)[0]
        say(caught, f"planted fault, a converter of half the needed size: the check {'refuses it' if caught else 'did not notice'}")
    print(f"C6 {'ok' if not bad else 'FAILED'}: {load_:.0%} of stall, {time.time() - t0:.0f} s"); sys.exit(bool(bad))
