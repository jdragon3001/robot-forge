"""C5: the machine walks 1 m without falling in at least 90 of 100 runs, every run a new robot (friction, mass, motor strength,
delay, floor tilt, pushes all random). Nothing is read from an earlier run: the robot is build/robot.xml as it is now, the
controller build/policy.json. The robot stands on its feet as built (forge/feet.py): the printed foot end, hard plastic, plus the small
flat rubber pad, not robot.xml's easy rubber ball (--foot ball shows that one, never as the result). The random seed is new each time (printed, --seed repeats it).

.venv/bin/python checks/c5_walk.py [machine, default tuck] [--seed N]
Then two planted faults, motors at 25% strength and a floor with friction 0.1, must each fail, or the test proves nothing."""
import argparse, json, secrets, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from forge import feet, train as T  # noqa: E402
from forge.assembly import load  # noqa: E402

NEED = .9


_FEET = {}


def controller(machine, foot="real", policy=None, **extra):
    """The shipped controller on the robot as it is on disk now, not on the copy inside policy.json. foot: real | strip (rubber round the edge) | ball."""
    if foot != "ball":
        if (machine, foot) not in _FEET: _FEET[machine, foot] = feet.real(load(machine), foot == "strip")
        extra = {"contacts": _FEET[machine, foot], **extra}
    b = ROOT / "machines" / machine / "build"; meta = T.machine_meta(b); c = T.Controller.load(policy or b / "policy.json", b / "robot.xml", {**meta, **extra}); old = json.loads(Path(policy or b / "policy.json").read_text())
    if old["joints"] != meta["joints"] or old["neutral"] != meta["neutral"] or old["limits"] != meta["limits"]: sys.exit("FAIL the controller was made for other joints; run forge.train again")
    return c


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("machine", nargs="?", default="tuck"); a.add_argument("--seed", type=int); a.add_argument("--foot", default="real", choices=["real", "strip", "ball"]); o = a.parse_args(); t0 = time.time(); seed = o.seed if o.seed is not None else secrets.randbelow(10**9); bad = 0
    r = T.evaluate(controller(o.machine, o.foot), 100, seed=seed); k = round(r["success"] * 100); ok = r["success"] >= NEED; bad += not ok
    print(f"{'PASS' if ok else 'FAIL'}  {o.machine} on its {o.foot} foot walked 1 m in {k} of 100 runs (95% range {r['wilson95'][0]:.1%} to {r['wilson95'][1]:.1%}), {r['fell']} fell, {r['too_slow']} too slow, seed {seed}")
    print(f"      {r['speed_mps'] * 1000:.0f} mm/s, sideways drift {r['drift_m'] * 1000:.0f} mm mean, {r['drift_p95_m'] * 1000:.0f} mm at 95%, body rocks {r['rock_deg']} deg, bobs {r['bob_mm']} mm", flush=True)
    for name, extra, dr in (("motors at 25% strength", dict(strength=.25), None), ("floor friction 0.1", {}, dict(friction=(.1, .1)))):
        f = T.evaluate(controller(o.machine, o.foot, **extra), 32, seed=seed + 1, dr=dr, time_limit=16.); caught = f["success"] < NEED; bad += not caught
        print(f"{'PASS' if caught else 'FAIL'}  planted fault, {name}: {f['success']:.0%} arrive, the check {'refuses it' if caught else 'did not notice'}", flush=True)
    print(f"C5 {'ok' if not bad else 'FAILED'}{'' if o.foot == 'real' else ', NOT the official foot'}: {k}/100, 95% range {r['wilson95'][0]:.1%}-{r['wilson95'][1]:.1%}, {time.time() - t0:.0f} s"); sys.exit(bool(bad))
