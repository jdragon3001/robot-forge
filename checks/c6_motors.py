"""C6: over fresh random walks no motor averages more than 60% of what it can do, and the supply covers every motor stalled at once plus 25%.

.venv/bin/python checks/c6_motors.py [machine, default tuck] [--seed N]
Judged on the HARDEST-WORKING motor of each robot, against that motor's own stall (weak copies included), averaged over 100 robots.
An average over all motors would hide a hot knee behind a resting neck and hips; it is printed too.

Is the number true? `hand()` works out the front knee's load without the simulator:
  foot down: weight shared by the two feet on the floor x sideways distance from foot to knee axis = joint torque T. The gears rub, so the motor gives
             (T+f)/(1-l) to raise and (T-f)/(1+l) to hold; in between on average. Never more than 100%.
  foot up:   turning the rotor and shin through the lift (half a sine, 2/pi of its peak acceleration) plus gear friction.
On Tuck it gives 20% where the simulator says 22% for data-sheet servos. Loads at 1-4x weight stand on ice inside the hand-worked band
(8, 16, 24, 32%); on a floor with grip the feet push outward and the floor carries most of a standing knee's load. research/walking.md has the table.
So three times the weight is NOT an overload for Tuck: its feet are only 1.7 cm out from the knee axis, and each knee rests half the time.
Planted faults: twice the weight on motors of a quarter strength (75% by hand on the first gait, 62% on the one with straighter knees), and where that is
less than 70% by hand, also the weight that brings it over 70%. Every one must be refused. And a converter of half the size.
Sesame's supply is a real, documented fault of that design (machines/sesame/FINDINGS.md, "The power supply is thin"): shown, not counted against us."""
import argparse, copy, math, secrets, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(ROOT), str(ROOT / "checks")]
import mujoco, numpy as np  # noqa: E402
from c5_walk import controller  # noqa: E402
from forge import power as P, servo as S, train as T  # noqa: E402
from forge.assembly import load  # noqa: E402

LIMIT = .6; KNOWN = {"sesame": "machines/sesame/FINDINGS.md, 'The power supply is thin'"}; FAULT = dict(weight=2., strength=.25)


def supply(m):
    p = P.power(m); return p["ok_converter"] and p["ok_battery"], p


def hand(c, weight=1., strength=1.):
    """Average load of the hardest-working knee over a stride, as a share of stall, for data-sheet servos. Statics and one inertia; no simulation."""
    m, base = T._walk_model(c.xml, c.meta); L = T._find_legs(m, c.meta, base); d = mujoco.MjData(m); g = dict(zip(T.GP, c.gait)); q0 = np.array(c.meta["neutral"], float); off = np.array(T.PHASES[c.gait_type], float)
    qa, va = ([getattr(m.joint(j), k)[0] for j in c.meta["joints"]] for k in ("qposadr", "dofadr")); s = S.MG90S; f, l = s.friction, s.load_friction; stall = (s.stall_torque * strength + f) / (1 - l)
    foot = {}                                                                  # leg -> its foot, by corner
    down = [[] for _ in range(4)]
    for ph in np.linspace(0, 1, 40, endpoint=False):
        d.qpos[qa] = T.gait_targets(c.gait[None], off[None], np.array([ph]), np.ones((1, 4)), L, q0)[0]; mujoco.mj_forward(m, d); P_ = {x: d.geom(x).xpos.copy() for x in c.meta["feet"]}
        foot = foot or {("F" if p[0] > 0 else "R") + ("L" if p[1] > 0 else "R"): x for x, p in P_.items()}; st = [i for i in range(4) if (ph + off[i]) % 1 < g["duty"]]
        A = np.vstack([np.array([P_[foot[T.LEGS[i]]][:2] for i in st]).T, np.ones(len(st))]); share = np.linalg.lstsq(A, np.r_[d.subtree_com[0][:2], 1], rcond=None)[0] * m.body_mass.sum() * 9.81 * weight
        for i, N in zip(st, share):
            x = foot[T.LEGS[i]]; jac = np.zeros((3, m.nv)); mujoco.mj_jac(m, d, jac, None, P_[x], m.geom(x).bodyid[0]); down[i].append(abs(jac[2, va[L["lift"][i]]] * N))
    out = []
    for i in range(4):
        t = np.array(down[i]); stance = np.mean((np.minimum((t + f) / (1 - l) / stall, 1) + np.minimum(np.maximum(t - f, 0) / (1 + l) / stall, 1)) / 2)
        b = m.geom(foot[T.LEGS[i]]).bodyid[0]; r = np.linalg.norm(m.body_ipos[b]); J = s.armature + weight * m.body_mass[b] * r * r; w = math.pi * g["freq"] / (1 - g["duty"])
        swing = min((2 / math.pi * J * g["lift_f" if i < 2 else "lift_r"] * w * w + f) / (1 - l) / stall, 1); out.append(g["duty"] * stance + (1 - g["duty"]) * swing)
    return max(out)


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("machine", nargs="?", default="tuck"); a.add_argument("--seed", type=int); a.add_argument("--hand", action="store_true", help="only the hand calculation"); o = a.parse_args(); t0 = time.time(); seed = o.seed if o.seed is not None else secrets.randbelow(10**9); bad = 0
    def say(ok, text):
        global bad; bad += not ok; print(f"{'PASS' if ok else 'FAIL'}  {text}", flush=True)
    c = controller(o.machine); by_hand, fault = hand(c), hand(c, **FAULT); name = f"{FAULT['weight']:g}x the weight on motors of {FAULT['strength']:.0%} strength"
    print(f"      by hand, data-sheet servos: hardest knee {by_hand:.0%} of stall; planted fault, {name}: {fault:.0%}", flush=True)
    if o.hand: sys.exit()
    r = T.evaluate(c, 100, seed=seed)
    say(r["own_hardest"] < LIMIT, f"{o.machine}: the hardest-working motor averages {r['own_hardest']:.0%} of its own stall over {round(r['success'] * 100)} walks (limit 60%); all leg motors {r['own_frac']:.0%}, or {r['torque_frac']:.0%} of the data sheet with every motor counted; seed {seed}")
    print(f"      the single worst motor of all runs: {r['own_joint_worst']:.0%}. Body on the floor {r['belly_share']:.0%} of the time, {r['fell']} fell")
    print(f"      walking on without a rest, hottest winding settles at {r['steady_C']:.0f} C on a typical robot and {r['steady_C_worst']:.0f} C on the worst; 70 C is passed after {str(r['min_to_70C']) + ' min' if r['min_to_70C'] < 60 else 'more than 60 min, if ever'} (typical servo), {r['min_to_70C_hottest']} min (typical robot, hottest servo) and {r['min_to_70C_worst']} min (worst servo of all)")
    heavy = next(w for w in np.arange(2., 5.01, .25) if hand(c, weight=w, strength=FAULT["strength"]) > LIMIT + .1)      # a gait with straighter knees needs more weight to be clearly overloaded
    for w in dict.fromkeys((FAULT["weight"], float(heavy))):                      # the light fault every gait must be refused with, and one that is a clear overload by hand
        h = hand(c, weight=w, strength=FAULT["strength"]); f = T.evaluate(controller(o.machine, strength=FAULT["strength"]), 25, seed=seed + 1, dr=dict(mass=(.85 * w, 1.15 * w)), time_limit=10., raw=True); got = float(f["own_j"].mean())
        say(h > LIMIT and got >= LIMIT, f"planted fault, {w:g}x the weight on motors of {FAULT['strength']:.0%} strength: {h:.0%} by hand, {got:.0%} in the simulator, body on the floor {f['belly'].mean():.0%} of the time; the check {'refuses it' if got >= LIMIT else 'did not notice'}")
    m = load(o.machine); ok, p = supply(m); text = f"supply: {p['worst_case_a']} A with every motor stalled, {p['needed_a']} A with 25% margin; converters give {p['converter_a']} A, battery {p['battery_a']} A of {p['battery_needed_a']} A needed"
    if o.machine in KNOWN and not ok: print(f"KNOWN {text}. A documented fault of the original design: {KNOWN[o.machine]}")
    else:
        say(ok, text)
        weak = copy.deepcopy(m.supply); m.supply = {k: v for k, v in weak.items() if k not in ("rails", "buck", "buck_qty")} | dict(i_max=p["needed_a"] / 2); caught = not supply(m)[0]
        say(caught, f"planted fault, a converter of half the needed size: the check {'refuses it' if caught else 'did not notice'}")
    print(f"C6 {'ok' if not bad else 'FAILED'}: hardest motor {r['own_hardest']:.0%} of stall, {time.time() - t0:.0f} s"); sys.exit(bool(bad))
