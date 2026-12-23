"""How wrong may the model be before the walk stops working?  .venv/bin/python -m forge.margin <machine> [--slice MIN] [-n 100]

The controller stays as shipped; one thing about the world is made worse, step by step, and every step is judged on n fresh random
robots (all the usual randomness stays on top). The margin is the last step before success first drops under 90%, refined
once by halving. Writes machines/<m>/build/margin.json after every step, so it can be stopped and run again (exit 75 = more to do),
and margin.png at the end."""
from __future__ import annotations
import argparse, hashlib, json, sys, time
from pathlib import Path
import numpy as np
from . import train as T

NEED = .9; DR = T.DR
FACTORS = {     # name: (unit, what it means, levels from as-modelled to worse, level -> (extra meta, dr))
    "mass": ("x", "true weight / modelled weight, everywhere", (1, 1.25, 1.5, 1.75, 2, 2.5, 3), lambda v: ({}, dict(mass=(DR["mass"][0] * v, DR["mass"][1] * v)))),
    "strength": ("x", "true motor strength / data sheet, before the usual spread of 40-102%", (1, .85, .7, .6, .5, .4, .3, .2), lambda v: (dict(strength=v), {})),
    "slippery": ("friction", "floor friction, the same for every run", (.75, .5, .4, .3, .2, .15, .1, .05), lambda v: ({}, dict(friction=(v, v)))),
    "grippy": ("friction", "floor friction, the same for every run", (.75, 1.1, 1.5, 2, 3), lambda v: ({}, dict(friction=(v, v)))),
    "slope": ("deg", "floor tilt, in a random direction", (0, 4, 6, 8, 10, 12, 15, 20), lambda v: ({}, dict(tilt_deg=(v, v)))),
    "step": ("mm", "a board across the way: one step up, one step down", (0, 1, 2, 3, 4, 6, 8, 10), lambda v: (dict(step=v / 1000) if v else {}, {})),
    "delay": ("ms", "extra delay between command and motor", (0, 20, 30, 40, 50, 60), lambda v: ({}, dict(delay=(v / 1000, v / 1000)))),
    "all": ("%", "weight up, strength and friction down by this much, together", (0, 10, 20, 30, 40, 50), lambda v: (dict(strength=1 - v / 100), dict(mass=tuple(x * (1 + v / 100) for x in DR["mass"]), friction=tuple(x * (1 - v / 100) for x in DR["friction"])))),
}


def study(machine, n=100, slice_min=None, seed=60_000):
    end = time.time() + slice_min * 60 if slice_min else None; b = T.ROOT / "machines" / machine / "build"; meta = T.machine_meta(b)
    key = hashlib.sha256((b / "robot.xml").read_bytes() + (b / "policy.json").read_bytes() + repr(n).encode()).hexdigest()[:16]; out = b / "margin.json"
    R = json.loads(out.read_text()) if out.exists() else {}
    if R.get("key") != key: R = dict(key=key, machine=machine, runs_per_point=n, need=NEED, test="walk 1 m without falling; one thing worse at a time, the usual randomness on top", factors={})
    for name, (unit, what, levels, make) in FACTORS.items():
        F = R["factors"].setdefault(name, dict(unit=unit, what=what, points=[])); done = {p["level"]: p for p in F["points"]}
        def at(v):
            if v in done: return done[v]
            if end and time.time() > end: raise TimeoutError
            extra, dr = make(v); c = T.Controller.load(b / "policy.json", b / "robot.xml", {**meta, **extra}); t = time.time(); r = T.evaluate(c, n, seed=seed, dr=dr, time_limit=max(15., 2.5 / c.v_ref))
            done[v] = p = dict(level=v, rate=r["success"], ci95=r["wilson95"], fell=r["fell"], too_slow=r["too_slow"], speed_m_s=r["speed_mps"], seconds=round(time.time() - t, 1))
            F["points"] = sorted(done.values(), key=lambda p: p["level"]); out.write_text(json.dumps(R, indent=1)); print(f"{name:9} {v:6g} {unit:9} {p['rate']:4.0%} [{p['ci95'][0]:.2f}, {p['ci95'][1]:.2f}]  fell {p['fell']} slow {p['too_slow']}  {p['seconds']} s", flush=True); return p
        good = bad = None
        for v in levels:
            if at(v)["rate"] >= NEED: good = v
            else: bad = v; break
        if good is not None and bad is not None:
            mid = round((good + bad) / 2, 3); good, bad = (mid, bad) if at(mid)["rate"] >= NEED else (good, mid)
        F.update(holds_to=good, fails_at=bad)      # fails_at None: held at every level tried
        sure = [v for v in done if done[v]["ci95"][0] >= NEED and (good is not None and min(levels[0], good) <= v <= max(levels[0], good))]; F["sure_to"] = max(sure, key=lambda v: abs(v - levels[0])) if sure else None      # the whole 95% range is above 90%
        out.write_text(json.dumps(R, indent=1)); print(f"{name}: holds to {good} {unit}, fails at {bad}", flush=True)
    picture(R, b / "margin.png"); return R


TITLES = dict(mass="Heavier than the model", strength="Weaker motors", slippery="Slippery floor", grippy="Grippy floor", slope="Slope", step="Step up and down", delay="Slower to react", all="All three at once")
AXIS = dict(mass="times the modelled weight", strength="share of data-sheet strength", slippery="floor friction", grippy="floor friction", slope="degrees", step="mm", delay="ms", all="% worse: weight, strength, friction")


def picture(R, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    ink, soft, line, blue, paper = "#1f1f1e", "#6b6a66", "#dddcd6", "#2a78d6", "#fcfcfb"; plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10})
    F = R["factors"]; fig, ax = plt.subplots(2, 4, figsize=(15, 7.2), facecolor=paper, sharey=True); fig.subplots_adjust(left=.05, right=.985, top=.8, bottom=.09, hspace=.62, wspace=.12)
    for a, (k, f) in zip(ax.flat, F.items()):
        P = f["points"]; x = [p["level"] for p in P]; y = [p["rate"] * 100 for p in P]; lo, hi = ([p["ci95"][i] * 100 for p in P] for i in (0, 1)); a.set_facecolor(paper)
        a.axhline(R["need"] * 100, color=soft, lw=1, ls=(0, (4, 3))); a.fill_between(x, lo, hi, color=blue, alpha=.15, lw=0); a.plot(x, y, color=blue, lw=2, marker="o", ms=6, mec=paper, mew=1.2, clip_on=False)
        if k in ("strength", "slippery"): a.invert_xaxis()
        g, b, u = f["holds_to"], f["fails_at"], {"x": "x", "friction": "", "deg": " deg", "mm": " mm", "ms": " ms", "%": "%"}[f["unit"]]
        say = "already under 90% as modelled" if g is None else f"holds to {g:g}{u}" + (f", not at {b:g}{u}" if b is not None else ", the most we tried")
        a.set_title(TITLES[k], loc="left", color=ink, fontsize=12, fontweight="bold", pad=22); a.text(0, 1.04, say, transform=a.transAxes, color=soft, fontsize=10); a.set_xlabel(AXIS[k], color=soft, fontsize=9)
        a.set_ylim(0, 103); a.set_yticks([0, 50, 90, 100]); a.set_yticklabels(["0", "50", "90%", "100"]); a.grid(axis="y", color=line, lw=.7); a.set_axisbelow(True); a.tick_params(colors=soft, length=0, labelsize=9)
        for s in a.spines.values(): s.set_visible(False)
    for a in ax.flat[len(F):]: a.axis("off")
    fig.text(.05, .95, f"How wrong can the model of {R['machine'].capitalize()} be before it stops walking?", color=ink, fontsize=17, fontweight="bold", va="center")
    fig.text(.05, .905, f"Runs in simulation that reach 1 m without falling, {R['runs_per_point']} random robots a point. Band: 95% range. Dashed: the 90% we ask for.", color=soft, fontsize=11, va="center")
    fig.savefig(path, dpi=130, facecolor=paper); plt.close(fig)


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--slice", type=float); a.add_argument("-n", type=int, default=100); o = a.parse_args()
    try: study(o.machine, o.n, o.slice)
    except TimeoutError: print("paused; run again to carry on"); sys.exit(75)
