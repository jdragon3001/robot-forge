"""C10: a new two-sentence idea runs through the whole pipeline to a first design with no hand editing.
  .venv/bin/python checks/c10_idea.py ["your idea"] [--keep]     without --keep the made machine is deleted at the end"""
import json, random, re, shutil, subprocess, sys, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
WHAT = [("a round little {c} bear that walks across my desk", "walker"), ("a {c} cat robot with pointy ears that walks", "walker"), ("a {c} desk lamp that turns to look at me", "lamp"), ("a shy {c} creature that stays on the shelf and looks around with sleepy eyes", "lamp")]
MORE = ["Keep it simple enough for my first robot.", "It should look friendly from across the room.", "I have a small printer and a free weekend."]
NEED = ["spec.json", "brief.json", "design.py", "build/machine.json", "build/machine.glb", "build/robot.xml", "build/bom.json", "build/power.json", "build/fit.json", "build/report.json", "build/guide/index.html"]


def run(idea, want=None, keep=False, extra=()):
    before = {p.name for p in (ROOT / "machines").iterdir()}; t = time.time(); print("idea:", idea, flush=True)
    r = subprocess.run([sys.executable, "-m", "forge.make", *extra, idea], cwd=ROOT, capture_output=True, text=True); rows = [json.loads(x) for x in r.stdout.splitlines() if x.startswith("{")]
    for x in rows: print(f"  {x['stage']:7} {x['state']:6} {x['text'][:200]}")
    end = rows[-1] if rows else {}; n = end.get("machine"); bad = 0; ok = lambda c, s: print(("ok   " if c else "FAIL ") + s, flush=True) or (not c)
    if not n: print("FAIL no machine came out", r.stderr[-1500:]); return 1
    d = ROOT / "machines" / n; brief = json.loads((d / "brief.json").read_text())
    try:
        bad += ok(n not in before, f"a new machine '{n}' in {time.time() - t:.0f} s")
        if want: bad += ok(brief["family"] == want, f"the right kind of machine: {brief['family']}")
        miss = [f for f in NEED if not (d / f).exists()]; bad += ok(not miss, f"all {len(NEED)} files are there {miss or ''}")
        rep = json.loads((d / "build/report.json").read_text()) if not miss else {}
        bad += ok(bool(rep.get("ok")), "all its own checks pass" + ("" if rep.get("ok") else f": {({k: v for k, v in rep.get('fit', {}).items() if v} , rep.get('print'), rep.get('budget'))}"[:1500]))
        from forge.assembly import load
        m = load(n); bad += ok(len(m.items) > 20 and m.total_mass() > 50, f"its design opens again: {len(m.items)} pieces, {m.total_mass():.0f} g")
    finally:
        if not keep and n not in before and re.fullmatch(r"[a-z][a-z0-9_]*", n): shutil.rmtree(d)
    return bad


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; w = None
    if a: idea = a[0]
    else: s, w = random.choice(WHAT); idea = f"I want {s.format(c=random.choice(['mint', 'red', 'cream', 'grey', 'blue']))}. {random.choice(MORE)}"
    b = run(idea, w, "--keep" in sys.argv, [x for x in sys.argv[1:] if x == "--offline"]); print(f"{b} failed" if b else "idea to first design with no hand editing"); sys.exit(bool(b))
