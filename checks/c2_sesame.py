"""C2, second half: the fit proof on a robot people have really built. Passes when every finding is one that
machines/sesame/findings.json explains, up to the size written there (see FINDINGS.md); the firmware's own moves are replayed too.
`uv run python checks/c2_sesame.py [--full]`   --full: the finer sweep that forge.fit runs by default"""
import fnmatch, itertools, json, re, sys, time; sys.path.insert(0, ".")
import numpy as np
from forge import partslib as P
from forge.assembly import Item, load
from forge.fit import EPS_VOL, Fit
T0 = time.time(); M = load("sesame"); F = Fit(M); known = json.load(open("machines/sesame/findings.json")); used = set(); looked = set(); bad = 0


def explain(check, size, *names):
    """The documented reason, or None. Names match in either order; a finding larger than the documented size is a new one."""
    for n, k in enumerate(known):
        if k["check"] == check and size <= k["max"] and any(all(fnmatch.fnmatch(x, p) for x, p in zip(o, k["items"])) for o in (names, names[::-1])): used.add(n); return k
    return None


def report(check, rows):
    global bad
    groups = {}
    for names, text, *size in rows:
        k = explain(check, size[0] if size else 1e9, *names); groups.setdefault(k["id"] if k else None, []).append(f"{' x '.join(names)} {text}")
    new = groups.pop(None, []); bad += len(new)
    print(f"{'FAIL' if new else 'ok  '} {check}: {sum(map(len, groups.values())) + len(new)} found, {len(new)} unexplained" + "".join(f"\n       {i}: {len(g)}, e.g. {g[0]}" for i, g in groups.items()) + "".join(f"\n       NEW {x}" for x in new[:12]))


def commanded_poses():
    """Every pose the firmware's named moves command, read from its source, with four points between neighbours."""
    src = open("vendor/sesame-robot/firmware/movement-sequences.h").read(); out = {}
    for name, body in re.findall(r"inline void run(\w+?)(?:Pose)?\([^)]*\) *\{(.*?)\n\}", src, re.S):
        d = dict(M.gait["stand_deg"]); seq = [dict(d)]
        for n, a in re.findall(r"setServoAngle\((\w\d), *(\d+)\)", body): d[n] = int(a); seq.append(dict(d))
        if "setServoAngle(i, 90)" in body: seq.append({n: 90 for n in d})
        out[name] = [{j.name: np.radians(a[j.name] + (b[j.name] - a[j.name]) * f - j.centre_deg) for j in M.joints} for a, b in zip(seq, seq[1:]) for f in (.25, .5, .75, 1)]
    return out


def hits(poses):
    """Worst overlap of every pair on different links over a list of poses."""
    worst = {}; by = {l: [i for i in M.items if i.link == l and not i.flex] for l in M.links}
    for q in poses:
        T = M.fk(q)
        for la, lb in itertools.combinations(M.links, 2):
            rel = np.linalg.inv(T[la]) @ T[lb]; key = (la, lb, *np.round(rel[:3], 4).ravel())      # two links that lie the same way to each other as before need no second look
            if key in looked: continue
            looked.add(key)
            for a, b in itertools.product(by[la], by[lb]):
                v = F.overlap(a.name, b.name, None, rel)
                if v > max(EPS_VOL, M.allowed(a, b), worst.get((a.name, b.name), 0)): worst[a.name, b.name] = v
    return worst


r = F.all(quick="--full" not in sys.argv); json.dump(r, open("machines/sesame/build/fit.json", "w"), indent=1, default=float)      # the app shows it
print(f"{r['items']} items, {r['screws']} screws, {r['poses_tested']} poses swept")
report("static", [((x["a"], x["b"]), f"{x['mm3']} mm3", x["mm3"]) for x in r["static"]])
report("sweep", [((x["a"], x["b"]), f"{x['mm3']} mm3 at {({k: round(float(np.degrees(v))) for k, v in x['q'].items()})}", x["mm3"]) for x in r["sweep"]])
report("grip", [((x["screw"], x["part"]), f"holds {x['holds_mm']} of {x['needs_mm']} mm", x["needs_mm"] - x["holds_mm"]) for x in r["grip"]])
report("order", [((x["item"],), str(x["hits"])) for x in r["order"]])
report("screw_access", [((x["screw"],), str(x["blocked_by"])) for x in r["screw_access"]])
for k in ("removable", "wires", "not_held"): report(k, [((str(x if isinstance(x, str) else x.get("item") or x.get("wire")),), str(x)) for x in r[k]])
moves = commanded_poses(); seen = {}; rows = []
for name, poses in moves.items():
    uniq = list({tuple(round(v, 3) for v in p.values()): p for p in poses if tuple(round(v, 3) for v in p.values()) not in seen}.values())
    seen.update({tuple(round(v, 3) for v in p.values()): 1 for p in uniq}); rows += [(k, f"{v:.1f} mm3 in {name}", v) for k, v in hits(uniq).items()]
print(f"     {len(moves)} firmware moves, {len(seen)} different poses"); report("moves", rows)
# ---- the STEP was drawn with SG90 bodies, the bill of materials says MG90S
sw = []
for n, (o, z, x) in M.meta["servo_frames"].items():
    real = Item("real_" + n, "bought", M.by_name[n].link, P.place(P.servo(), o, z=z, x=x)); s = F.solid[n]
    from forge.assembly import to_manifold
    g = to_manifold(M.mesh(real)); me = M.by_name[n]
    for i in M.items:
        if i.link != me.link or i is me or i.flex or i.name.startswith("scr_"): continue
        v = (g ^ F.solid[i.name]).volume()
        if v > EPS_VOL: sw.append(((n, i.name), f"{v:.0f} mm3 with the real MG90S size", v))
report("mg90s", sw)
print("     documented but not seen in this run: " + (", ".join(k["id"] for n, k in enumerate(known) if n not in used) or "none"))
print(f"{'PASS: only documented findings remain' if not bad else f'FAILED: {bad} unexplained findings'}  ({time.time() - T0:.0f} s)"); sys.exit(bool(bad))
