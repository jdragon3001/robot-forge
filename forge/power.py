"""C6: is the supply big enough with every motor stalled, and do the motors stay cool? -> build/power.json

Worst case is all servos stalled at once plus the boards. The supply (converter and battery) must give 1.25 times that,
in every rail and in total. Separate converters: supply['rails'] = [{'name','buck','loads': {part id: qty}}, ...]; every
load must sit on exactly one rail. Without rails, one converter (or `buck_qty` pooled ones) feeds everything."""
from __future__ import annotations
import collections, json, sys
import numpy as np
from .assembly import load, part, ROOT

MARGIN = 1.25


def power(m):
    s = m.supply; v = s.get("v_bus", 5.0); rows = []; tot = {"idle": 0.0, "run": 0.0, "stall": 0.0}
    n = collections.Counter(i.part for i in m.items if i.part)
    for pid, q, _ in m.extra_parts: n[pid] += q
    rails = s.get("rails"); src = {s.get("buck"), s.get("battery")} | {x["buck"] for x in rails or []}
    for pid, q in n.items():
        e = part(pid).get("electrical") or {}
        if pid in src or not any(e.get(k) for k in ("i_run_a", "i_stall_a", "i_idle_a")): continue
        idle = e.get("i_idle_a") or 0; run = e.get("i_run_a") or idle; st = e.get("i_stall_a") or run
        rows.append(dict(id=pid, qty=q, idle=idle, run=run, stall=st))
        for k, x in (("idle", idle), ("run", run), ("stall", st)): tot[k] += q * x
    eff = s.get("efficiency", 0.88); vb = s.get("v_batt_low", 6.6)
    buck = (part(s["buck"])["electrical"].get("i_max_a") if s.get("buck") else None) or s.get("i_max")
    if s.get("buck_qty"): buck *= s["buck_qty"]
    need = tot["stall"] * MARGIN; split = []; ok_c = bool(buck and buck >= need)
    if rails:
        st = {r["id"]: r["stall"] for r in rows}; put = collections.Counter()
        for x in rails:
            put.update(x["loads"]); w = sum(st.get(k, 0) * q for k, q in x["loads"].items()); e = part(x["buck"])["electrical"]; mx = e["i_max_a"]
            split.append(dict(name=x["name"], buck=x["buck"], worst_a=round(w, 2), needed_a=round(w * MARGIN, 2), max_a=mx, ok=mx >= w * MARGIN))
            if m.meta.get("stall_guard_s") and e.get("i_peak_a"): r_ = sum(next((r["run"] for r in rows if r["id"] == k), 0) * q for k, q in x["loads"].items()); split[-1] |= dict(peak_a=e["i_peak_a"], run_a=round(r_, 2), ok=e["i_peak_a"] >= w * MARGIN and mx >= r_ * MARGIN)      # all motors blocked lasts no longer than the program allows
        wrong = {k: (put[k], n[k]) for k in set(st) | set(put) if put[k] != n[k]}     # forgotten or invented loads fail
        ok_c = not wrong and all(x["ok"] for x in split); buck = sum(x["max_a"] for x in split)
        if wrong: split.append(dict(name="loads not matching the parts list (on rails, in machine)", wrong=wrong, ok=False))
    batt = (part(s["battery"])["electrical"].get("i_max_a") if s.get("battery") else None) or s.get("i_batt_max")
    need_b = need * v / (vb * eff)
    r = dict(v_bus=v, rows=rows, totals={k: round(x, 2) for k, x in tot.items()}, worst_case_a=round(tot["stall"], 2), needed_a=round(need, 2),
             converter_a=buck, battery_needed_a=round(need_b, 2), battery_a=batt,
             rails=split, ok_converter=ok_c, ok_battery=bool(batt and batt >= need_b))
    wh = s.get("battery_wh")
    if wh: r["runtime_min"] = round(60 * wh * eff * .8 / (v * tot["run"]))
    w = ROOT / "machines" / m.name / "build/walk.json"
    if w.exists():
        d = json.loads(w.read_text()); f = d.get("torque_frac") or d.get("mean_torque_fraction")
        r["mean_load"] = f; r["ok_load"] = bool(f is not None and f < .6)
    elif not m.meta.get("walks", True): r["mean_load"] = holding(m); r["ok_load"] = r["mean_load"] < .6
    r["ok"] = r["ok_converter"] and r["ok_battery"] and r.get("ok_load", False)
    return r


def holding(m):
    """For a machine that stays where it is: the largest share of a servo's strength that merely holding its load takes,
    over all named poses and both ends of every joint."""
    J = [(j, min((part(j.part).get("servo") or {}).get("stall_nm", {}).values(), default=None)) for j in m.joints if j.servo]; J = [(j, s) for j, s in J if s]
    grams = [m.mass(i) for i in m.items]; at = [np.r_[m.mesh(i).center_mass, 1] for i in m.items]; g = m.meta.get("gears") or {}; worst = 0.0
    for q in [m.stand, *m.poses.values(), *({**m.stand, j.name: e} for j, _ in J for e in (j.lo, j.hi))]:
        T = m.fk(q); W = [((T[i.link] @ c)[:3], w, {x.name for x in m.chain(i.link)}) for i, c, w in zip(m.items, at, grams)]
        for j, stall in J:
            o = (T[j.child] @ np.r_[j.origin, 1])[:3]; a = T[j.child][:3, :3] @ np.asarray(j.axis, float); a = a / np.linalg.norm(a)
            t = sum(float(np.cross(p - o, [0, 0, -9.81 * w]) @ a) for p, w, up in W if j.name in up) * 1e-6      # g mm to N m
            worst = max(worst, abs(t) / stall / (g.get("ratio", 1) if g.get("driven") == j.child else 1))
    return round(worst, 3)


def write(m):
    r = power(m); (ROOT / "machines" / m.name / "build/power.json").write_text(json.dumps(r, indent=1)); return r


if __name__ == "__main__":
    r = write(load(sys.argv[1])); print(json.dumps(r, indent=1)); sys.exit(not r["ok"])
