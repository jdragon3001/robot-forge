"""C6: is the supply big enough with every motor stalled, and do the motors stay cool? -> build/power.json

Worst case is all servos stalled at once plus the boards. The supply (converter and battery) must give 1.25 times that,
unless the firmware provably limits it: `supply['stall_limit']` = the most servos the firmware lets push hard together
is reported but never used to pass."""
from __future__ import annotations
import collections, json, sys
from .assembly import load, part, ROOT

MARGIN = 1.25


def power(m):
    s = m.supply; v = s.get("v_bus", 5.0); rows = []; tot = {"idle": 0.0, "run": 0.0, "stall": 0.0}
    n = collections.Counter(i.part for i in m.items if i.part)
    for pid, q, _ in m.extra_parts: n[pid] += q
    src = {s.get("buck"), s.get("battery")}
    for pid, q in n.items():
        e = part(pid).get("electrical") or {}
        if pid in src or not any(e.get(k) for k in ("i_run_a", "i_stall_a", "i_idle_a")): continue
        idle = e.get("i_idle_a") or 0; run = e.get("i_run_a") or idle; st = e.get("i_stall_a") or run
        rows.append(dict(id=pid, qty=q, idle=idle, run=run, stall=st))
        for k, x in (("idle", idle), ("run", run), ("stall", st)): tot[k] += q * x
    eff = s.get("efficiency", 0.88); vb = s.get("v_batt_low", 6.6)
    buck = (part(s["buck"])["electrical"].get("i_max_a") if s.get("buck") else None) or s.get("i_max")
    if s.get("buck_qty"): buck *= s["buck_qty"]
    batt = (part(s["battery"])["electrical"].get("i_max_a") if s.get("battery") else None) or s.get("i_batt_max")
    need = tot["stall"] * MARGIN; need_b = need * v / (vb * eff)
    r = dict(v_bus=v, rows=rows, totals={k: round(x, 2) for k, x in tot.items()}, worst_case_a=round(tot["stall"], 2), needed_a=round(need, 2),
             converter_a=buck, battery_needed_a=round(need_b, 2), battery_a=batt,
             ok_converter=bool(buck and buck >= need), ok_battery=bool(batt and batt >= need_b))
    wh = s.get("battery_wh")
    if wh: r["runtime_min"] = round(60 * wh * eff * .8 / (v * tot["run"]))
    w = ROOT / "machines" / m.name / "build/walk.json"
    if w.exists():
        d = json.loads(w.read_text()); f = d.get("torque_frac") or d.get("mean_torque_fraction")
        r["mean_load"] = f; r["ok_load"] = bool(f is not None and f < .6)
    r["ok"] = r["ok_converter"] and r["ok_battery"] and r.get("ok_load", False)
    return r


def write(m):
    r = power(m); (ROOT / "machines" / m.name / "build/power.json").write_text(json.dumps(r, indent=1)); return r


if __name__ == "__main__":
    r = write(load(sys.argv[1])); print(json.dumps(r, indent=1)); sys.exit(not r["ok"])
