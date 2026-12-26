"""The electrical check: would this wiring, done exactly as drawn, work and be safe? Reads Machine.nets and the part records.

`uv run python -m forge.electric <machine>`

A net is (from, to, "colour gauge"), each end "item.TERMINAL". Two-terminal things that only pass current on (switch, fuse,
lever nut, plug pair) join their terminals. Everything else follows from who feeds which node and what hangs on it."""
from __future__ import annotations
import json, re, sys
from collections import defaultdict
from .assembly import Machine, load, part
from .wiring import AWG

GND = re.compile(r"^(GND.*|G|-|IN-|OUT-|COM|minus)$", re.I)
PLUS = ("VCC", "V+", "5V", "IN+", "VIN", "VDD", "V", "+", "VBUS")
SOURCE = ("psu", "charger")                                  # 5 V from the wall
PASS = {"switch": [("1", "2"), ("IN", "OUT")], "fuse": [("1", "2")], "jack": [], "servo_plugs": []}      # by the start of the item's name; lever nuts and hubs: every terminal of one rail is one node
ADDRESS = {"imu_mpu6050": 0x68, "oled_096_ssd1306": 0x3C, "pca9685": 0x40}
STOP_V, FULL_V = 6.4, 8.4                                    # two-cell LiPo: empty under load, freshly charged
# GPIO3 of the S3 only picks where a debugger is attached, and only after a fuse in the chip was burnt, so it may be used
NEVER = {"esp32s3": {0: "decides how the chip starts", 45: "sets the voltage of the memory", 46: "decides how the chip starts", 19: "is the USB cable", 20: "is the USB cable"},
         "esp32s2": {0: "decides how the chip starts", 45: "sets the voltage of the memory", 46: "is an input only", 19: "is the USB cable", 20: "is the USB cable"}}


def gauge(text):
    x = re.search(r"(\d+)\s*AWG", text); return int(x[1]) if x else None


class Circuit:
    def __init__(c, m: Machine):
        c.m, c.up = m, {}
        for a, b, _ in m.nets: c.join(a, b)
        terms = defaultdict(set)
        for t in list(c.up): i, _, p = t.partition("."); terms[i].add(p)
        for i, ps in terms.items():
            for k, pairs in PASS.items():
                if i.startswith(k):
                    for a, b in pairs: c.join(f"{i}.{a}", f"{i}.{b}")
            if i.startswith(("nut_", "lever_")):
                p0 = next(iter(ps)); [c.join(f"{i}.{p0}", f"{i}.{p}") for p in ps]
            if i == "servo_plugs": v = [p for p in ps if p.startswith("5V")]; [c.join(f"{i}.{v[0]}", f"{i}.{p}") for p in v]
            v = [p for p in ps if p.startswith("V+")]; [c.join(f"{i}.{v[0]}", f"{i}.{p}") for p in v]; v = [p for p in ps if p.startswith("VCC")]; [c.join(f"{i}.{v[0]}", f"{i}.{p}") for p in v if i.startswith("driver")]
            g = [p for p in ps if GND.match(p)]                # inside every board the grounds are one piece of copper
            for p in g: c.join(f"{i}.{g[0]}", f"{i}.{p}")
        c.terms = terms

    def find(c, t):
        c.up.setdefault(t, t)
        while c.up[t] != t: c.up[t] = c.up[c.up[t]]; t = c.up[t]
        return t
    def join(c, a, b): c.up[c.find(a)] = c.find(b)
    def node(c, t): return c.find(t)
    def on(c, t): r = c.find(t); return sorted(x for x in list(c.up) if c.find(x) == r)


def check(m: Machine, power=None):
    """{'ok', 'bad': [...], 'facts': [...]}: bad is what must be fixed, facts is what was proved, both in plain words."""
    bad, facts = [], []; c = Circuit(m); s = m.supply or {}; items = {i.name: i for i in m.items}
    ALIAS = dict(battery=s.get("battery"), psu="psu_5v4a", s2_mini="s2_mini", board="s2_mini", oled="oled_096_ssd1306", imu="imu_mpu6050")
    pid = lambda i: (m.meta.get("wire_parts") or {}).get(i) or (items[i].part if i in items else None) or ALIAS.get(i)
    el = lambda i: (part(pid(i)).get("electrical") or {}) if pid(i) else {}
    if not m.nets: return dict(ok=False, bad=["no wiring is written down"], facts=[])
    # 1. grounds: one node for the whole machine
    g = {c.node(f"{i}.{p}") for i, ps in c.terms.items() for p in ps if GND.match(p)}
    if len(g) > 1: bad.append(f"the grounds are not joined: {len(g)} separate groups, " + " / ".join(", ".join(x for x in c.on(n)[:4]) for n in g))
    else: facts.append("every black wire ends on one common ground")
    # 2. nothing joins plus and minus; every node has one voltage
    volt = defaultdict(dict); batt = [i for i in c.terms if i.startswith("battery")]
    for i in batt: volt[c.node(f"{i}.+")][i] = FULL_V if (el(i).get("v_nom") or 7.4) > 5 else 4.2
    for i, ps in c.terms.items():
        for p in ps:
            if p == "OUT+": volt[c.node(f"{i}.{p}")][i] = float(s.get("v_bus") or 5)
            if p in ("3V3", "3.3V"): volt[c.node(f"{i}.{p}")][i] = 3.3
            if i.startswith(SOURCE) and p in PLUS: volt[c.node(f"{i}.{p}")][i] = 5.0
    drive = m.meta.get("pin_power") or {}                      # small sensors fed straight from a controller pin: {pin: what}
    for pin in drive: volt[c.node(pin)][pin] = 3.1             # 3.3 V less what the pin itself loses at some 20 mA
    for n, src in volt.items():
        if n in g: bad.append("short circuit: " + ", ".join(src) + " feeds straight into ground")
        if len(src) > 1: bad.append("two supplies push into the same wire: " + " and ".join(src))
    facts.append(f"no plus wire meets a minus wire ({len(volt)} supply nodes, {len(m.nets)} wires)")
    # 3. each supplied pin sees a voltage its part allows
    n = 0
    for i, ps in c.terms.items():
        e = el(i)
        for p in ps:
            if p not in PLUS or i.startswith(("battery",) + SOURCE): continue
            v = volt.get(c.node(f"{i}.{p}"))
            if not v: bad.append(f"{i}.{p} gets no power"); continue
            v = max(v.values()); hi = e.get("v_in_max") if p == "IN+" else e.get("v_logic_max") if p == "VCC" and e.get("v_logic_max") else e.get("v_max"); lo = e.get("v_in_min") if p == "IN+" else e.get("v_min"); n += 1
            if hi and v > hi + .05: bad.append(f"{i}.{p} sees {v} V but allows only {hi} V")
            if lo and (STOP_V if v == FULL_V else v) < lo - .05: bad.append(f"{i}.{p} sees {v} V but needs {lo} V")
    facts.append(f"{n} supply pins checked against their part's allowed voltage")
    for pin in drive:
        ma = 1000 * sum(el(i).get("i_run_a") or 0 for i in {x.split(".")[0] for x in c.on(pin)} - {pin.split(".")[0]})
        if ma > 30: bad.append(f"{pin} would have to give {ma:.0f} mA; a pin gives 40 at the very most")
    if drive: facts.append(f"{len(drive)} sensors take their power from a controller pin, at most {ma:.0f} mA each; a pin gives 40")
    # 4. controller pins: each once, none that the chip needs for itself
    used = defaultdict(set)
    for i, ps in c.terms.items():
        chip = next((k for k in NEVER if k in re.sub(r"[_\- ]", "", (pid(i) or "") + ("esp32s3" if "xiao" in (pid(i) or "") else "") + ("esp32s2" if "s2" in (pid(i) or "") else ""))), None)
        for p in ps:
            x = re.match(r"(?:GPIO|GP)(\d+)$", p) or (re.match(r"()(\d+)$", p) if i == "s2_mini" else None)
            if not x: continue
            k = int(x[x.re.groups]); used[i].add(k)
            if chip and k in NEVER[chip]: bad.append(f"{i} pin {k} {NEVER[chip][k]} and must stay free")
    by = defaultdict(list)
    for f, p in m.pins.items(): by[str(p)].append(f)
    for p, f in by.items():
        if len(f) > 1: bad.append(f"pin {p} is used for {' and '.join(f)}")
    nodes = defaultdict(list)
    for i, ks in used.items():
        for k in ks: nodes[next(c.node(f"{i}.{q}") for q in (f"GPIO{k}", f"GP{k}", str(k)) if q in c.terms[i])].append(k)
    bad += [f"pins {k} are joined by a wire" for k in nodes.values() if len(k) > 1]
    if used: facts.append(f"{sum(map(len, used.values()))} controller pins, each used once, none of them needed by the chip to start")
    # 5. addresses on the two-wire bus
    bus = defaultdict(list)
    for i, ps in c.terms.items():
        if "SDA" in ps and pid(i) in ADDRESS: bus[(c.node(f"{i}.SDA"), ADDRESS[pid(i)])].append(i)
        if {"SDA", "SCL"} & ps and not {"SDA", "SCL"} <= ps: bad.append(f"{i} has only one of its two data wires")
        if {"SDA", "SCL"} <= ps and c.node(f"{i}.SDA") == c.node(f"{i}.SCL"): bad.append(f"{i}: the two data wires are joined")
    for (_, a), i in bus.items():
        if len(i) > 1: bad.append(f"{' and '.join(i)} both answer to address 0x{a:02X}")
    if bus: facts.append("addresses on the data wires: " + ", ".join(f"{i[0]} 0x{a:02X}" for (_, a), i in bus.items()))
    # 6. current: worst case is every servo of a rail held still at full push, plus a quarter
    amps = {}; load_a = lambda q: q.get("i_stall_a") or q.get("i_run_a") or 0
    for r in s.get("rails") or []:
        amps[r.get("item", f"buck_{r['name']}")] = 1.25 * sum(k * load_a(part(p).get("electrical") or {}) for p, k in r["loads"].items())
    if not amps:                                              # one rail: every motor and board that is in the machine
        amps["all"] = 1.25 * sum(load_a(el(i.name)) for i in m.items if i.kind == "bought" and not i.name.startswith(("battery", "buck", "psu", "charger", "usb")))
    want5 = sum(amps.values()); total5 = min(want5, float(s.get("limit_a") or 1e9)); ibat = total5 * float(s.get("v_bus") or 5) / (float(s.get("efficiency") or .88) * float(s.get("v_batt_low") or 7)) if batt else total5
    servo = max([load_a(part(p).get("electrical") or {}) for r in s.get("rails") or [] for p in r["loads"]] or [load_a(el(i.name)) for i in m.items if i.kind == "bought" and i.name.startswith("servo")] or [0]) * 1.25; share = (m.meta.get("wire_share") or {}); thin = 99.0
    for a, b, w in m.nets:
        k = gauge(w)
        if not k: continue
        ends = [x.partition(".") for x in (a, b)]; i = 0.02
        for it, _, p in ends:
            if it.startswith(("battery", "switch", "fuse")) and not any(q in ("IN+", "IN-") for _, _, q in ends): i = max(i, ibat)
            if p in ("IN+", "IN-"): i = max(i, amps.get(it, total5) * float(s.get("v_bus") or 5) / (float(s.get("efficiency") or .88) * float(s.get("v_batt_low") or 7)))
            if p in ("OUT+", "OUT-"): i = max(i, amps.get(it, total5))
            if it.startswith("servo_") and it != "servo_plugs" and it != "servo_hub" and p in ("V+", "GND", "V", "+", "-"): i = max(i, servo)
            if it.startswith(SOURCE) or it in ("servo_plugs", "servo_hub") and p[:2] in ("5V", "GN") and "30" not in w: i = max(i, total5 if it.startswith(SOURCE) else 0)
        if any(it.startswith("sense") or p.startswith("GPIO") for it, _, p in ends) or "purple" in w: i = .02
        i *= share.get(f"{a}>{b}", 1.0)
        if i > .5 and any(it.startswith(("battery", "switch", "fuse")) for it, _, _ in ends): thin = min(thin, AWG[k][1])
        if i > AWG[k][1] * (1.3 if m.meta.get("stall_guard_s") else 1): bad.append(f"wire {a} to {b} is {k} AWG, good for {AWG[k][1]:g} A, but can carry {i:.1f} A")
    facts.append(f"worst case, all motors blocked: {total5:.1f} A at 5 V" + (f", {ibat:.1f} A from the battery" if batt else "") + ("" if any(x.startswith("wire ") for x in bad) else "; every wire is thick enough" + (f" for that, because the program lets go of a blocked motor within {m.meta['stall_guard_s']:g} s" if m.meta.get("stall_guard_s") else "")))
    if want5 > total5: facts.append(f"the motors could ask for {want5:.1f} A; the converter ends at {total5:g} A, so the robot restarts before a wire gets warm")
    # 7. battery safety
    if batt:
        fuse = [i for i in c.terms if i.startswith("fuse")]
        if not fuse: bad.append("no fuse: a pinched battery wire would glow until the battery burns")
        else:
            f = float(el(fuse[0]).get("fuse_a") or 0); walk = (power or {}).get("battery_a") or m.meta.get("battery_run_a")
            first, todo = set(), ["battery.+"]                # everything before the fuse: only plugs and wire joints may be there
            while todo:
                t = todo.pop(); near = {b if a == t else a for a, b, _ in m.nets if t in (a, b)}
                if t.startswith("nut_"): near |= {f"{t.split('.')[0]}.{p}" for p in c.terms[t.split(".")[0]]}
                todo += [x for x in near - first if not x.startswith("fuse")]; first |= near
            if not all(x.startswith(("fuse", "nut_", "plug", "battery")) for x in first): bad.append("the fuse is not the first thing after the battery's plus wire")
            if f > thin: bad.append(f"the {f:g} A fuse blows later than the thinnest battery wire can stand ({thin:g} A)")
            if walk and f < 1.5 * walk: bad.append(f"the {f:g} A fuse is too small for {walk:.1f} A while walking")
            facts.append(f"{f:g} A fuse next to the battery protects wires good for {thin:g} A")
        sense = [x for x in m.pins if x == "vbat"]
        if not sense and m.meta.get("pack_board"): facts.append("nothing in this program reads the battery; only the board inside the pack protects it, so the guide says when to stop")
        elif not sense: bad.append("nothing measures the battery, so it could be drained until it is damaged")
        else: facts.append("the controller reads the battery and sits down before it is too empty")
    return dict(ok=not bad, bad=bad, facts=facts, worst_5v_a=round(total5, 2), worst_battery_a=round(ibat, 2) if batt else None)


if __name__ == "__main__":
    r = check(load(sys.argv[1])); print(json.dumps(r, indent=1)); sys.exit(0 if r["ok"] else 1)
