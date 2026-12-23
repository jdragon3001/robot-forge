"""Shopping list with money, dates and trust: `uv run python -m forge.bom <machine>` -> build/bom.json"""
from __future__ import annotations
import collections, json, math, sys
from .assembly import Machine, load, part, ROOT

FILAMENT_USD_KG = 20.0   # ordinary PLA spool


def supplies(m, n):
    """What every wired machine needs, whether or not its designer listed it: a list without wire or a charger only looks cheap."""
    if not any(part(p).get("category") == "mcu" for p in n): return []
    return [("wire_22awg", "every plus wire"), ("wire_22awg_black", "every minus wire"), ("wire_30awg", "signal wires"), ("heat_shrink", "over the solder joints"), ("foam_tape", "holds the small boards"), ("usb_c_cable", "loads the firmware")] + ([("charger_2s", "charges the battery")] if n["battery_2s"] else [])


def bom(m: Machine):
    n = collections.Counter(i.part for i in m.items if i.part)
    why = collections.defaultdict(list)
    for i in m.items:
        if i.part and i.note and i.note not in why[i.part]: why[i.part].append(i.note)
    for pid, qty, reason in m.extra_parts: n[pid] += qty; why[pid].append(reason)
    for pid, reason in supplies(m, n):
        if not n[pid]: n[pid] = 1; why[pid].append(reason)
    rows = []; kits = collections.defaultdict(int); paid = set()     # parts from one kit box: boxes = the most any size needs
    for pid, q in n.items():
        p = part(pid)
        if p.get("kit"): kits[p["kit"]] = max(kits[p["kit"]], math.ceil(q / ((p.get("pack") or {}).get("qty") or 1)))
    for pid, qty in n.items():
        p = part(pid); pack = p.get("pack") or {}; pq = pack.get("qty") or 1
        each = p.get("price_usd"); pp = pack.get("price_usd")
        if each is None and pp is not None: each = pp / pq
        if pp is None and each is not None: pp = each * pq
        packs = math.ceil(qty / pq); kit = p.get("kit")
        if kit: packs = 0 if kit in paid else kits[kit]; paid.add(kit)
        rows.append(dict(id=pid, name=p["name"], category=p.get("category"), qty=qty, each=each, kit=kit,
                         tool=bool(p.get("tool")), share=None if each is None else round(each * qty * (p.get("robot_uses") or 1), 2), pack_qty=pq, packs=packs,
                         checkout=None if pp is None else round(pp * packs, 2), link=p.get("link"),
                         checked=(p.get("link_checked") or {}).get("date") if isinstance(p.get("link_checked"), dict) else p.get("link_checked"),
                         trust=p.get("trust"), why="; ".join(why[pid]), mass_g=p.get("mass_g")))
    order = ["servo", "motor", "mcu", "driver", "display", "sensor", "power", "battery", "mech", "bearing", "screw", "insert", "misc"]
    rows.sort(key=lambda r: (order.index(r["category"]) if r["category"] in order else 99, -(r["share"] or 0)))
    g = sum(m.mass(i) for i in m.printed); fil = round(g / 1000 * FILAMENT_USD_KG * 1.1, 2)
    miss = [r["id"] for r in rows if r["share"] is None]
    return dict(machine=m.name, rows=rows, printed_g=round(g, 1), filament_usd=fil, missing_prices=miss,
                share_usd=round(sum(r["share"] or 0 for r in rows if not r["tool"]) + fil, 2), tools_usd=round(sum(r["checkout"] or 0 for r in rows if r["tool"]), 2),
                checkout_usd=round(sum(r["checkout"] or 0 for r in rows) + fil, 2),
                note="share = what this one machine uses, without tools you keep (charger, cable); checkout = what you pay when packs must be bought whole, before tax and shipping")


def write(m):
    b = bom(m); out = ROOT / "machines" / m.name / "build"; out.mkdir(parents=True, exist_ok=True)
    (out / "bom.json").write_text(json.dumps(b, indent=1)); return b


if __name__ == "__main__":
    b = write(load(sys.argv[1]))
    for r in b["rows"]: print(f'{r["qty"]:3d} x {r["id"]:22s} ${r["share"]}  (buy {r["packs"]} pack: ${r["checkout"]})  {r["trust"]}')
    print("one machine $", b["share_usd"], " checkout $", b["checkout_usd"], " missing", b["missing_prices"])
