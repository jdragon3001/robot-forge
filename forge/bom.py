"""Shopping list with money, dates and trust: `uv run python -m forge.bom <machine>` -> build/bom.json"""
from __future__ import annotations
import collections, json, math, sys
from .assembly import Machine, load, part, ROOT

FILAMENT_USD_KG = 20.0   # ordinary PLA spool


def supplies(m, n):
    """What every wired machine needs, whether or not its designer listed it: a list without wire or a charger only looks cheap."""
    if not any(part(p).get("category") == "mcu" for p in n): return []
    if m.meta.get("plug_in"): return []             # it lists its own wires and tools
    return [("wire_22awg", "every plus wire"), ("wire_22awg_black", "every minus wire"), ("wire_30awg", "signal wires"), ("heat_shrink", "over the solder joints"), ("foam_tape", "holds the small boards"), ("usb_c_cable", "loads the firmware; its other plug is USB-A, so a Mac with only USB-C ports needs an adapter, or use a USB-C to USB-C data cable you own")] + ([("charger_2s", "charges the battery")] if n["battery_2s"] else [])


def spools(m):
    """Which filament, how much of each colour: a price by the gram hides that a spool is bought whole."""
    g = collections.defaultdict(float)
    for i in m.printed: g[i.material, i.color] += m.mass(i)
    return [dict(material=k[0], color=k[1], g=round(v)) for k, v in sorted(g.items(), key=lambda x: -x[1])]


def measure(p):
    """The size to check on parts whose sellers disagree and that the fit gauge has no place for."""
    if p.get("trust") not in ("conflict", "guess") or p["category"] in ("servo", "screw") or p["id"] == "switch": return None
    d = p["dims_mm"]; k = [d[x] for x in ("l", "w", "d", "h_total", "h", "t") if d.get(x)][:3]; return " x ".join(f"{x:g}" for x in k) + " mm" if len(k) > 1 else None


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
                         trust=p.get("trust"), measure=measure(p), why="; ".join(why[pid]), mass_g=p.get("mass_g")))
    order = ["servo", "motor", "mcu", "driver", "display", "sensor", "power", "battery", "mech", "bearing", "screw", "insert", "misc"]
    rows.sort(key=lambda r: (order.index(r["category"]) if r["category"] in order else 99, -(r["share"] or 0)))
    g = sum(m.mass(i) for i in m.printed); fil = round(g / 1000 * FILAMENT_USD_KG * 1.1, 2)
    miss = [r["id"] for r in rows if r["share"] is None]
    sp = spools(m); mats = sorted({s["material"] for s in sp})
    return dict(machine=m.name, rows=rows, printed_g=round(g, 1), filament_usd=fil, spools=sp,
                filament=f"{' and '.join(mats)} in {len(sp)} colour{'s' * (len(sp) > 1)}, counted by the gram. A whole spool costs about ${FILAMENT_USD_KG:.0f}; one colour is enough if you like", missing_prices=miss,
                share_usd=round(sum(r["share"] or 0 for r in rows if not r["tool"]) + fil, 2), tools_usd=round(sum(r["checkout"] or 0 for r in rows if r["tool"]), 2),
                checkout_usd=round(sum(r["checkout"] or 0 for r in rows) + fil, 2),
                note="share = what this one machine uses, without tools you keep (charger, cable); checkout = what you pay when packs must be bought whole, with filament by the gram, before tax and shipping")


def write(m):
    b = bom(m); out = ROOT / "machines" / m.name / "build"; out.mkdir(parents=True, exist_ok=True)
    (out / "bom.json").write_text(json.dumps(b, indent=1)); return b


if __name__ == "__main__":
    b = write(load(sys.argv[1]))
    for r in b["rows"]: print(f'{r["qty"]:3d} x {r["id"]:22s} ${r["share"]}  (buy {r["packs"]} pack: ${r["checkout"]})  {r["trust"]}')
    print("one machine $", b["share_usd"], " checkout $", b["checkout_usd"], " missing", b["missing_prices"])
