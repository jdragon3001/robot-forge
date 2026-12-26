"""Assembly guide from the same description the checks use: build/guide/index.html (and guide.pdf through Chrome).

`uv run python -m forge.guide <machine> [--pdf]`   pictures: film.stills -> build/guide/step_<n>.png"""
from __future__ import annotations
import collections, html, json, re, subprocess, sys
from pathlib import Path
from .assembly import Machine, Screw, load, part, ROOT
from .fit import tool_of

E = html.escape
CSS = """
@page{size:letter;margin:14mm 14mm 16mm}*{box-sizing:border-box}html{font:15px/1.45 "Avenir Next",Inter,system-ui,sans-serif;color:#191b1f;background:#fff}
body{max-width:920px;margin:0 auto;padding:40px 24px}h1{font-size:44px;line-height:1.05;margin:0 0 8px;letter-spacing:-.02em}h2{font-size:26px;margin:44px 0 12px;letter-spacing:-.01em}
.sub{color:#5c6270;font-size:18px;max-width:60ch}.hero{width:100%;margin:24px 0;border-radius:6px}.step{break-inside:avoid;border-top:2px solid #191b1f;padding:14px 0 26px;margin-top:26px;display:grid;grid-template-columns:1fr 1.35fr;gap:24px}
.step h3{margin:0 0 6px;font-size:21px;line-height:1.2}.n{font-size:54px;font-weight:700;line-height:.9;color:#191b1f;border-bottom:6px solid var(--a);display:inline-block;padding-bottom:6px;margin-bottom:10px}.step img{width:100%}.step .wide{grid-column:1/-1}.step.own{gap:14px}.step.own>div:first-child{grid-column:1/-1;columns:2;column-gap:28px}.step .wide svg{width:100%;max-height:125mm}
ul{padding-left:18px;margin:8px 0}table{border-collapse:collapse;width:100%;font-size:13.5px}td,th{text-align:left;padding:6px 8px;border-bottom:1px solid #dcdee3;vertical-align:top}th{font-weight:600}
.warn{border-left:4px solid var(--a);padding:8px 14px;background:#faf6f1;margin:14px 0}.scr{display:inline-block;height:10px;background:#8a909c;border-radius:0 5px 5px 0;vertical-align:middle;margin-right:8px}
.num{font-variant-numeric:tabular-nums;white-space:nowrap}a{color:inherit}@media(max-width:700px){.step{grid-template-columns:1fr}}@media print{html{font-size:12.5px;line-height:1.38}body{padding:0;max-width:none}h2.page{break-before:page;margin-top:0}h2,h3,.n{break-after:avoid}.step{break-inside:auto;margin-top:14px;padding:10px 0 12px;grid-template-columns:1fr 1.15fr;gap:18px}.step>div+div{break-inside:avoid}.step img{max-height:88mm;object-fit:contain}.step p{margin:6px 0;orphans:3;widows:3}tr,li{break-inside:avoid}.n{font-size:40px}.hero{max-height:110mm;object-fit:contain}}
.one{display:block;break-inside:auto}.one .top{display:grid;grid-template-columns:auto 1fr;gap:22px;align-items:start;break-after:avoid;break-inside:avoid}.have{background:#f4f5f7;border-radius:6px;padding:10px 16px;margin:12px 0;break-inside:avoid;font-size:14px}.have ul{columns:2;column-gap:28px}.have li{break-inside:avoid}
.move{display:grid;grid-template-columns:1fr 1fr;gap:24px;border-top:1px solid #d3d6dc;padding:14px 0;break-inside:avoid;align-items:center}.move.bare{grid-template-columns:1fr}.move img{width:100%;display:block}.do{font-size:17px;line-height:1.4;margin:0 0 8px}.do b{color:#5c6270;margin-right:4px}.box{display:inline-block;width:14px;height:14px;border:1.6px solid #191b1f;border-radius:3px;margin-right:9px;vertical-align:-2px}
.move dl{display:grid;grid-template-columns:84px 1fr;gap:4px 12px;margin:0;font-size:14px}.move dt{color:#5c6270}.move dt.t{color:#191b1f;font-weight:700}.move dd{margin:0}.sw{display:inline-flex;gap:2px;margin-right:8px;vertical-align:-2px}.sw i{width:9px;height:14px;border-radius:2px;box-shadow:inset 0 0 0 1px #0003}
"""


LEG = {"fl": "front left", "fr": "front right", "rl": "rear left", "rr": "rear right"}


PLAIN = {"cove": "dark wall", "horn_pan": "turning horn", "horn_lift": "lift horn", "oled": "display", "oled_glass": "display glass", "esp32": "controller", "imu": "motion sensor", "jack": "power socket", "shot": "steel shot", "buck": "5 V converter", "driver": "motor driver"}      # plain words for names that only the design uses


def pretty(n):
    """'upper_rl' -> 'rear left upper leg', 'horn_fl_hip' -> 'front left hip horn'. The app names parts the same way (app/src/ui.js)."""
    if n in PLAIN: return PLAIN[n]
    w = n.replace("scr_", "").replace("femur_", "hip_joint_").replace("_", " ").split(); i = next((k for k, x in enumerate(w) if x in LEG), None)
    if i is None: return " ".join(w)
    kind, rest = w[:i], w[i + 1:]; num = [rest.pop()] if rest and rest[-1].isdigit() else []; out = [LEG[w[i]], *rest, *(["foot pad"] if kind == ["pad"] else kind)]
    return " ".join(out + (["leg"] if (kind and kind[-1] in ("upper", "lower") or not kind) and not rest else []) + num)


def anchor(t): return re.sub(r"[^a-z0-9]+", "-", t.lower()).strip("-")


def paras(text):
    """A step's text in short paragraphs. The app does the same (app/src/ui.js)."""
    out = []
    for s in re.split(r"(?<=[.!?]) (?=[A-Z])", text):          # two or three sentences together, then air: a step is read with a screwdriver in one hand
        if out and len(out[-1]) + len(s) < 190: out[-1] += " " + s
        else: out.append(s)
    return "".join(f"<p>{E(p)}</p>" for p in out)


def tool_name(t):
    """'2.5' -> '2.5 mm hex key', 'PH1' -> 'Phillips PH1'"""
    return f"{t} mm hex key" if re.fullmatch(r"[\d.]+", str(t)) else f"Phillips {t}" if str(t).startswith("PH") else str(t)


def step_rows(m: Machine):
    """[(step, parts [(label, qty)], screws [(size, style, tool, qty, what it holds)])]"""
    out = []
    for s in m.steps:
        parts = collections.Counter(); names = {}
        scr = collections.defaultdict(int)
        for i in m.items:
            if i.step != s.n: continue
            if isinstance(i, Screw): scr[i.size, i.style, tool_of(i), pretty(i.joins[0]) + " to " + pretty(i.joins[-1]) + ("" if i.part else " (this screw is in the servo's bag)")] += 1
            else: parts[re.sub(r" \d+$", "", pretty(i.name)) + (f" ({part(i.part)['name']})" if i.part else " (printed)" if i.kind == "printed" else f" ({i.note or 'bought'})")] += 1
        out.append((s, sorted(parts.items()), [(*k, v) for k, v in sorted(scr.items())]))
    return out


def check(m: Machine):
    """Every item belongs to a described step; returns problems."""
    ns = {s.n for s in m.steps}; bad = [f"{i.name}: step {i.step} is not in the guide" for i in m.items if i.step not in ns]
    bad += [f"step {s.n} has no words" for s in m.steps if not s.text.strip() and not s.moves]
    bad += [f"steps out of order at {b}" for a, b in zip([s.n for s in m.steps], [s.n for s in m.steps][1:]) if b <= a]
    return bad


def end(x):
    """'buck.IN+' -> '5 V converter IN+', the names of the drawing"""
    d, _, p = x.partition("."); return f"{pretty(d)} {p}"


def wiring_svg(m: Machine):
    """Boxes for boards, one line for each net, coloured like the wire."""
    if not m.nets: return ""
    dev = collections.OrderedDict()
    for a, b, _ in m.nets:
        for x in (a, b): d, _, p = x.partition("."); dev.setdefault(d, []); p in dev[d] or dev[d].append(p)
    deg = collections.Counter(x.partition(".")[0] for a, b, _ in m.nets for x in (a, b)); hub = deg.most_common(1)[0][0]
    rest = [d for d in dev if d != hub]; L, Rr = rest[::2], rest[1::2]; pos = {}; sv = []; W = 900; rh = 17
    def col(ds, x):
        y = 20
        for d in ds:
            h = 26 + rh * len(dev[d]); sv.append(f'<rect x="{x}" y="{y}" width="190" height="{h}" rx="5" fill="#fff" stroke="#191b1f"/><text x="{x+10}" y="{y+17}" font-weight="700">{E(pretty(d))}</text>')
            for k, p in enumerate(dev[d]):
                yy = y + 34 + k * rh; right = x < W / 2
                pos[d, p] = (x + (190 if right else 0), yy - 4); sv.append(f'<text x="{x + (182 if right else 8)}" y="{yy}" text-anchor="{"end" if right else "start"}">{E(p)}</text>')
            y += h + 14
        return y
    lines = [((da, pa), (db, pb), w) for a, b, w in m.nets for da, _, pa in [a.partition(".")] for db, _, pb in [b.partition(".")]]
    over = [k for k, (p, q, _) in enumerate(lines) if hub not in (p[0], q[0]) and (p[0] in L) != (q[0] in L)]      # they pass above the middle box, never behind it
    ha = col(L, 10); hb = col(Rr, W - 200); hx = W / 2 - 80; hy = 20 + 9 * len(over); hh = 34 + rh * len(dev[hub]); H = max(ha, hb, hy + hh + 20)
    sv.append(f'<rect x="{hx}" y="{hy}" width="160" height="{hh}" rx="5" fill="#191b1f"/><text x="{hx+80}" y="{hy+18}" text-anchor="middle" fill="#fff" font-weight="700">{E(pretty(hub))}</text>')
    sides = collections.defaultdict(set)
    for p, q, _ in lines:
        for x, o in ((p, q), (q, p)):
            if x[0] == hub: sides[x[1]].add(o[0] in L)
    for k, p in enumerate(dev[hub]):
        yy = hy + 38 + k * rh
        for l in sides[p]: sv.append(f'<text x="{hx + (8 if l else 152)}" y="{yy}" text-anchor="{"start" if l else "end"}" fill="#fff">{E(p)}</text>'); pos[hub, p, l] = (hx if l else hx + 160, yy - 4)
    named = dict(red="#d8322a", black="#22242a", yellow="#d9a400", orange="#e8731f", blue="#2766d8", green="#22924a", white="#9aa0ab", brown="#7a4a25", purple="#7b46c2", grey="#888e99")
    ln = []
    for k, (p, q, w) in enumerate(lines):
        (x1, y1), (x2, y2) = pos[(*p, q[0] in L) if p[0] == hub else p], pos[(*q, p[0] in L) if q[0] == hub else q]; c = named.get(re.split(r"\W", w.lower())[0], "#555")
        if k in over:
            if x1 > x2: x1, y1, x2, y2 = x2, y2, x1, y1
            y = 8 + 9 * over.index(k); e, f = hx - 12, hx + 172; d = f"M{x1},{y1} C{(x1 + e) / 2},{y1} {(x1 + e) / 2},{y} {e},{y} L{f},{y} C{(x2 + f) / 2},{y} {(x2 + f) / 2},{y2} {x2},{y2}"
        elif x1 == x2: d = f"M{x1},{y1} C{x1 + (40 if x1 < W/2 else -40)},{y1} {x2 + (40 if x2 < W/2 else -40)},{y2} {x2},{y2}"
        else: mx = (x1 + x2) / 2; d = f"M{x1},{y1} C{mx},{y1} {mx},{y2} {x2},{y2}"
        ln.append(f'<path d="{d}" fill="none" stroke="{c}" stroke-width="1.8"/>')
    return f'<svg viewBox="0 0 {W} {H + 10}" style="width:100%" font-size="11.5" font-family="inherit">{"".join(ln)}{"".join(sv)}</svg>'


FIRMWARE = """You need a computer with the robot-forge project folder on it and a USB-C cable that carries data. First install two free programs: uv (docs.astral.sh/uv) and arduino-cli (arduino.github.io/arduino-cli). Open a terminal, go into the project folder with cd, and type uv --version and then arduino-cli version: both must answer with a number. Do this with every servo unplugged and the power supply or battery disconnected.
1. Plug the controller into the computer. In the project folder type: arduino-cli board list. It names the port, such as /dev/cu.usbmodem101. No port: hold BOOT, press RESET, let BOOT go.
2. Type: uv run python -m forge.firmware {name} --upload PORT (with the port's name). The first time takes some minutes.
3. Make the robot's own Wi-Fi appear on your phone: open a text line to the robot with arduino-cli monitor -p PORT --config baudrate=921600, type wifi and press Enter, and write down the name and password it answers{screen}. Do this before you pull the cable. Join that Wi-Fi and open http://192.168.4.1.
"Centre", used in the steps, is a button on that page under "Trim the joints". It turns every plugged-in servo to its middle and holds it there until you press another button or cut the power.
From here on the servos take their power from the supply or battery. Pull the USB cable out before you switch that on: the board may join the two 5 V sources, and that can harm the computer. The phone page does all the rest."""


HEX = dict(red="#d8342b", black="#26282e", orange="#ef8a2b", yellow="#f2c530", blue="#3579d8", green="#3aa655", purple="#8b57c9", white="#f1efe8", brown="#7c5135", grey="#8d929b")      # the wires in the app have the same colours


def wire_rows(m):
    """The wire list for paper: one line for a cable whose wires all go the same way."""
    from .moves import table
    rows = collections.OrderedDict()
    for t in table(m): rows.setdefault((t["cable"], t["from_"], t["to"]), []).append(t)
    kinds = [("Power wires", lambda t: t["awg"] <= 22), ("Motor wires", lambda t: t["ends"][1] == "servo plug"), ("Thin wires", lambda t: True)]; out = []; left = list(rows.values())
    for name, f in kinds:
        g = [r for r in left if f(r[0])]; left = [r for r in left if not f(r[0])]
        if g: out.append((name, g))
    return out


def moves_pages(m, out, img):
    """The building steps in single actions, each with its picture (app/test/pages.mjs), then every wire."""
    h = ['<h2 class="page">Put it together</h2><p>Do one numbered line at a time and tick its box. In each picture the new part or wire has its real colour; everything that is there already is grey. A new wire is drawn in front of everything, so that you can follow it.</p>']; cap = lambda t: t[:1].upper() + t[1:]
    for s, parts, scr in step_rows(m):
        li = "".join(f"<li>{q} x {E(n)}</li>" if q > 1 else f"<li>{E(n)}</li>" for n, q in parts) + "".join(f'<li><span class="scr" style="width:{4 * float(z.split("x")[1]):.0f}px"></span>{q} x {z} ({tool_name(t)}): {E(w)}</li>' for z, st, t, w, q in scr) + "".join(f"<li>{E(x)}</li>" for x in m.meta.get("also", {}).get(str(s.n), []))
        h.append(f'<div class="step one"><div class="top"><div class="n">{s.n}</div><div><h3>{E(s.title)}</h3>{paras(s.text) if s.text else ""}</div></div>' + (f'<div class="have"><b>For this step</b><ul>{li}</ul></div>' if li else ""))
        for j, v in enumerate(s.moves):
            pic = img(f"move_{s.n}_{j}.jpg"); rows = "".join(f'<dt class="{c}">{a}</dt><dd>{E(str(v[k]))}</dd>' for a, k, c in (("Use", "tool", ""), ("Right when", "right", ""), ("Test", "test", "t"), ("If not", "fail", "")) if v.get(k))
            flash = "<p>The button is in the Forge app: open start.command in the project folder, choose this robot, then Build, step " + str(s.n) + ".</p>" if v.get("flash") else ""
            h.append(f'<div class="move{"" if pic else " bare"}"><div><p class="do"><span class="box"></span><b>{s.n}.{j + 1}</b> {E(v["do"])}</p>' + (f'<div class="warn"><b>Careful.</b> {E(v["care"])}</div>' if v.get("care") else "") + f"{flash}<dl>{rows}</dl></div>{f'<div>{pic}</div>' if pic else ''}</div>")
        h.append("</div>")
    h.append(f'<h2 id="every-wire" class="page">Every wire</h2><p>{sum(len(w.cores) for w in m.wires)} wires. Use this list to check your work: put a finger on one end, follow the wire, and tick it.</p>')
    for name, g in wire_rows(m):
        h.append(f"<h3>{name}</h3><table><tr><th></th><th>Colour</th><th>From</th><th>To</th><th>Length</th><th>Thickness</th></tr>")
        for r in g:
            t = r[0]; sw = "".join(f'<i style="background:{HEX.get(x["color"], "#888")}"></i>' for x in r); names = [x["color"] for x in r]
            h.append(f'<tr><td><span class="box"></span></td><td><span class="sw">{sw}</span>{E(", ".join(names))}</td><td>{E(cap(t["from_"]))}</td><td>{E(cap(t["to"]))}</td><td class="num">{t["length"]} mm</td><td class="num">{t["mm"]} mm ({t["awg"]} AWG)</td></tr>')
        h.append("</table>")
    for t, body in m.meta.get("after", []): h.append(f'<h2 id="{anchor(t)}">{E(t)}</h2>' + "".join(f"<p>{E(p)}</p>" for p in body.split("\n") if p))
    return "".join(h)


def page(m: Machine, bom, out: Path):
    from .gauge import write as gauge
    gauge_g = gauge(m); acc = m.meta.get("accent") or next((i.color for i in m.printed), "#e8731f")
    img = lambda n, c="": f'<img class="{c}" src="{n}" alt="">' if (out / n).exists() else (out / n).with_suffix(".svg").read_text() if (out / n).with_suffix(".svg").exists() else ""
    h = [f'<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Build {E(m.title)}</title><style>:root{{--a:{acc}}}{CSS}</style><h1>Build {E(m.title)}</h1><p class="sub">{E(m.blurb)}</p>', img("exploded.png", "hero") or img("whole.jpg", "hero")]
    tools = sorted({tool_name(tool_of(s)) for s in m.screws}, reverse=True); mt = m.meta; d = ROOT / "machines" / m.name / "design.py"
    own_family = d.exists() and "forge.families" in (src := d.read_text()) and "SPEC =" in src      # its sizes can be changed in one line
    h.append('<h2 id="before-you-start">Before you start</h2><ul><li>Everything this guide names, the files to print and the program, is in the robot-forge folder on the computer this guide came from.</li>' + ("" if gauge_g is None else "<li>Print the fit gauge first and test it with your own servo and screws. The best pocket has one, two or three dots. Two: print everything as it is. " + (f"One or three: open machines/{m.name}/spec.json, put the line \"clear\": -0.05, (one dot) or \"clear\": 0.10, (three dots) under its first bracket, or change that line if it is there, and run uv run python -m forge.make --again {m.name} in a terminal in the robot-forge folder to get new print files (uv is a free program: docs.astral.sh/uv)." if (ROOT / "machines" / m.name / "spec.json").exists() else f"One or three: open machines/{m.name}/design.py, write clear=-0.05 for one dot or clear=0.10 for three inside the brackets of the line that starts with SPEC, and run uv run python -m forge.plates {m.name} in a terminal in the robot-forge folder to get new print files (uv is a free program: docs.astral.sh/uv)." if own_family else "One or three: these parts come from a published design with a fixed size, so change your slicer's XY hole compensation, by -0.05 mm for one dot or +0.05 mm for three, and print the gauge again until two dots fits best.") + "</li>")
             + "<li>" + mt.get("front", "Front is where the face looks. Left and right are the robot's own, as if you sat on its back.") + "</li>" + f"<li>For the screws: {', '.join(tools) or 'none'}.</li>" + ("" if not m.nets or m.wires and m.wires[0].cores else "<li>Where the wiring chart says red or orange 22AWG, the thick white wire from the list will do: white, red or orange is plus, black is always minus. Mark both ends of every plus wire with tape before you solder it. Thin wires may have any colour: label both ends.</li>" + ("<li>A fire-safe LiPo bag, which is not in the parts table or its total. Charge the battery first: in the bag, on a hard surface, with you in the room. Its small white 3-pin plug goes into the 2S socket of the charger; the thick plug stays free. The charger\'s leaflet says which light means full.</li>" if any(i.part == "battery_2s" for i in m.items) else "") + ("" if any("stripper" in x for x in m.meta.get("tools", [])) else "<li>Wire strippers and cutters.</li>")) + "".join(f"<li>{E(x)}</li>" for x in mt.get("tools", [])) + "</ul>")
    for w in mt.get("warnings", []): h.append(f'<div class="warn">{E(w)}</div>')
    h.append("<h2>What to buy</h2><table><tr><th>Qty</th><th>Part</th><th>Used for</th><th>This robot</th><th>At checkout</th></tr>")
    for r in bom["rows"]:
        usd = lambda x: "?" if x is None else f"${x:.2f}"
        h.append(f'<tr><td class="num">{r["qty"]}</td><td><a href="{E(r["link"] or "")}">{E(r["name"])}</a></td><td>{E(r["why"])}</td><td class="num">{"a tool" if r.get("tool") else usd(r["share"])}</td><td class="num">{"in the pack above" if r["checkout"] == 0 and r.get("kit") else usd(r["checkout"])}</td></tr>')
    h.append(f'<tr><td></td><td>Filament, about {bom["printed_g"]:.0f} g</td><td>{E(bom["filament"])}</td><td class="num">${bom["filament_usd"]:.2f}</td><td class="num">${bom["filament_usd"]:.2f}</td></tr><tr><th></th><th>Total</th><th></th><th class="num">${bom["share_usd"]:.2f}</th><th class="num">${bom["checkout_usd"]:.2f}</th></tr></table><p>{E(bom["note"])}.</p>')
    pr = collections.Counter((i.name, i.color, i.material) for i in m.printed)
    h.append("<h2>What to print</h2>" + f"<p>The files are in machines/{E(m.name)}/build/print: one .stl for each part, and .3mf plates that open in OrcaSlicer or Bambu Studio. The gauge is machines/{E(m.name)}/build/gauge.stl.</p>" + img("flatlay.png", "hero") + "<table><tr><th>Part</th><th>File</th><th>Material</th><th>Weight</th></tr>" + ("" if gauge_g is None else f'<tr><td>fit gauge (print first)</td><td>gauge.stl</td><td>any</td><td class="num">{gauge_g:.1f} g</td></tr>') + "".join(f'<tr><td>{E(pretty(n))}</td><td>{E(n)}.stl</td><td><span style="display:inline-block;width:11px;height:11px;border-radius:3px;background:{c}"></span> {mat}</td><td class="num">{m.mass(n):.1f} g</td></tr>' for (n, c, mat), _ in pr.items()) + "</table>")
    if not (m.wires and m.wires[0].cores) and mt.get("firmware", True) and any((i.part or "").startswith("esp32") for i in m.items):
        h.append('<h2 id="load-the-firmware">Load the firmware</h2>' + "".join(f"<p>{E(p)}</p>" for p in FIRMWARE.format(name=m.name, screen=", or later, once the display is connected, read them there in the first 20 seconds after switching on" if any("oled" in (i.part or "") for i in m.items) else "").split("\n")))
    if m.wires and m.wires[0].cores: return "".join(h) + moves_pages(m, out, img)
    h.append('<h2 class="page">Put it together</h2>')
    for s, parts, scr in step_rows(m):
        li = "".join(f"<li>{q} x {E(n)}</li>" if q > 1 else f"<li>{E(n)}</li>" for n, q in parts)
        sc = "".join(f'<li><span class="scr" style="width:{4 * float(z.split("x")[1]):.0f}px"></span>{q} x {z} ({tool_name(t)}): {E(w)}</li>' for z, st, t, w, q in scr)
        pose = "" if not s.q else "<p><b>Turn first:</b> " + ", ".join(f"{E(pretty(k))} {v * 57.2958:+.0f} deg" for k, v in s.q.items()) + "</p>"
        own = mt.get("drawings", {}).get(str(s.n)); wide = f'<div class="wide">{own}</div>' if own else f'<div class="wide"><b>Every wire of this step</b>{wiring_svg(m)}</div>' if s.n == mt.get("chart_at") else ""
        li += "".join(f"<li>{E(x)}</li>" for x in mt.get("also", {}).get(str(s.n), []))
        h.append(f'<div class="step{" own" if own else ""}"><div><div class="n">{s.n}</div><h3>{E(s.title)}</h3>{paras(s.text)}{pose}<ul>{li}{sc}</ul></div>{"" if own else f"<div>{img(f'step_{s.n}.png')}</div>"}{wide}</div>')
    if m.nets:
        h.append('<h2 id="wiring-chart">Wiring chart</h2>' + wiring_svg(m) + "<table><tr><th>From</th><th>To</th><th>Wire</th></tr>" + "".join(f"<tr><td>{E(end(a))}</td><td>{E(end(b))}</td><td>{E(w)}</td></tr>" for a, b, w in m.nets) + "</table>")
    for t, body in mt.get("after", []): h.append(f'<h2 id="{anchor(t)}">{E(t)}</h2>' + "".join(f"<p>{E(p)}</p>" for p in body.split("\n") if p))
    return "".join(h)


def pictures(m):
    """One picture for every action, taken in the app itself. Needs Node and the app's packages; without them the page stays without pictures."""
    import shutil
    if not (m.wires and m.wires[0].cores and shutil.which("node") and (ROOT / "app/node_modules/playwright-core").is_dir()): return False
    try: return subprocess.run(["node", "app/test/pages.mjs", m.name], cwd=ROOT, capture_output=True, timeout=300).returncode == 0
    except subprocess.TimeoutExpired: return False


def write(m, pdf=False):
    from .bom import write as wb
    from .tools import need
    out = ROOT / "machines" / m.name / "build/guide"; out.mkdir(parents=True, exist_ok=True)
    (out / "index.html").write_text(page(m, wb(m), out))
    if pdf:
        pdf_path = out / "guide.pdf"; pdf_path.unlink(missing_ok=True)
        r = subprocess.run([need("chrome"), "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                        f"--print-to-pdf={out / 'guide.pdf'}", (out / "index.html").as_uri()], capture_output=True, timeout=90)
        # Chrome can exit non-zero on macOS after it has written a whole file: judge the file, not the code
        if not (pdf_path.exists() and pdf_path.read_bytes()[-32:].rstrip().endswith(b"%%EOF")):
            raise RuntimeError(f"Chrome wrote no whole PDF (exit {r.returncode}): {r.stderr[-300:]!r}")
    return out, check(m)


if __name__ == "__main__":
    o, bad = write(load(sys.argv[1]), "--pdf" in sys.argv); print(o, *bad, sep="\n"); sys.exit(bool(bad))
