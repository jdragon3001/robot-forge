"""Fit gauge: print this first (about 25 minutes). `uv run python -m forge.gauge <machine>` -> machines/<machine>/build/gauge.stl

Three servo pockets (one, two, three dots = 0.10, 0.15, 0.25 mm gap per side in CAD), one horn slot, five M2 screw holes,
and beside them the switch cutout in a thin tab. If the switch does not click in, change cutout_l / cutout_w in parts/switch.yaml.
Pick the pocket the servo enters by hand without wobble; set WalkerSpec.clear to its value below. Two dots is what our machines use."""
import sys
from . import partslib as P, rules as R
from .assembly import ROOT
from .families.walker import switch_dims
from .families.solid import box, cyl, prism, rrect, put, frame, tm, bought

GAPS = {1: (0.10, -0.05), 2: (0.15, 0.0), 3: (0.25, 0.10)}     # dots -> (gap per side, value for WalkerSpec.clear)
PILOTS = (1.65, 1.75, 1.85, 1.95, 2.05)                      # rules.SCREWS["M2"]["pilot"] is the middle one


def gauge(pid="mg90s"):
    d = P.servo_dims(pid); cx = d["off"] - d["L"] / 2; h = 9.0; pitch = d["W"] + 7
    g = prism(rrect(66, 3 * pitch + 6, 3), 0, h, .4, .6)
    for k, (dots, (c, _)) in enumerate(GAPS.items()):
        y = (k - 1) * pitch; L, W = d["L"] / 2 + c + .5, d["W"] / 2 + c
        g = g - box(-12 - L, -12 + L, y - W, y + W, -1, h + 1)
        for sg in (-1, 1): g = g - cyl((-12 + sg * d["hole"] / 2, y, h - 7), (0, 0, 1), R.SCREWS["M2"]["pilot"] / 2, 9)
        for j in range(dots): g = g - cyl((-30.8, y + (j - (dots - 1) / 2) * 3, h - .6), (0, 0, 1), .8, 2)
    hd = P.horn_dims(pid); rec = bought(("rec1", pid, .25), lambda: P.horn_recess(.25, "single", pid))
    g = g - put(rec, frame((11, -pitch, h + hd["hub_h"] - hd["rise"] - hd["arm_t"] - .6), (1, 0, 0), (0, 0, -1)))      # horn goes in upside down, flush
    for r in (8.0, 13.5): g = g - cyl((11 + r, -pitch, -1), (0, 0, 1), R.SCREWS["M2"]["clearance"] / 2, h + 2)
    for k, dia in enumerate(PILOTS): g = g - cyl((9 + 5 * k, pitch * .55, 1), (0, 0, 1), dia / 2, h)
    sw = switch_dims(); tab = prism(rrect(40, sw.cw + 12, 3), 0, 1.8, .3, 0) - box(-sw.ch / 2, sw.ch / 2, -sw.cw / 2, sw.cw / 2, -1, 3); g = g + tab.translate((50, 0, 0)) - box(33 + 40, 99, -40, 40, -1, 3)
    return g - cyl((9 + 10, pitch * .55 + 5, h - .6), (0, 0, 1), .8, 2)                                        # dot marks the size our machines use


def drawing():
    """The gauge from above with a word at every place in it, cut from the same solid that is printed."""
    g = gauge(); u, out = 6.4, []; B = g.bounding_box(); X = lambda x: (x - B[0]) * u + 20; Y = lambda y: (B[4] - y) * u + 40; pitch = P.servo_dims("mg90s")["W"] + 7
    for z, c in ((.9, "#e9e6dc"), (4.0, "#f8f6f0"), (8.8, "#f8f6f0")):
        d = "".join("M" + "L".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in p) + "Z" for p in g.slice(z).to_polygons()); out.append(f'<path d="{d}" fill="{c}" fill-rule="evenodd" stroke="#191b1f" stroke-width="{1.6 if z > 8 else .8}"/>')
    t = lambda x, y, s, w=400, a="middle": out.append(f'<text x="{X(x):.0f}" y="{Y(y):.0f}" text-anchor="{a}" font-weight="{w}">{s}</text>')
    for k, s in ((-1, "one dot: tight"), (0, "two dots: ours"), (1, "three dots: loose")): t(-12, k * pitch - 1, s, 700 if k == 0 else 400)
    t(19, -pitch + 7, "horn"); t(19, pitch * .55 - 5.5, "8 mm screw"); t(50, 0, "switch"); t(-34, B[4] + 2.5, "Print this first. A servo should slide into the pocket with two dots by hand.", 700, "start")
    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {X(B[3]) + 20:.0f} {Y(B[1]) + 16:.0f}" font-family="Avenir Next,Inter,system-ui,sans-serif" font-size="15" fill="#191b1f"><rect width="100%" height="100%" fill="#fff"/>{"".join(out)}</svg>'


def write(m):
    """Writes the gauge beside the machine's prints and returns its weight in grams, or None when the machine has none of our servo pockets."""
    if not m.meta.get("gauge", any((i.part or "") == "mg90s" for i in m.items)): return None
    g = tm(gauge()); out = ROOT / "machines" / m.name / "build"; out.mkdir(parents=True, exist_ok=True); g.export(out / "gauge.stl")
    if m.steps and "gauge" in m.steps[0].title.lower(): (out / "guide").mkdir(exist_ok=True); (out / "guide" / f"step_{m.steps[0].n}.svg").write_text(drawing())
    if not g.is_watertight: raise ValueError("the fit gauge is not a closed solid")
    return R.printed_mass_g(g)


if __name__ == "__main__":
    from .assembly import load
    print(f"gauge.stl {write(load(sys.argv[1])):.1f} g")
