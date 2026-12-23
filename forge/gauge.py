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


def write(m):
    """Writes the gauge beside the machine's prints and returns its weight in grams, or None when the machine has none of our servo pockets."""
    if not m.meta.get("gauge", any((i.part or "") == "mg90s" for i in m.items)): return None
    g = tm(gauge()); out = ROOT / "machines" / m.name / "build"; out.mkdir(parents=True, exist_ok=True); g.export(out / "gauge.stl")
    if not g.is_watertight: raise ValueError("the fit gauge is not a closed solid")
    return R.printed_mass_g(g)


if __name__ == "__main__":
    from .assembly import load
    print(f"gauge.stl {write(load(sys.argv[1])):.1f} g")
