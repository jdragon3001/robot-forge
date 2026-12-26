"""Ready-made boards and connectors that plug together, as solids with named pins. `T` places a board: x along it, z up.

Each function adds the item and returns its pins as {"item.PIN": (link, point, the way a plug comes from)}."""
from __future__ import annotations
import numpy as np
from ..assembly import Wire
from .. import rules as R
from .solid import box, cyl, put, slab, tm, union

DARK, STEEL, BRASS, PCB = "#1b1d22", "#c8ccd2", "#d8b25a", "#1e6b4c"
PCA_HOLES = [(sx * 27.95, sy * 9.5) for sx in (1, -1) for sy in (1, -1)]
PCA_COLS = [-24.1 + 2.54 * (k + (k // 4) * 1.0) + 1.2 for k in range(16)]


def _pin(link, T, p, d=(0, 0, 1)): return (link, tuple(float(x) for x in (T @ np.r_[p, 1])[:3]), tuple(float(x) for x in T[:3, :3] @ np.asarray(d, float)))
def _pins(xy, z0, h=8.4): return union(cyl((x, y, z0), (0, 0, 1), .32, h, seg=6) for x, y in xy)


def driver(b, T, step, ends=("right", "left"), link="body", insert=((0, 0, 50),)):
    """Servo board. ends: what the rows of pins at +x and at -x are called."""
    q = lambda m: put(m, T); t = 1.6; g = slab(62.5, 25.4, t, 1.5, 0, 0)
    for x, y in PCA_HOLES: g = g - cyl((x, y, -1), (0, 0, 1), 1.3, 9)
    blk = union(box(PCA_COLS[4 * k] - 1.25, PCA_COLS[4 * k + 3] + 1.25, -11.6, -4.0, t, t + 2.5) for k in range(4)); side = union(box(sx * 29.8 - 1.25, sx * 29.8 + 1.25, -7.6, 7.6, t, t + 2.5) for sx in (1, -1))
    term = box(-4, 4, 4.6, 12, t, t + 8.6); chip = slab(9.7, 4.4, 1, .2, 0, 0, (12, 2.6, t)); pins = _pins([(x, -10.4 + 2.54 * r) for x in PCA_COLS for r in range(3)] + [(sx * 29.8, -6.35 + 2.54 * r) for sx in (1, -1) for r in range(6)], t)
    b.add("driver", "bought", link, q(g + blk + side + term + chip), step, list(insert), PCB, part="pca9685_ready", look="pcb", note="servo board: every motor plugs in here",
          visual=[(tm(q(g)), PCB, "pcb"), (tm(q(blk + side)), DARK, "plastic"), (tm(q(pins)), BRASS, "metal"), (tm(q(term)), "#2f7d4f", "plastic"), (tm(q(chip)), "#0b0c0e", "plastic")])
    p = {f"driver.{n} {k}": _pin(link, T, (x, -10.4 + 2.54 * r, t + 2.5)) for k, x in enumerate(PCA_COLS) for r, n in enumerate(("GND", "V+", "PWM"))}
    p |= {f"driver.{n} {e}": _pin(link, T, (sx * 29.8, -6.35 + 2.54 * r, t + 2.5)) for e, sx in zip(ends, (1, -1)) for r, n in enumerate(("V+", "VCC", "SDA", "SCL", "OE", "GND"))}
    return p | {"driver.V+ screw": _pin(link, T, (2.2, 12.2, t + 3), (0, 1, 0)), "driver.GND screw": _pin(link, T, (-2.2, 12.2, t + 3), (0, 1, 0))}


def imu(b, T, step, link="body", insert=((0, 0, 40),)):
    q = lambda m: put(m, T); g = slab(21, 16, 1.6, 1, 0, 0); ch = slab(4, 4, .9, .2, 0, 0, (0, 0, 1.6)); hd = box(-10.2, 10.2, 5.2, 7.7, 1.6, 4.1); pn = _pins([(-8.89 + 2.54 * k, 6.45) for k in range(8)], 1.6)
    b.add("imu", "bought", link, q(g + ch + hd), step, list(insert), "#1f4fa0", part="imu_ready", look="pcb", note="feels tilt and turning", visual=[(tm(q(g)), "#1f4fa0", "pcb"), (tm(q(ch)), "#0b0c0e", "plastic"), (tm(q(hd)), DARK, "plastic"), (tm(q(pn)), BRASS, "metal")])
    return {f"imu.{n}": _pin(link, T, (-8.89 + 2.54 * k, 6.45, 4.1)) for k, n in enumerate(("VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT"))}


def sense(b, T, step, link="body", insert=((0, 0, 40),)):
    """Battery reader: screws at one end (-y), pins at the other."""
    q = lambda m: put(m, T); g = slab(13, 25, 1.6, .6, 0, 0); tb = box(-5.2, 5.2, -12, -4.4, 1.6, 11.6); hd = box(-3.8, 3.8, 9, 11.5, 1.6, 4.1); pn = _pins([(-2.54 + 2.54 * k, 10.2) for k in range(3)], 1.6)
    b.add("sense", "bought", link, q(g + tb + hd), step, list(insert), "#b3322c", part="volt_25", look="pcb", note="lets the brain read the battery", visual=[(tm(q(g)), "#b3322c", "pcb"), (tm(q(tb)), "#2c57b0", "plastic"), (tm(q(hd)), DARK, "plastic"), (tm(q(pn)), BRASS, "metal")])
    return {"sense.S": _pin(link, T, (2.54, 10.2, 4.1)), "sense.VCC": _pin(link, T, (2.5, -8.2, 11.6)), "sense.GND": _pin(link, T, (-2.5, -8.2, 11.6))}


NUT = (8.3, 18.8, 18.6)
def nut(b, name, T, step, note, link="body", insert=((0, 0, 50),)):
    """Lever connector for three wires, holes up, levers to +x."""
    q = lambda m: put(m, T); g = slab(8.3, 18.8, 18.6, 1.0, .3, .3); lv = union(box(3.2, 4.1, k * 5.9 - 2.5, k * 5.9 + 2.5, 3.5, 13) for k in (-1, 0, 1)); hole = union(cyl((-.6, k * 5.9, 18.45), (0, 0, 1), 1.9, .25) for k in (-1, 0, 1))
    b.add(name, "bought", link, q(g), step, list(insert), "#d9dde0", part="lever_nut_3", look="plastic", note=note, visual=[(tm(q(g)), "#cfd4d8", "plastic"), (tm(q(lv)), "#ef7d23", "plastic"), (tm(q(hole)), "#1a1c20", "plastic")])
    return {f"{name}.{k + 1}": _pin(link, T, (-.6, 5.9 * (k - 1), 18.65)) for k in range(3)}


def zero_board(b, T, L, W, t, step, part, mass, link="body", insert=((0, 0, 50),)):
    """ESP32-S3-Zero with its pins soldered on, lying on its face: pins up, USB below, USB end at -x."""
    q = lambda m: put(m, T); g = slab(L, W, t, .8, 0, 0, (L / 2, 0, 0)); usb = slab(7.3, 9, 3.0, 1.2, 0, 0, (3, 0, -3.0)); chip = slab(7, 7, .9, .2, 0, 0, (12.5, 0, -.9)); btn = union(slab(3, 3.6, 1.6, .3, 0, 0, (3, y, -1.6)) for y in (-6.6, 6.6))
    hd = union(box(.75, 23.57 - .1, sy * 7.62 - 1.25, sy * 7.62 + 1.25, t, t + 2.5) for sy in (1, -1)); xy = [(2 + 2.54 * i, sy * 7.62) for sy in (1, -1) for i in range(9)]; pn = _pins(xy, t, 8.4)
    b.add("esp32", "bought", link, q(g + usb + chip + btn + hd), step, list(insert), DARK, part=part, mass_g=mass, look="pcb", note="the brain",
          visual=[(tm(q(g)), "#16181d", "pcb"), (tm(q(usb)), STEEL, "metal"), (tm(q(chip)), "#0b0c0e", "plastic"), (tm(q(btn)), "#e9e6dc", "plastic"), (tm(q(hd)), DARK, "plastic"), (tm(q(pn)), BRASS, "metal")])
    rows = (("5V", "GND", "3V3", 1, 2, 3, 4, 5, 6), (43, 44, 13, 12, 11, 10, 9, 8, 7))
    return {"esp32." + (f"GPIO{n}" if isinstance(n, int) else n): _pin(link, T, (2 + 2.54 * i, sy * 7.62, t + 2.5)) for sy, r in zip((1, -1), rows) for i, n in enumerate(r)}


def zero_seat(L, W, t, down):
    """Where the S3-Zero lies pins up: two rails with a stop behind, `down` mm high, and a bar with two screws over the far end of its pins.
    In the board's own frame: (rails, screw pilots, bar, screw places on top of the bar)."""
    ey, xc, ph = W / 2 + .2, 19.6, t + 2.5; up = (0, 0, 1)
    seat = union(box(5.5, L + 1.6, *sorted((k * (ey - 1.2), k * (ey + 1.8))), -down, 0) + box(2, L + 1.6, *sorted((k * ey, k * (ey + 1.8))), -down, t) + cyl((xc, k * (ey + 4), -down), up, 2.9, ph + down) for k in (1, -1)) + box(L + .2, L + 1.6, -ey - 1.8, ey + 1.8, -down, t + 1.2)
    bar = slab(8.7, 2 * ey + 14, 2.4, 2, .3, .5, (xc + 1.05, 0, ph + .05)) - union(cyl((xc, k * (ey + 4), 0), up, R.SCREWS["M2"]["clearance"] / 2, 300) + box(15, 22.9, k * 7.62 - .7, k * 7.62 + .7, 0, 300) for k in (1, -1))
    return seat, union(cyl((xc, k * (ey + 4), -4), up, R.SCREWS["M2"]["pilot"] / 2, 30) for k in (1, -1)), bar, [(xc, k * (ey + 4), ph + 2.45) for k in (1, -1)]


PRINTED_ON = {43: "TX", 44: "RX"}      # what stands beside a pin of the S3-Zero when it is not simply its number


def cable(P, name, cores, via, length, d, ends, back=9.0):
    """cores: [(colour, from pin, to pin, gauge)]; via: the places it is led past; back: how far it comes straight out of its far end."""
    mid = lambda t: (P[t[0]][0], tuple(float(v) for v in np.mean([P[x][1] for x in t], 0))); a, z = [c[1] for c in cores], [c[2] for c in cores]
    off = (mid(z)[0], tuple(float(v) for v in np.add(mid(z)[1], np.multiply(P[z[0]][2], back))))
    return Wire(name, [mid(a), *via, off, mid(z)], length, d, cores=[dict(color=c, awg=g, a=x, b=y) for c, x, y, g in cores], ends=ends)
