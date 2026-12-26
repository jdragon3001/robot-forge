"""Family 'lamp': a small thing that stays on the desk and turns and tilts to look at you, with eyes on a screen or a warm light.

The head, neck and horn joints are the walker's own (forge/families/walker.py); this file adds the round base, the turning column and the light.
Frames as everywhere: x forward, y left, z up, mm. The pan axis is the z axis."""
from __future__ import annotations
import math
from dataclasses import dataclass, replace
from types import SimpleNamespace as NS
import numpy as np
from ..assembly import Machine, Screw, Joint, Wire, Step, part
from .. import partslib as P, rules as R
from . import walker as W, boards, lamp_guide
from .walker import F, Build, WalkerSpec, joint_cut, joint_hardware, m_servo, servo_visual, neck_mount, PILOT, CLR, DARK, STEEL, BRASS, _yz
from .solid import box, cyl, rrect, supere, loft, prism, hull, union, put, frame, tm, slab, CS


@dataclass
class LampSpec:
    name: str = F("lamp", "machine folder name", hidden=True)
    title: str = F("Lamp", "its title", hidden=True)
    blurb: str = F("A small lamp that looks at you.", "one plain sentence", hidden=True)
    face: str = F("light", "what the head carries: a warm dimmable light, or a screen with eyes", choices=["light", "eyes"])
    eyes: str = F("sleepy", "how the eyes look on the screen: sleepy has heavy lids, round is wide awake, happy smiles, sharp is grumpy with slanted brows", choices=["sleepy", "round", "happy", "sharp"])
    height: float = F(118.0, "height of the tilt axis above the table in mm; taller looks more like a lamp, lower more like a pet", 92, 135)
    base_d: float = F(110.0, "diameter of the round base in mm", 106, 124)
    head_w: float = F(56.0, "head width in mm", 48, 60)
    head_h: float = F(50.0, "head height in mm", 46, 56)
    flare: float = F(8.0, "how far the lamp shade opens towards the front in mm; 0 is a plain cup", 0, 10)
    mouth: str = F("robot", "what is cut into the chin under the screen; beak makes it a bird, with pointy ears an owl", choices=["robot", "beak", "smile", "cat", "dog", "bear", "frog"])
    ears: str = F("none", "ears on the head", choices=["none", "pointy", "round", "floppy", "eyebumps"])
    color_head: str = F("#f3ead7", "colour of the head, #rrggbb")
    color_base: str = F("#2f5d62", "colour of the round base, #rrggbb")
    color_column: str = F("#f3ead7", "colour of the turning column, #rrggbb")
    color_accent: str = F("#ff6f4d", "small accent colour, #rrggbb")
    servo: str = F("mg90s", "servo part id", hidden=True)
    board: str = F("esp32_s3_zero_m", "controller part id", hidden=True)


DOWN = 28.0                     # degrees the head can look down before the neck meets the column
PAN = 60.0                      # degrees each way; the cable slot in the base is cut for it
SLOT_R = 22.0                   # the cable comes down on this circle
PINS = dict(sda=11, scl=12, light=10)
CH = dict(pan=0, tilt=15)       # sockets of the servo board
UP, DN = (0, 0, 1), (0, 0, -1)


def layout(s: LampSpec):
    light = s.face == "light"
    ws = WalkerSpec(head_w=max(s.head_w, 56.0) if light else min(s.head_w, 56.0), head_h=max(s.head_h, 48.0) if light else min(s.head_h, 52.0), ears=s.ears, mouth=s.mouth, skin="robot", face=s.eyes, neck=True,
                    color_skin=s.color_head, color_tray=s.color_column, color_accent=s.color_accent, servo=s.servo, board=s.board)
    z = W.layout(ws); z.web = 0; d = P.servo_dims(s.servo)
    z.R0 = s.base_d / 2; z.l0, z.l1 = 1.8, 4.2                                   # lid
    z.pan = z.l1 + 2.2 + d["below"]; z.top0 = z.pan + z.pl0 - 1.5                  # pan servo's ear plane; top of the base
    z.p0, z.p1 = z.pan + z.pl0, z.pan + z.pl1                                       # turning plate
    z.nx = -(z.halfL - z.off) - 11.0; z.nz = s.height; z.deck = z.nz - .3 - d["W"] / 2; z.rim = z.deck - 2.4
    z.hz = z.nz + 2 + (ws.head_h - 42) / 2; z.hb = z.nx + 34.5; z.hf = z.hb + 26
    return ws, z, d


def ring_slot(r, w, a, z0, z1):
    """An arc-shaped slot behind the axis, a degrees each way, round ends."""
    pts = [(r * math.cos(math.pi + t), r * math.sin(math.pi + t)) for t in np.radians(np.linspace(-a, a, 41))]
    return union(hull(cyl((*p, z0), UP, w / 2, z1 - z0, seg=24), cyl((*q, z0), UP, w / 2, z1 - z0, seg=24)) for p, q in zip(pts, pts[1:]))


def base(b, s, z, d):
    R0 = z.R0; T = frame((0, 0, z.pan), (0, 1, 0)); in0 = z.top0 - 2.6
    circ = lambda r: supere(r, r, 2, 128)
    out = loft([(circ(R0 - 1), z.l1 + .2), (circ(R0), z.l1 + 1.6), (circ(R0), z.top0 - 7), (circ(R0 - .9), z.top0 - 3.6), (circ(R0 - 2.6), z.top0 - 1.4), (circ(R0 - 5.2), z.top0)])
    inn = loft([(circ(R0 - 2.4), z.l1), (circ(R0 - 2.4), in0 - 6), (circ(R0 - 7), in0)])
    m = out - inn
    c = -z.off; hw = d["hole"] / 2 + 3.6                                          # servo hangs from a thick bridge under the top
    m += put(box(c - hw, c + hw, -z.halfW, z.halfW, d["ear_t"], in0 - z.pan + .5), T)
    lids = [((R0 - 8) * math.cos(a), (R0 - 8) * math.sin(a)) for a in np.radians((60, 120, 240, 300))]; z.lids = lids
    m += union(cyl((x, y, z.l1 + .2), UP, 3.4, in0 - z.l1) for x, y in lids) ^ out
    m += union(hull(cyl((x, y, z.l1 + 9), UP, 1.2, in0 - z.l1 - 8), cyl((x * 1.13, y * 1.13, z.l1 + 9), UP, 1.2, in0 - z.l1 - 8)) for x, y in lids) ^ out
    m -= union(cyl((x, y, z.l1), UP, PILOT, 8) for x, y in lids)
    L, w = d["L"] / 2 + z.pc + .3, d["W"] / 2 + z.pc
    m -= put(box(c - L, c + L, -w, w, -9, 60), T)
    m -= put(union(cyl((c + k * d["hole"] / 2, 0, d["ear_t"] - .1), UP, PILOT, 6.6) for k in (-1, 1)), T)
    m -= ring_slot(SLOT_R, 8.4, PAN + 10, z.pan - 3, z.top0 + 1)
    # doors in the wall: power at the back, USB on the right side
    m -= box(-R0 - 2, -R0 + 6, -8, 8, z.l1 - 1, z.l1 + 16)
    m -= put(prism(rrect(13, 8, 3.4), 0, 9), frame((0, -(R0 - 7), z.l1 + 3.2), (1, 0, 0), (0, -1, 0)))
    b.printed("base", "body", m, 2, [(0, 0, 80)], s.color_base, DN, note="round base, printed upside down")
    b.add("servo_pan", "bought", "body", put(m_servo(s.servo), T), 2, [(0, 0, -60)], DARK, part=s.servo, visual=servo_visual(s.servo, T), note="turns the column")
    for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_servo_pan_{k}", "body", "M2x8", (T @ np.r_[p[0], p[1], 0, 1])[:3], UP, ("servo_pan", "base"), 2, "servo ear, from below")
    joint_hardware(b, "pan", frame((0, 0, z.pan)), "body", "turn", "servo_pan", "column", z, s.servo, 4, None)


BORE = 4.5      # a servo plug is about 7.6 x 2.5 mm, 8.0 across the corners: it has to pass, not only its wires


def column(b, s, z, d):
    pl = prism(supere(30, 30, 2, 128), z.p0, z.p1, .4, 1.6)
    x0, x1 = z.nx - z.off - z.halfL - 1, z.nx - z.off + z.halfL; y0, y1 = z.ny - z.deep + 3, 13.0
    top = prism(rrect(x1 - x0, y1 - y0, 8) + [(x0 + x1) / 2, (y0 + y1) / 2], z.rim - 3, z.deck, 0, 0)
    foot = prism(rrect(17, 34, 7) + [-19.9, 0], z.p1 - 1, z.p1 + 1); mid = prism(rrect(17.5, 26, 7) + [-20.5, -1], z.p1 + (z.rim - z.p1) * .42, z.p1 + (z.rim - z.p1) * .45)
    m = pl + hull(foot, mid) + hull(mid, top) + neck_mount(NS(neck=True), z, d)
    # room for the neck to swing: a trench on the left of the servo, deeper towards the front
    tr = [(z.nx - 12, z.nz - 10.6), (z.nx + 1, z.nz - 10.6), (z.nx + 40, z.nz - 52), (z.nx + 40, z.nz + 30), (z.nx - 12, z.nz + 30)]
    m -= put(prism(CS([np.array(tr)]), -40, -z.ny - 4.6), frame((0, 0, 0), (1, 0, 0), (0, -1, 0)))
    m -= put(joint_cut(s, z, s.servo), frame((0, 0, z.pan)))
    m -= cyl((-SLOT_R, 0, 0), UP, BORE, z.nz)                                      # cable bore, over the slot in the base
    m -= hull(cyl((-SLOT_R, 0, z.p0 - 1), UP, BORE + .9, 1), cyl((-SLOT_R, 0, z.p0 + .5), UP, BORE - .1, .5))
    b.printed("deck", "turn", m, 4, [(0, 0, 60)], s.color_column, UP, note="turning column, holds the tilt servo")


def light(b, s, ws, z):
    """The head's front half with an LED ring behind a white disc."""
    hb, hf, hz, Wd, H = z.hb, z.hf, z.hz, ws.head_w, ws.head_h; q = W.HEADQ[ws.skin] if isinstance(W.HEADQ, dict) else W.HEADQ; up = frame((0, 0, hz), (0, 1, 0), (1, 0, 0)); fx = (1, 0, 0)
    r = lambda x, dw, p=q: (supere(Wd / 2 - dw, H / 2 - dw, p), x)
    xv = hf - 7.0; xe = hf + 13; fl = s.flare
    out = put(loft([r(hb + .1, 0), r(xv - 3, 0), r(xv + 1, -.2, 3.2), r(xe - 1.2, -fl, 2.6), r(xe, -fl + .4, 2.6)]), up)
    cup = put(loft([r(xv + 2.2, 2.4, 3.1), r(xe + .1, 1.8 - fl, 2.6)]), up); inn = put(loft([r(hb - 1, 1.8), r(xv - 3, 1.8), r(xv, 2.4)]), up)
    m = out - cup - inn; ax = lambda x, rad, l, seg=96: cyl((x, 0, hz), fx, rad, l, seg=seg)
    m -= ax(xv - 1, 17.4, 9); by = 22.0
    keep = put(loft([r(hb + .1, 1), r(xv - 3, 1), r(xv + 1, 1)]), up)
    m += (union(cyl((hb + .1, y, hz + dz), fx, 2.6, xv + .5 - hb) for y, dz in z.hs) + union(cyl((xv - 4.4, sg * by, hz), fx, 2.5, 4.8) for sg in (1, -1))) ^ keep
    m -= ax(xv - 6, 19.4, 6)
    for y, dz in z.hs: m -= cyl((hb - 1, y, hz + dz), fx, PILOT, 8)
    for sg in (1, -1): m -= cyl((xv - 6, sg * by, hz), fx, PILOT, 7.4)
    b.printed("head", "head", m, 14, [(60, 0, 0)], s.color_head, (1, 0, 0), note="lamp shade")
    b.printed("diffuser", "head", ax(xv - 1.2, 19.1, 1.2) + ax(xv - .1, 17.1, 1.7), 14, [(-30, 0, 0)], "#fffdf5", (-1, 0, 0), look="screen", note="white disc that spreads the light; print it in white or natural")
    od, idd, t = (P.D("led_ring_12_warm", k, v) for k, v in (("od", 36.8), ("id", 23.3), ("t", 3.25))); x1 = xv - 1.25
    pcb = ax(x1 - t, od / 2, 1.6) - ax(x1 - 9, idd / 2, 12)
    leds = union(put(box(-2.5, 2.5, -2.5, 2.5, 0, t - 1.6), frame((x1 - t + 1.59, 15.05 * math.cos(a), hz + 15.05 * math.sin(a)), (0, -math.sin(a), math.cos(a)), fx)) for a in np.arange(12) * math.pi / 6)
    b.add("led_ring", "bought", "head", pcb + leds, 14, [(-30, 0, 0)], "#17181c", part="led_ring_12_warm", look="pcb", note="the light", visual=[(tm(pcb), "#17181c", "pcb"), (tm(leds), "#ffe9b8", "plastic")])
    xb = x1 - t - .15; bar = put(prism(rrect(2 * by + 5.4, 7, 2.8), -2.4, 0, .5, .3), frame((xb, 0, hz), (0, 1, 0), fx)) - union(cyl((xb - 9, sg * by, hz), fx, CLR, 20) for sg in (1, -1))
    b.printed("face_bar", "head", bar, 14, [(-30, 0, 0)], s.color_column, (-1, 0, 0), note="presses the ring against the white disc")
    for k, sg in enumerate((1, -1)): b.screw(f"scr_face_{k}", "head", "M2x6", (xb - 2.4, sg * by, hz), fx, ("face_bar", "head"), 14, "light bar")
    z.wire = (xb - 3, 0, hz - 12)


def belly(b, s, z):
    """The lid carries everything electric: the power socket at the back, the servo board on the left, the brain on the right."""
    circ = lambda r: supere(r, r, 2, 128); R0 = z.R0; l0, l1 = z.l0, z.l1
    lid = prism(circ(R0 - 1), l0, l1, .8, 0); clip = CS([circ(R0 - 3.0)]).extrude(40)
    jl, jw, jh = (P.D("dc_jack_screw", k, v) for k, v in (("l", 38), ("w", 14), ("h", 12.5))); jx = -R0 + 4.5; x0, x1, yj = jx - .5, jx + jl + 1.0, jw / 2 + 1.5
    lid += ((box(x0 - 1.8, x1 + 1.8, -yj - 1.8, yj + 1.8, l1 - .1, l1 + 5) - box(x0, x1, -yj, yj, 0, 40)) ^ clip) - box(-R0 - 1, jx + 3, -yj, yj, l1 + .05, 30) - box(x1 - 1, x1 + 3, -5.5, 5.5, l1 + 1.5, 30)
    lid -= union(box(jx + 14, jx + 17.5, sg * (jw / 2 + 5.6) - 1.1, sg * (jw / 2 + 5.6) + 1.1, 0, 30) for sg in (1, -1))      # tie slots
    # servo board on four posts: motor plugs to the wall, power screws to the middle, socket 0 in front
    HT = frame((0, 23.6, l1 + 3.0), (-1, 0, 0)); hp = [(-x, 23.6 - y) for x, y in boards.PCA_HOLES]
    lid += union(cyl((x, y, l1 - .1), UP, 2.6, 3.1) for x, y in hp)
    # brain: pins up, its USB socket at the wall, on two rails with a wall behind and a bar over the far end of its pins
    E = NS(l=P.D(s.board, "l", 23.5), w=P.D(s.board, "w", 18), t=P.D(s.board, "t", 1.0)); ET = frame((0, -(R0 - 3.0), l1 + 4.5), (0, 1, 0)); seat, holes, bar, heads = boards.zero_seat(E.l, E.w, E.t, 4.6)
    lid += put(seat, ET) ^ clip; lid -= put(holes, ET) + union(cyl((x, y, l0 + .9), UP, PILOT, 20) for x, y in hp)
    pads = [((R0 - 6.5) * math.cos(a), (R0 - 6.5) * math.sin(a)) for a in np.radians(range(30, 390, 60))]
    for x, y in z.lids: lid -= cyl((x, y, 0), UP, CLR, 20)
    for x, y in pads: lid -= cyl((x, y, 0), UP, 4.3, l0 + .7)
    b.printed("lid", "body", lid, 3, [(0, 0, -60)], s.color_column, UP, note="bottom, carries the electronics")
    for k, (x, y) in enumerate(z.lids): b.screw(f"scr_lid_{k}", "body", "M2x8", (x, y, l0), UP, ("lid", "base"), 11, "closes the base")
    for k, (x, y) in enumerate(pads): b.add(f"pad_{k}", "bought", "body", cyl((x, y, 0), UP, 3.0, 1.0, 4.0) + cyl((x, y, 1.0), UP, 4.0, l0 - .35), 12, [(0, 0, -30)], "#2a2c31", part="silicone_foot", mass_g=.2, look="rubber", note="stops it sliding")
    z.pads = boards.driver(b, HT, 4) | boards.zero_board(b, ET, E.l, E.w, E.t, 5, s.board, W.grams(s.board, 5))
    for k, (x, y) in enumerate(hp): b.screw(f"scr_driver_{k}", "body", "M2x6", (x, y, l1 + 4.6), DN, ("driver", "lid"), 4, "servo board")
    b.printed("board_clamp", "body", put(bar, ET), 5, [(0, 0, 40)], s.color_column, UP, note="bar that holds the controller by its pins' black feet")
    for k, h in enumerate(heads): b.screw(f"scr_esp_{k}", "body", "M2x6", (ET @ np.r_[h, 1])[:3], DN, ("board_clamp", "lid"), 5, "controller bar")
    jb = box(jx + .6, jx + jl - 9, -jw / 2, jw / 2, l1 + .6, l1 + .6 + jh); tb = box(jx + jl - 9.2, jx + jl, -jw / 2 + 1, jw / 2 - 1, l1 + .6, l1 + jh - 2); ho = cyl((jx, 0, l1 + .6 + jh / 2), (1, 0, 0), 3.2, 10)
    b.add("jack", "bought", "body", jb - ho + tb, 3, [(0, 0, 50)], "#15161a", part="dc_jack_screw", note="the power supply plugs in here", visual=[(tm(jb - ho), "#15161a", "plastic"), (tm(tb), "#2f8f5b", "plastic")])
    for sg, k in ((1, "+"), (-1, "-")): z.pads[f"jack.{k}"] = ("body", (jx + jl, 2.6 * sg, l1 + 5.0), (1.0, 0.0, 0.0))


def pins(s, z, d):
    """Where every pin and wire end is, besides those on the boards of the lid."""
    p = dict(z.pads); e = d["off"] - d["L"] - .6
    for j, l, T in (("pan", "body", frame((0, 0, z.pan), (0, 1, 0))), ("neck", "turn", frame((z.nx, z.ny, z.nz), (1, 0, 0), (0, 1, 0)))):
        for k, t in enumerate(("GND", "V+", "PWM")): p[f"servo_{j}.{t}"] = (l, tuple(float(x) for x in (T @ np.r_[e, 1.2 * (k - 1), 3.5 - d["below"], 1])[:3]), tuple(float(x) for x in -T[:3, 0]))
    if s.face == "light":
        for k, t in enumerate(("GND", "5V", "IN")): p[f"led_ring.{t}"] = ("head", (float(z.wire[0]), 4.0 * (k - 1), float(z.wire[2])), (-1.0, 0.0, 0.0))
    else:
        for k, t in enumerate(("GND", "VCC", "SCL", "SDA")): p[f"oled.{t}"] = ("head", (float(z.oled.x - 2.5), 3.81 - 2.54 * k, float(z.hz - P.D("oled_096_ssd1306", "w", 27.8) / 2 + 1.55)), (-1.0, 0.0, 0.0))
    return p


def cables(s, z, d, Q):
    W_ = []; add = lambda *a, **k: W_.append(boards.cable(Q, *a, **k)); J = ("jumper", "jumper"); lead = ("built in", "servo plug")
    core = lambda j, c: [(col, f"servo_{j}.{t}", f"driver.{t} {c}", 26) for col, t in (("brown", "GND"), ("red", "V+"), ("orange", "PWM"))]
    down = [("turn", (-SLOT_R, 0.0, z.deck - 5)), ("turn", (-SLOT_R, 0.0, z.p0)), ("body", (-SLOT_R, 0.0, z.pan - 4))]
    add("pan lead", core("pan", CH["pan"]), [], 250, 2.0, lead, 16); add("tilt lead", core("neck", CH["tilt"]), down, 250, 2.0, lead, 16)
    for col, k, t in (("red", "+", "V+"), ("black", "-", "GND")): add(f"power, {col}", [(col, f"jack.{k}", f"driver.{t} screw", 18)], [], 60, 2.3, ("bare end, 6 mm", "bare end, 6 mm"), 3)
    add("servo board to brain", [("black", "driver.GND left", "esp32.GND", 28), ("red", "driver.V+ left", "esp32.5V", 28), ("orange", "driver.VCC left", "esp32.3V3", 28)], [], 300, 3.0, J, 15)
    add("data to servo board", [("blue", f"esp32.GPIO{PINS['sda']}", "driver.SDA left", 28), ("green", f"esp32.GPIO{PINS['scl']}", "driver.SCL left", 28)], [], 300, 2.4, J, 15)
    up = [*down[::-1], ("head", (float(z.hb - 9), 8.0, float(z.hz - 11)))]
    if s.face == "light":
        add("light power", [("black", "driver.GND right", "led_ring.GND", 28), ("red", "driver.V+ right", "led_ring.5V", 28)], up, 300, 2.4, ("jumper", "solder"), 2)
        add("light data", [("green", f"esp32.GPIO{PINS['light']}", "led_ring.IN", 28)], up, 300, 1.2, ("jumper", "solder"), 2)
    else: add("display cable", [("black", "driver.GND right", "oled.GND", 28), ("orange", "driver.VCC right", "oled.VCC", 28), ("green", "driver.SCL right", "oled.SCL", 28), ("blue", "driver.SDA right", "oled.SDA", 28)], up, 300, 3.0, J, 2)
    return W_


def build(s: LampSpec | None = None) -> Machine:
    s = s or LampSpec(); ws, z, d = layout(s); b = Build(); lit = s.face == "light"; q = math.radians
    base(b, s, z, d); column(b, s, z, d)
    k0 = len(b.items); W.neck(b, ws, z, d); light(b, s, ws, z) if lit else W.head(b, ws, z)
    for i in b.items[k0:]: i.link = "turn" if i.link == "body" else i.link
    belly(b, s, z)
    if not lit: z.wire = (z.oled.x - 3, 0, z.hz - 12)
    ren = lambda n: "column" if n == "deck" else n                                   # the walker calls the neck's carrier its deck
    for i in b.items:
        i.name = ren(i.name)
        if isinstance(i, Screw): i.joins = tuple(map(ren, i.joins))
    joints = [Joint("pan", "body", "turn", (0, 0, z.pan), UP, -q(PAN), q(PAN), servo="servo_pan", part=s.servo, pin=f"socket {CH['pan']}"),
              Joint("tilt", "turn", "head", (z.nx, z.ny, z.nz), (0, -1, 0), -q(DOWN), q(35), servo="servo_neck", part=s.servo, sign=-1, pin=f"socket {CH['tilt']}")]
    Q = pins(s, z, d)
    dev = "led_ring" if lit else "oled"; explode(b.items, z)
    m = Machine(s.name, s.title, s.blurb, items=b.items, joints=joints, wires=cables(s, z, d, Q), root="body")
    m.stand = dict(pan=0.0, tilt=0.0); P0 = lambda p, t: dict(pan=q(p), tilt=q(t))
    m.poses = dict(stand=P0(0, 0), look_up=P0(0, 30), look_down=P0(0, -DOWN), left=P0(50, 5), right=P0(-50, 5), curious=P0(25, 18), sleep=P0(0, -DOWN))
    m.pins = {k: v for k, v in PINS.items() if lit or k != "light"} | {j.name: j.pin for j in joints}
    m.nets = [("psu.+", "jack.+", "the supply's own plug"), ("psu.-", "jack.-", "the supply's own plug")] + [(c["a"], c["b"], f'{c["color"]} {c["awg"]}AWG') for w in m.wires for c in w.cores]
    m.supply = dict(v_bus=5.0, buck="psu_5v4a", battery="psu_5v4a", v_batt_low=5.0, efficiency=1.0)      # a wall supply is converter and battery in one
    m.extra_parts = [("psu_5v4a", 1, "the power supply"), ("jumper_ff_30", sum(len(w.cores) for w in m.wires if "jumper" in w.ends), "all thin wires; they push on"), ("wire_18awg", 1, "two pieces of 6 cm, red and black, for the power"), ("zip_ties", 1, "holds the power socket"), ("usb_c_cable", 1, "loads the program"), ("multimeter", 1, "the tests in the guide"), ("wire_stripper", 1, "bares the ends of the two power wires")] + ([("diode_1n4001", 1, "in the light's plus wire")] if lit else [])
    held = {"esp32": "rails, a stop and the clamp bar", "jack": "a frame on the lid and a cable tie", "diffuser": "sits between the shade and the ring", "led_ring": "pressed by the light bar", "visor": "sits between the face and the display", "oled": "pressed by the face bar", "oled_glass": "glued to the display board by its maker"}
    held |= {f"pad_{k}": "its own adhesive, in a recess" for k in range(6)}
    bench = [i.name for i in b.items if i.link == "head" and not i.name.startswith(("horn_neck", "scr_horn_neck"))]
    m.meta = dict(eyes=s.eyes, held_by=held, subassemblies=dict(head=dict(items=bench, step="head", insert=[(0, 45, 0)]), lid=dict(items=["lid", "driver", "esp32", "jack", "board_clamp"], step="pan", insert=[(0, 0, -60)])), wire_mass_g=15.0, fixed_base=True, walks=False, accent=s.color_accent, face=s.eyes, skin="lamp",
                  front="Front is where the face looks. Left and right are the robot's own, as if you sat behind it.", no_solder="The light ring needs three soldered wires; the guide shows how. Everything else plugs in or is held by a screw." if lit else "Nothing in this robot is soldered. Every wire plugs in or is held by a screw.", plug_in=True,
                  pads={k: [l, [round(float(x), 2) for x in p], [round(float(x), 3) for x in v]] for k, (l, p, v) in Q.items()},
                  tools=["Phillips PH0 and PH1 screwdrivers, a small flat one, tweezers, a 1.5 mm drill bit to turn by hand, tape and a pen."] + (["A soldering iron with a fine tip, solder with flux inside, and wire cutters."] if lit else []) + ["A phone with Wi-Fi. It is the remote control."],
                  warnings=[f"Use a 5 V supply only. A 9 V or 12 V one fits the same socket and destroys the motors, the {'light' if lit else 'display'} and the brain.", "Never have the power supply and the computer's USB cable connected at the same time.", "Pull the supply out of the wall before you touch any wire.", "Do not turn the column by hand while it is on."], after=lamp_guide.AFTER)
    m.meta["say"] = lamp_guide.words(m, Q); m.steps = lamp_guide.steps(m, s)
    tip = tipping(m, z)
    m.meta["tip_push_n"] = tip
    m.spec = {"looks_around": dict(value=f"{2 * PAN:.0f} deg sideways, {35 + DOWN:.0f} deg up and down", test="collision sweep of every pair of links"), "mass_g": dict(value=round(m.total_mass()), test="sum of CAD volumes and part records"),
              "push_to_tip_n": dict(value=round(tip, 2), limit=.5, test="centre of mass in every pose against the edge of the feet, push at the top of the head"), "size_mm": dict(value=W.size(m), test="CAD bounds"),
              "supply_margin": dict(value=1.25, test="forge.power, all servos stalled")}
    return m


def tipping(m, z):
    """Sideways push in newtons, at the top of the head, that lifts the first foot; worst named pose."""
    r = (z.R0 - 6.5) * math.cos(math.radians(30)); top = z.hz + 25; worst = 99.0           # nearest edge of the hexagon the six pads make
    w = [m.mass(i) / 1000 for i in m.items]; c = [m.mesh(i).center_mass for i in m.items]; M = sum(w)
    for p in m.poses.values():
        T = m.fk(p); x = sum(k * (T[i.link] @ np.r_[v, 1])[:2] for k, v, i in zip(w, c, m.items)) / M
        worst = min(worst, M * 9.81 * (r - float(np.linalg.norm(x))) / top)
    return worst


def explode(items, z):
    at = dict(base=(0, 0, 0), servo_pan=(0, 0, -30), horn_pan=(0, 0, 34), column=(0, 0, 52), servo_neck=(-10, -52, 66), horn_neck=(0, 44, 60), neck=(14, 0, 96), face_bar=(40, 0, 96), led_ring=(56, 0, 96), diffuser=(70, 0, 96),
              oled=(56, 0, 96), oled_glass=(56, 0, 96), visor=(76, 0, 96), head=(98, 0, 96), lid=(0, 0, -96), esp32=(0, 0, -62), jack=(0, 0, -62), driver=(0, 0, -62), board_clamp=(0, 0, -44)) | {f"pad_{k}": (0, 0, -100) for k in range(6)}
    for i in items:
        if isinstance(i, Screw): i.explode = tuple(np.add(at[i.joins[0]], np.asarray(i.axis) * -13.0))
        else: i.explode = tuple(map(float, at[i.name]))


def repair(s: LampSpec, rep: dict):
    """Turn findings into parameter changes, or None when nothing here can help."""
    fit = rep.get("fit") or {}; md = LampSpec.__dataclass_fields__; ch = {}; names = set()
    for k in ("static", "sweep", "order", "screw_access"):
        for x in fit.get(k, []): names |= {str(x.get("a", x.get("item", x.get("screw")))), str(x.get("b", ""))} | set(x.get("hits", {})) | set(x.get("blocked_by", {}))
    def bump(f, by):
        v = min(max(getattr(s, f) + by, md[f].metadata["lo"]), md[f].metadata["hi"])
        if v != getattr(s, f): ch[f] = v
    if any(n.startswith(("head", "neck")) for n in names): bump("height", 8); bump("head_h", -2); bump("flare", -3)
    if any(n.startswith(("esp32", "jack", "lid")) for n in names): bump("base_d", 6)
    if not (rep.get("budget") or {}).get("ok", True) and s.face == "light" and not ch: ch["face"] = "eyes"
    return replace(s, **ch) if ch else None
