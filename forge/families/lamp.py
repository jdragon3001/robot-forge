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
from . import walker as W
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
    board: str = F("esp32_s3_zero", "controller part id", hidden=True)


DOWN = 28.0                     # degrees the head can look down before the neck meets the column
PAN = 60.0                      # degrees each way; the cable slot in the base is cut for it
SLOT_R = 22.0                   # the cable comes down on this circle
PINS = dict(pan=2, tilt=4, light=5, sda=11, scl=12)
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
    lids = [((R0 - 8) * math.cos(a), (R0 - 8) * math.sin(a)) for a in np.radians((45, 135, 225, 315))]; z.lids = lids
    m += union(cyl((x, y, z.l1 + .2), UP, 3.4, in0 - z.l1) for x, y in lids) ^ out
    m += union(hull(cyl((x, y, z.l1 + 9), UP, 1.2, in0 - z.l1 - 8), cyl((x * 1.13, y * 1.13, z.l1 + 9), UP, 1.2, in0 - z.l1 - 8)) for x, y in lids) ^ out
    m -= union(cyl((x, y, z.l1), UP, PILOT, 8) for x, y in lids)
    L, w = d["L"] / 2 + z.pc + .3, d["W"] / 2 + z.pc
    m -= put(box(c - L, c + L, -w, w, -9, 60), T)
    m -= put(union(cyl((c + k * d["hole"] / 2, 0, d["ear_t"] - .1), UP, PILOT, 6.6) for k in (-1, 1)), T)
    m -= ring_slot(SLOT_R, 8.4, PAN + 10, z.pan - 3, z.top0 + 1)
    # doors in the wall: power at the back, USB on the left side
    m -= box(-R0 - 2, -R0 + 6, -8, 8, z.l1 - 1, z.l1 + 16)
    m -= put(prism(rrect(13, 8, 3.4), 0, 9), frame((0, R0 - 7, z.l1 + 3.4), (1, 0, 0), (0, 1, 0)))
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
    """The lid with the controller and the power socket on it."""
    circ = lambda r: supere(r, r, 2, 128); R0 = z.R0; l0, l1 = z.l0, z.l1
    fr = lambda x0, x1, y0, y1, h: box(x0 - 1.8, x1 + 1.8, y0 - 1.8, y1 + 1.8, l1 - .1, l1 + h) - box(x0, x1, y0, y1, 0, 40)
    lid = prism(circ(R0 - 1), l0, l1, .8, 0); eL, eW = P.D(s.board, "l", 23.5), P.D(s.board, "w", 18.0); ye = R0 - 3.0; E = (-eW / 2 - .3, eW / 2 + .3, ye - eL - .5, ye)
    clip = CS([circ(R0 - 3.0)]).extrude(40)
    lid += (fr(*E, 3.6) ^ clip) - box(-6, 6, ye - 2, ye + 9, l1 + .05, 30)
    jl, jw, jh = (P.D("dc_jack_screw", k, v) for k, v in (("l", 38), ("w", 14), ("h", 12.5))); jx = -R0 + 4.5; J = (jx - .5, jx + jl + 3, -jw / 2 - 1.5, jw / 2 + 1.5)
    lid += (fr(*J, 5) ^ clip) - box(-R0 - 1, jx + 3, -jw / 2 - 1.5, jw / 2 + 1.5, l1 + .05, 30)
    lid -= union(box(jx + 14, jx + 17.5, sg * (jw / 2 + 5.6) - 1.1, sg * (jw / 2 + 5.6) + 1.1, 0, 30) for sg in (1, -1))      # tie slots
    pads = [((R0 - 6.5) * math.cos(a), (R0 - 6.5) * math.sin(a)) for a in np.radians(range(0, 360, 60))]
    for x, y in z.lids: lid -= cyl((x, y, 0), UP, CLR, 20)
    for x, y in pads: lid -= cyl((x, y, 0), UP, 4.3, l0 + .7)
    b.printed("lid", "body", lid, 10, [(0, 0, -60)], s.color_column, UP, note="bottom, carries the electronics")
    for k, (x, y) in enumerate(z.lids): b.screw(f"scr_lid_{k}", "body", "M2x8", (x, y, l0), UP, ("lid", "base"), 11, "closes the base")
    for k, (x, y) in enumerate(pads): b.add(f"pad_{k}", "bought", "body", cyl((x, y, 0), UP, 3.0, 1.0, 4.0) + cyl((x, y, 1.0), UP, 4.0, l0 - .35), 12, [(0, 0, -30)], "#2a2c31", part="silicone_foot", mass_g=.2, look="rubber", note="stops it sliding")
    t = P.D(s.board, "t", 1.0); ym = (E[2] + E[3]) / 2; bz = l1 + .6; g = slab(eW, eL, t, .8, 0, 0, (0, ym, bz)); y2 = ym + eL / 2
    usb = slab(9, 7.3, 3.0, 1.2, 0, 0, (0, y2 - 3.0, bz + t)); chip = slab(7, 7, .9, .2, 0, 0, (0, y2 - 12.5, bz + t))
    b.add("esp32", "bought", "body", g + usb + chip, 10, [(0, 0, 50)], DARK, part=s.board, mass_g=W.grams(s.board, 4), look="pcb", note="the brain", visual=[(tm(g), "#16181d", "pcb"), (tm(usb), STEEL, "metal"), (tm(chip), "#0b0c0e", "plastic")])
    jb = box(jx + .6, jx + jl - 9, -jw / 2, jw / 2, l1 + .6, l1 + .6 + jh); tb = box(jx + jl - 9.2, jx + jl, -jw / 2 + 1, jw / 2 - 1, l1 + .6, l1 + jh - 2); ho = cyl((jx, 0, l1 + .6 + jh / 2), (1, 0, 0), 3.2, 10)
    b.add("jack", "bought", "body", jb - ho + tb, 10, [(0, 0, 50)], "#15161a", part="dc_jack_screw", note="the power supply plugs in here", visual=[(tm(jb - ho), "#15161a", "plastic"), (tm(tb), "#2f8f5b", "plastic")])


LATE = 1 - W.BENCH            # the walker adds its own bench steps; ours has one, wiring the brain


def step_of(n):
    """Our step for an item the walker's neck and head code made."""
    if n.startswith(("servo_neck", "scr_servo_neck")): return 7
    if n == "horn_neck": return 8
    if n.startswith("scr_horn_neck"): return 9
    return 6 if n == "neck" or n.startswith("scr_head") else 5


def build(s: LampSpec | None = None) -> Machine:
    s = s or LampSpec(); ws, z, d = layout(s); b = Build(); lit = s.face == "light"; q = math.radians
    base(b, s, z, d); column(b, s, z, d)
    k0 = len(b.items); W.neck(b, ws, z, d); light(b, s, ws, z) if lit else W.head(b, ws, z)
    for i in b.items[:k0]: i.step += LATE
    for i in b.items[k0:]: i.step = step_of(i.name) + 1; i.link = "turn" if i.link == "body" else i.link
    k1 = len(b.items); belly(b, s, z)
    for i in b.items[k1:]: i.step += LATE
    if not lit: z.wire = (z.oled.x - 3, 0, z.hz - 12)
    ren = lambda n: "column" if n == "deck" else n                                   # the walker calls the neck's carrier its deck
    for i in b.items:
        i.name = ren(i.name)
        if isinstance(i, Screw): i.joins = tuple(map(ren, i.joins))
    joints = [Joint("pan", "body", "turn", (0, 0, z.pan), UP, -q(PAN), q(PAN), servo="servo_pan", part=s.servo, pin=f"GPIO{PINS['pan']}"),
              Joint("tilt", "turn", "head", (z.nx, z.ny, z.nz), (0, -1, 0), -q(DOWN), q(35), servo="servo_neck", part=s.servo, sign=-1, pin=f"GPIO{PINS['tilt']}")]
    bore = [("turn", (-SLOT_R, 0, z.deck)), ("turn", (-SLOT_R, 0, z.p0)), ("body", (-SLOT_R, 0, z.pan - 4))]; esp = ("body", (0, z.R0 - 26, z.l1 + 4))
    wires = [Wire("pan lead", [("body", (0, -z.off - d["L"] / 2 - 2, z.l1 + 4)), esp], 250), Wire("tilt lead", [("turn", (z.nx - z.off - 13, z.ny - 15, z.nz)), *bore, esp], 250),
             Wire("light cable" if lit else "display cable", [("head", z.wire), ("head", (z.hb - 9, 8, z.hz - 10)), *bore, esp], 330)]
    dev = "led_ring" if lit else "oled"; explode(b.items, z)
    m = Machine(s.name, s.title, s.blurb, items=b.items, joints=joints, wires=wires, steps=steps(s), root="body")
    m.stand = dict(pan=0.0, tilt=0.0); P0 = lambda p, t: dict(pan=q(p), tilt=q(t))
    m.poses = dict(stand=P0(0, 0), look_up=P0(0, 30), look_down=P0(0, -DOWN), left=P0(50, 5), right=P0(-50, 5), curious=P0(25, 18), sleep=P0(0, -DOWN))
    m.pins = {k: v for k, v in PINS.items() if (k == "light") == lit or k in ("pan", "tilt")} if lit else {k: v for k, v in PINS.items() if k != "light"}
    m.nets = [("psu.+", "jack.+", "the supply's own plug"), ("psu.-", "jack.-", "the supply's own plug"), ("jack.+", "servo_pan.+", "red 22AWG"), ("jack.+", "servo_neck.+", "red 22AWG"), ("jack.+", "esp32.5V", "red 22AWG"), ("jack.-", "servo_pan.-", "black 22AWG"), ("jack.-", "servo_neck.-", "black 22AWG"), ("jack.-", "esp32.GND", "black 22AWG"),
              ("esp32.GPIO2", "servo_pan.signal", "yellow 30AWG"), ("esp32.GPIO4", "servo_neck.signal", "yellow 30AWG")]
    m.nets += [("jack.+", "diode.+", "red 22AWG"), ("diode.stripe", "led_ring.5V", "red 30AWG"), ("jack.-", "led_ring.GND", "black 30AWG"), ("esp32.GPIO5", "led_ring.IN", "green 30AWG")] if lit else \
              [("esp32.3V3", "oled.VCC", "red 30AWG"), ("esp32.GND", "oled.GND", "black 30AWG"), ("esp32.GPIO11", "oled.SDA", "blue 30AWG"), ("esp32.GPIO12", "oled.SCL", "green 30AWG")]
    m.supply = dict(v_bus=5.0, buck="psu_5v4a", battery="psu_5v4a", v_batt_low=5.0, efficiency=1.0)      # a wall supply is converter and battery in one
    m.extra_parts = [("psu_5v4a", 1, "the power supply"), ("cap_1000uf", 1, "across the socket's terminals, soaks up the servos' start current"), ("wire_22awg", 1, "power wires"), ("wire_30awg", 1, "signal wires"), ("zip_ties", 1, "holds the power socket"), ("pin_header_36", 1, "two 3-pin plugs for the servos"), ("heat_shrink", 1, "over the solder joints"), ("usb_c_cable", 1, "loads the firmware; must carry data")] + ([("diode_1n4001", 1, "in the plus wire of the light ring, stripe towards the ring")] if lit else [])
    held = {"esp32": "a frame on the lid and foam tape", "jack": "a frame on the lid and a cable tie", "diffuser": "sits between the shade and the ring", "led_ring": "pressed by the light bar", "visor": "sits between the face and the display", "oled": "pressed by the face bar", "oled_glass": "glued to the display board by its maker"}
    held |= {f"pad_{k}": "its own adhesive, in a recess" for k in range(6)}
    bench = [i.name for i in b.items if i.step in (6, 7)]
    m.meta = dict(eyes=s.eyes, held_by=held, subassemblies=dict(head=dict(items=bench, step=10, insert=[(0, 45, 0)]), lid=dict(items=["lid", "esp32", "jack"], step=12, insert=[(0, 0, -60)])), wire_mass_g=15.0, fixed_base=True, walks=False, accent=s.color_accent, face=s.eyes, skin="lamp",
                  tools=["A 1.5 or 1.6 mm drill bit, turned by hand, to open two holes in each servo horn.", "Do not drill the small screw holes of the printed parts: the screws cut their own thread and would not hold in a wider hole.", "Soldering iron and solder, wire cutters and strippers, a small flat screwdriver for the power socket.", "Double-sided foam tape, 1 to 1.6 mm thick; the roll in the parts table will do.", "A multimeter, to check 5 V and the polarity before the first servo is plugged in."],
                  warnings=[f"Use a 5 V supply only. A 9 V or 12 V one fits the same socket and destroys the servos, the {'light' if lit else 'display'} and the controller.", "Do not turn the column by hand while it is on."], after=AFTER)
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
              oled=(56, 0, 96), oled_glass=(56, 0, 96), visor=(76, 0, 96), head=(98, 0, 96), lid=(0, 0, -86), esp32=(0, 0, -58), jack=(0, 0, -58)) | {f"pad_{k}": (0, 0, -100) for k in range(6)}
    for i in items:
        if isinstance(i, Screw): i.explode = tuple(np.add(at[i.joins[0]], np.asarray(i.axis) * -13.0))
        else: i.explode = tuple(map(float, at[i.name]))


def steps(s):
    lit = s.face == "light"
    dev, n4 = ("ring", "three wires, 30 cm long (5V, GND and IN)") if lit else ("display", "four wires, 30 cm long")
    S = [(1, "Print and test the fit gauge", "Print the file gauge.stl first and try your own servo, horn and screws in it. \"Before you start\" says what the dots mean. Then open two holes in the arm of both single-arm horns with the 1.5 or 1.6 mm drill bit, turned by hand: the two that lie over the holes in the gauge. A 2 mm screw driven into the small hole splits the arm.", (1, -1, .9), None),
         (2, "Wire the brain on the table", "Nothing is mounted yet. First plug the supply into the empty power socket and measure at its two screws, red probe on plus: it must read 4.75 to 5.25 V, without a minus sign. Pull the supply out of the wall. Break two 3-pin plugs off the pin header and solder the power wires, the signal wires and these plugs as in the Wiring chart; slide heat shrink over each joint. " + ("The diode sits in the plus wire to the ring, its stripe towards the ring. " if lit else "") + "The servos keep their own plugs, whose wires lie in the order brown (minus), red (plus), orange (signal): give your 3-pin plugs the same order. Cut the power and signal wires 15 cm long. Label the plug on GPIO2 PAN and the one on GPIO4 TILT. " + ("" if lit else "On GND, solder 5 cm of thin black wire together with the power wire and leave its other end free under a bit of tape: the display's black wire joins it in step 11. ") + ""
             "All red (or white) wires go under the plus screw of the power socket and all black wires under the minus screw, twisted together. The capacitor's long leg goes under plus too, the leg beside the stripe under minus; bend it flat. Heat shrink covers its legs except for the last 6 mm: the screws must press on bare metal. Pull at each wire: none may move, and no loose strand may reach the other screw. Plug the supply in once more and measure 5 V between the red and the black wire of both servo plugs. "
             "Pull the supply out of the wall: never have it and the computer's USB connected together, now or later. Load the firmware over USB and write down the name and password of its Wi-Fi as described above, then pull the USB cable out. Plug in both servos, orange wire to the signal pin, plug the supply in, join that Wi-Fi on your phone and press Centre: both must turn and hold. Then unplug the servos and the supply.", (1, -1, .9), None),
         (3, "Servo into the base", "Lay the base upside down, with the low opening for the power plug away from you: that is the back. Lower the servo in with its shaft down through the top and at the middle of the base, its plug hanging out. Two 8 mm screws go through its ears.", (1, -1, -.8), "servo_pan"),
         (4, "Centre the first servo", "Turn the base the right way up and lead the servo cable out through the power opening, so that the base stands flat. Plug this servo into the brain on the table, then the supply into the wall, and press Centre. While it holds, press a single-arm horn on the shaft with the arm pointing to the front, away from the power opening. Pull the supply out of the wall first, then unplug the servo.", (1, -1, .9), "horn_pan"),
         (5, "The column", "Set the column over the horn so that the arm drops into its slot. From above, two 6 mm screws hold the arm. Then the short thick screw from the servo's bag goes down the middle hole into the shaft.", (1, -1, .9), "column"),
         (6, "Build the light" if lit else "Build the face", (f"First solder {n4} to the ring. Lay the shade on its front. Drop in the white disc, then the ring with its lights towards the disc. Lay the bar across and tighten two 6 mm screws until the ring stops moving." if lit else
          f"First solder {n4} to the back of the display, with a tape label at both ends of each wire: VCC, GND, SDA, SCL (if yours came with pins, solder to the pins from behind and cut them short). Lay the face half of the head on its front. Drop in the dark visor, then the display with its pins at the bottom. Put the bar across the back and turn its two short screws by turns, only until the display stops rattling: more can crack the glass."), (-1, -.6, .5), "head"),
         (7, "Join neck and head", f"Lead the {dev}'s wires through the slot in the neck. Put the neck half on the back of the head and drive four 8 mm screws from behind.", (-1, .6, .5), "neck"),
         (8, "Tilt servo", "Lead its plug down through the hole in the column and the curved slot in the base. Lay the servo between the two posts, shaft towards the front and facing the robot's left. Two 8 mm screws go in from the robot's left, the side of the shaft.", (.6, -1, .6), "servo_neck"),
         (9, "Centre the tilt servo", "Plug it into the brain, then the supply into the wall, and press Centre. While it holds, press on the horn with its arm pointing forward. Pull the supply out of the wall first, then unplug the servo.", (.6, 1, .6), "horn_neck"),
         (10, "Put the head on", f"Slide the finished head onto the horn from the robot's left. The screws go in from the same side, through the three holes of the neck: two 6 mm screws in the arm, then the short thick one from the servo's bag in the middle. Lead the {dev}'s wires down the hole in the column and through the curved slot in the base, like the servo's lead. Leave 3 cm slack at the neck.", (.4, 1, .5), "neck"),
         (11, "Mount the brain", f"Turn the robot on its side. Solder the {dev}'s wires to the controller as in the Wiring chart{'' if lit else ' (black goes to the free black wire from step 2, under heat shrink)'} and plug the servos into PAN and TILT. On the loose lid, press the controller into its frame on foam tape, USB socket at the edge. Lay the power socket in the other frame with its opening outwards and pull a cable tie through the two slots beside it. Test now, with the lid still loose and the USB cable out: plug the supply in. {'The ring must light up' if lit else 'The eyes must appear'} and both joints must move. Pull the supply out of the wall.", (-1, 1, 1.2), "esp32"),
         (12, "Close the base", "With the supply out of the wall, turn the column slowly by hand to each side, about 60 degrees and no further: the wires must not pull tight. Fold them in, match the lid to the two openings and fix it with four 8 mm screws.", (1, -1, -.8), "lid"),
         (13, "Rubber feet", "Press the six rubber feet into the rings under the lid.", (1, -1, -.8), "pad_0")]
    return [Step(n, t, x, v, f) for n, t, x, v, f in S]


AFTER = [("First power-on", "Plug the supply in. The two joints wake one after the other and the head looks straight ahead.\nIf a joint buzzes or runs to one end, pull the plug at once and look at that joint's horn."),
         ("When something is wrong", "It restarts when it moves: the big capacitor is missing, or the supply is weaker than 4 A.\nThe head droops: tighten the middle screw of the tilt horn, then its two arm screws.\nThe cable pulls at one end of the turn: feed 3 cm more cable down into the base.")]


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
