"""Family 'turntable': a plate that turns an object and an arm that lifts a phone round it, to photograph the object from all sides.

One RigSpec -> one Machine. The arm's axis passes through the middle of the object, so the lens stays at one distance and in focus.
The phone lies ACROSS the end of the arm: its own body reaches from the arm to the middle, so nothing but the phone crosses the view.
A drum of steel shot balances the phone, and a 3:1 printed gear lets one MG90S (180 degrees) swing the arm 50 degrees.

World: x to the camera, y left, z up, mm; design pose = arm half way up. Arm frame: u along the arm, t square to it (up), w = -y.
"""
from __future__ import annotations
import math
from dataclasses import dataclass, replace
from types import SimpleNamespace as NS
import numpy as np
from ..assembly import Machine, Item, Screw, Joint, Wire, Step, ROOT, part
from .. import partslib as P, rules as R
from .solid import box, cyl, rrect, prism, hull, union, put, frame, tm, bought, CS, mf
from .walker import F, Build, grams
from . import boards, turntable_guide

STEEL, PCB, CREAMY, DARKM = "#c8ccd2", "#1e6b4c", "#f2efe6", "#26282d"
RATIO, MOD, Z1, Z2 = 3, 1.75, 17, 51          # 17 teeth: the smallest pinion with no undercut
ERR = dict(turn_deg=.4, arm_deg=.4, mount_deg=1.0, mount_mm=3.0, shake_deg=.05)
# ^ one standard deviation. turn: 28BYJ-48 gear play, always approached from one side. arm: MG90S dead band of about 1 degree / 3 plus .25 mm of
#   tooth play at 45 mm. mount: how crooked a person puts the phone in, once per session. All [GUESS] from the parts, none measured.


@dataclass
class RigSpec:
    name: str = F("rig", "machine folder name", hidden=True)
    title: str = F("Orbit", "the machine's title", hidden=True)
    blurb: str = F("A turntable with a phone arm that photographs a small object from every side.", "one plain sentence", hidden=True)
    lens_r: float = F(300.0, "distance from the phone's lens to the middle of the object in mm; shorter shows more detail but some phones cannot focus", 285, 310)
    # Lower first ring, "fits, not measured": low=5, high=61, cove_h=148 (servo 84 of its 90 degrees each way). By a ray test it should see more under a belly (IDEAS.md 39);
    # the ranges below stay where C8 was measured, so forge.make does not offer it yet.
    low: float = F(15.0, "lowest camera height in degrees above level", 12, 22)
    high: float = F(65.0, "highest camera height in degrees above level", 58, 66)
    heights: int = F(3, "how many camera heights in one scan", 2, 4)
    photos: int = F(24, "photos in one turn of the plate", 12, 48)
    cove_h: float = F(136.0, "height of the black curved wall behind the object in mm", 90, 140)
    color_shell: str = F("#f3ead9", "colour of base, post and plate rim, #rrggbb")
    color_arm: str = F("#f3ead9", "colour of the arm, #rrggbb")
    color_accent: str = F("#ff6f4d", "colour of the round balance drum, #rrggbb")
    phone_g: float = F(240.0, "weight of the phone with its case in grams", 170, 280)
    clear: float = F(0.0, "extra servo pocket clearance per side from the fit gauge, mm", hidden=True)


class RigBuild(Build):
    """M3 screws here are the parts library's socket heads: a hex driver, not a Phillips."""
    def add(b, name, kind, link, s, step, *a, **k): out = super().add(name, kind, link, s, step, *a, **k); b.items[-1].step = step; return out      # our own step numbers, whatever the walker does with its
    def screw(b, name, link, size, head, axis, joins, step, note=""):
        if size.split("x")[0] != "M3": super().screw(name, link, size, head, axis, joins, step, note); b.items[-1].step = step; return
        a = np.asarray(axis, float); a /= np.linalg.norm(a); x = np.cross((1, 0, 0) if abs(a[0]) < .9 else (0, 1, 0), a)
        b.items.append(Screw(name, "screw", link, tm(put(bought(("hex", size), lambda: P.screw(size, "hex")), frame(head, x, -a))), color=STEEL, look="metal", part="screw_" + size.lower(), step=step, size=size, style="hex",
                             head=tuple(map(float, head)), axis=tuple(map(float, a)), joins=tuple(joins), insert=[tuple(-a * 45)], note=note))


def layout(s):
    z = NS(lid0=2.4, lid1=4.8, deck0=42.0, deck=45.0, R=110.0, plate_r=88.0, plate0=54.0, plate=58.0, yo=-122.0, yi=-90.0)
    z.zp = z.plate + 52.0; z.mid = (s.low + s.high) / 2; z.half = math.radians((s.high - s.low) / 2)
    z.a = MOD * (Z1 + Z2) / 2; z.gdir = math.radians(295); z.sx, z.sz = z.a * math.cos(z.gdir), z.zp + z.a * math.sin(z.gdir)      # servo axis
    z.top = P.servo_top("mg90s"); h = P.horn_dims("mg90s"); d = P.servo_dims("mg90s"); z.ye = z.yo + 1.0 + z.top                    # ears' underside; turret ends 1 mm inside the post
    z.horn = z.top + max(.5, d["spline_h"] - h["engage"]); z.htop = z.horn + h["hub_h"]; z.harm = z.htop - h["rise"] - h["arm_t"]
    z.g0 = z.htop + .8; z.g1 = z.g0 + 8.0                              # gear teeth, measured along the servo axis
    z.w0, z.w1 = z.g0 - z.ye, z.g1 - z.ye                              # the same, as w = -y: the plane of the inner arm
    z.rol_r, z.rol_z = 70.0, z.plate0 - 11.0; z.rol_a = [90, 215, 330]
    z.lap0, z.lap1, z.end = 112.0, 160.0, s.lens_r - 8.5; z.cw_u = 112.0; z.cw_a = math.radians(150); z.cw_r, z.cw_h = 38.0, 50.0
    z.cradle_w = (45.0, z.w0 - 8.3)                                     # the outer arm lies on the inside of the inner arm
    z.motor_z = 37.0
    return z


def arm_frame(z):
    a = math.radians(z.mid); return frame((0, 0, z.zp), (math.cos(a), 0, math.sin(a)), (0, -1, 0))


def slot(p, q, r, n=24):
    """Capsule outline between two points."""
    p, q = np.array(p, float), np.array(q, float); c = lambda o: [o + r * np.array([math.cos(t), math.sin(t)]) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]
    return CS.hull_points(np.array(c(p) + c(q)))


def union2(s):
    out = CS()
    for x in s: out = out + x
    return out


def disc(r, at=(0, 0), n=96): return CS.circle(r, n).translate(at)


def gear(z, thin=.13, sector=None):
    """Involute spur gear outline, 20 degrees, teeth thinned by `thin` per flank for play. sector = (from, to) radians; tooth 0 points along +x."""
    r = MOD * z / 2; rb = r * math.cos(math.radians(20)); ro = r + MOD; rr = r - 1.25 * MOD; inv = lambda x: math.tan(math.acos(rb / x)) - math.acos(rb / x)
    half = math.pi / (2 * z) + inv(r) - thin / r; rs = np.linspace(max(rb, rr), ro, 9); f = [(q, half - inv(q)) for q in rs]
    one = [(rr - .4, half + .03)] + f + [(q, -a) for q, a in f[::-1]] + [(rr - .4, -half - .03)]; teeth = []
    for k in range(z):
        c = 2 * math.pi * k / z; w = (c - (sector[0] if sector else 0)) % (2 * math.pi)
        if sector and w > sector[1] - sector[0]: continue
        teeth.append(CS([np.array([(q * math.cos(c + a), q * math.sin(c + a)) for q, a in one])[::-1]]))
    return CS.batch_boolean(teeth, mf.OpType.Add), rr


def ext(cs, w0, w1, c=0.0):
    """Extrude in the arm frame from w0 to w1; c = small bevel on both faces (convex outlines only lose a skin, so any outline works)."""
    if not c: return cs.extrude(w1 - w0).translate((0, 0, w0))
    n = max(2, round(c / .3)); h = c / n; out = [cs.extrude(w1 - w0 - 2 * c).translate((0, 0, w0 + c))]
    for k in range(n):
        q = cs.offset(-c * (1 - math.sqrt(1 - ((n - k) / (n + .5)) ** 2)), mf.JoinType.Round).extrude(h + .005); out += [q.translate((0, 0, w0 + k * h)), q.translate((0, 0, w1 - (k + 1) * h - .005))]
    return union(out)


# ---------------------------------------------------------------- bought parts
def m_motor():
    """28BYJ-48: origin on the shaft axis at the mounting face, shaft to +z, can centre at x = -8."""
    s = cyl((-8, 0, -19), (0, 0, 1), 14, 19) + (hull(cyl((-8, 17.5, -1), (0, 0, 1), 3.5, 1), cyl((-8, -17.5, -1), (0, 0, 1), 3.5, 1)) - cyl((-8, 17.5, -3), (0, 0, 1), 2.1, 6) - cyl((-8, -17.5, -3), (0, 0, 1), 2.1, 6))
    s += box(-25, -18, -7.3, 7.3, -17.5, -.8) + cyl((0, 0, -.1), (0, 0, 1), 4.5, 1.6)
    return s, cyl((0, 0, 0), (0, 0, 1), 2.5, 3.5) + (cyl((0, 0, 3), (0, 0, 1), 2.5, 5) ^ box(-1.5, 1.5, -3, 3, 0, 9))


def m_608():
    return cyl((0, 0, -3.5), (0, 0, 1), 11, 7, seg=72) - cyl((0, 0, -5), (0, 0, 1), 4, 10)


def build(s: RigSpec | None = None) -> Machine:
    s = s or RigSpec(); z = layout(s); b = RigBuild(); d = P.servo_dims("mg90s"); A = arm_frame(z); er, et = A[:3, 0], A[:3, 1]; pivot = np.array([0, 0, z.zp])
    aw = lambda u, t, w: tuple(pivot + u * er + t * et - w * np.array([0, 1.0, 0])); arm = lambda m: put(m, A)
    PM3, CM3, HM3 = R.SCREWS["M3"]["pilot"] / 2, R.SCREWS["M3"]["clearance"] / 2, R.head_recess_d("M3", "hex") / 2; up, dn = (0, 0, 1), (0, 0, -1)

    # ---- body: a round drum with a flat side for the post. Printed upside down.
    side = CS.hull_points(np.vstack([disc(z.R, n=128).to_polygons()[0], [(-50, z.yo + 1), (50, z.yo + 1)]])); inner = side.offset(-2.4, mf.JoinType.Round)
    body = ext(side, z.lid1 + .2, z.deck) - side.offset(-2.4, mf.JoinType.Round).extrude(z.deck0 - 0).translate((0, 0, 0))
    body = body ^ ext(side, -20, z.deck, 2.4)
    lidpts = [((z.R - 7.5) * math.cos(math.radians(a)), (z.R - 7.5) * math.sin(math.radians(a))) for a in (20, 75, 130, 167)] + [(-44, z.yo + 9), (44, z.yo + 9)]
    fill = ext(inner, z.lid1 + .2, z.deck0 + .1)
    body += union(cyl((x, y, z.lid1 + .2), up, 4.6, z.deck0 - z.lid1) for x, y in lidpts) + (union(box(*sorted((x * .9, x * 1.1)), *sorted((y * .97, y * 1.09)), z.lid1 + 9, z.deck0 + .1) for x, y in lidpts) ^ fill)
    body -= union(cyl((x, y, z.lid1), up, PM3, 9.5) for x, y in lidpts)
    mot = [(-8, 17.5), (-8, -17.5)]; alt = [(16, 8), (-16, 8)]                                   # second pair: the 32 mm variant, motor turned a quarter
    body += union(cyl((x, y, z.motor_z), up, 5, z.deck0 - z.motor_z + .1) for x, y in mot + alt) - cyl((-8, 0, 0), up, 14.8, z.motor_z + .01)
    body -= union(cyl((x, y, z.motor_z - .1), up, PM3, 6.9) for x, y in mot + alt) + cyl((0, 0, 30), up, 8.0, 20)
    for a in z.rol_a:                                                                       # roller seats: the axle drops in from above, the load holds it down
        T = put_at(a, z.rol_r); body += put(box(-10.5, 10.5, -8, 8, z.rol_z - 8, z.deck0 + .1), T) ^ fill
        body -= put(box(-4.6, 4.6, -12.5, 12.5, z.rol_z - 13, z.deck + 1), T) + put(hull(cyl((-9.7, 0, z.rol_z), (1, 0, 0), 4.15, 19.4), box(-9.7, 9.7, -4.15, 4.15, z.deck + 1, z.deck + 2)), T)
    postscr = [(-24, -98.0), (36, -98.0), (-24, -114.0), (-4, -114.0)]
    body += union(cyl((x, y, z.deck0 - 3), up, 5, 3.1) for x, y in postscr) ^ fill
    body -= union(cyl((x, y, 30), up, CM3, 20) + cyl((x, y, 0), up, HM3, z.deck0 - 1.5) for x, y in postscr)
    covs = [math.radians(a) for a in (180 - 44, 180, 180 + 44)]; cr = 101.0; covpt = [(cr * math.cos(a), cr * math.sin(a)) for a in covs]
    body -= union(cyl((x, y, 30), up, CM3, 20) for x, y in covpt)
    body -= box(-1, 11, z.yi - 9, z.yi - 2, 30, 50)                                          # servo lead, plug first
    sw = (z.R * math.cos(math.radians(-38)), z.R * math.sin(math.radians(-38)))               # switch on a flat at the front right
    TS = frame((z.R - 4.2, 0, 24), (0, 1, 0), (1, 0, 0)); TS = rotz(-38) @ TS                       # local x along the wall, z outward
    body += put(box(-16.4, 16.4, -12.9, 12.9, -2.4, 3), TS) ^ ext(side, z.lid1 + .2, z.deck); body -= put(box(-14, 14, -10.5, 10.5, 0, 12), TS)
    body -= put(box(-9.7, 9.7, -6.7, 6.7, -8, 5), TS)
    body -= put(prism(rrect(13, 8, 3.4), 0, 9), frame((-z.R - 2, 0, z.lid1 + 3.2), (0, 1, 0), (1, 0, 0))) + put(box(-z.R - 5, -z.R + 8, -8, 8, 0, z.lid1 + 16), rotz(JACK))       # doors for the brain's USB socket and the power plug
    b.printed("body", "base", body, 1, [(0, 0, 80)], s.color_shell, dn)

    # ---- lid with the electronics
    lid = ext(side, z.lid0, z.lid1, .8); feet = [(74, 70), (-74, 70), (-92, -48), (92, -48), (-34, -131), (34, -131)]      # the arm and drum hang on one side: two feet stand out on tabs there
    lid -= union(cyl((x, y, 0), up, CM3, 10) for x, y in lidpts) + union(cyl((x, y, 0), up, 3.5, 20) for x, y in mot + alt)      # a screwdriver reaches the motor's screws through these
    fr = lambda x0, x1, y0, y1, h: box(x0 - 1.6, x1 + 1.6, y0 - 1.6, y1 + 1.6, z.lid1 - .1, z.lid1 + h) - box(x0, x1, y0, y1, 0, 30)
    uln = (-20 - 18.2, -20 + 18.2, 48, 81.5); lid += fr(*uln, 4) - box(uln[0] + 8, uln[1] - 8, uln[3] - 1, uln[3] + 4, z.lid1 + .1, 20)
    # power socket at the back, a little to the right; servo board beside the lift servo's hole; brain with its USB socket in the back wall
    TJ = rotz(JACK); jl, jw, jh = (P.D("dc_jack_screw", k, v) for k, v in (("l", 38), ("w", 14), ("h", 12.5))); jx = -z.R + 5.5; yj = jw / 2 + 1.5; l1 = z.lid1
    lid += put(box(jx - 2.3, jx + jl + 2.8, -yj - 1.8, yj + 1.8, l1 - .1, l1 + 5) - box(jx - 3, jx + jl + 1, -yj, yj, 0, 40) - box(jx + jl, jx + jl + 4, -5.5, 5.5, l1 + 1.5, 30), TJ)
    lid -= put(union(box(jx + 14, jx + 17.5, k * (jw / 2 + 5.6) - 1.1, k * (jw / 2 + 5.6) + 1.1, 0, 30) for k in (1, -1)), TJ)
    TD = frame((12, -60, l1 + 3.0)); hp = [(12 + x, -60 + y) for x, y in boards.PCA_HOLES]; lid += union(cyl((x, y, l1 - .1), up, 2.6, 3.1) for x, y in hp)
    E = NS(l=P.D("esp32_s3_zero_m", "l", 23.5), w=P.D("esp32_s3_zero_m", "w", 18), t=P.D("esp32_s3_zero_m", "t", 1.0)); TE = frame((-z.R + 3.4, 0, l1 + 4.5)); seat, holes, bar, heads = boards.zero_seat(E.l, E.w, E.t, 4.6)
    lid += put(seat, TE); lid -= put(holes, TE) + union(cyl((x, y, z.lid0 + .9), up, R.SCREWS["M2"]["pilot"] / 2, 20) for x, y in hp)
    lid = lid ^ (ext(side, 0, z.lid1 + .1) + ext(side.offset(-2.8, mf.JoinType.Round), 0, 60))                                  # nothing on the lid reaches into the wall
    for x, y in feet[4:]:                                                                   # flat tabs, no higher than the lid's own plate
        tab = CS.hull_points(np.vstack([CS.circle(8, 48).translate(q).to_polygons()[0] for q in ((x, y), (x * .9, -108))])); lid += (ext(tab, z.lid0, z.lid1, .8) - ext(side, z.lid0 - 1, z.lid1 + 1)) + (ext(tab, z.lid0, z.lid1) ^ ext(side, z.lid0, z.lid1) ^ box(-60, 60, -200, -100, z.lid0 + .8, z.lid1))
    b.printed("lid", "base", lid, 4, [(0, 0, -60)], DARKM, up)
    for k, (x, y) in enumerate(feet): b.add(f"foot_{k}", "bought", "base", cyl((x, y, 0), up, 4, 2.4), 6, [(0, 0, -30)], "#2a2b2f", part="silicone_foot", look="rubber", mass_g=.3, note="stops the base sliding")
    z.pads = boards.driver(b, TD, 4, link="base") | boards.zero_board(b, TE, E.l, E.w, E.t, 4, "esp32_s3_zero_m", grams("esp32_s3_zero_m", 5), link="base")
    for k, (x, y) in enumerate(hp): b.screw(f"scr_driver_{k}", "base", "M2x6", (x, y, l1 + 4.6), dn, ("driver", "lid"), 4, "servo board")
    b.printed("board_clamp", "base", put(bar, TE), 4, [(0, 0, 40)], DARKM, up, note="bar that holds the controller by its pins' black feet")
    for k, h in enumerate(heads): b.screw(f"scr_esp_{k}", "base", "M2x6", tuple((TE @ np.r_[h, 1])[:3]), dn, ("board_clamp", "lid"), 4, "controller bar")
    jb = box(jx + .6, jx + jl - 9, -jw / 2, jw / 2, l1 + .6, l1 + .6 + jh) - cyl((jx, 0, l1 + .6 + jh / 2), (1, 0, 0), 3.2, 10); tb = box(jx + jl - 9.2, jx + jl, -jw / 2 + 1, jw / 2 - 1, l1 + .6, l1 + jh - 2)
    b.add("jack", "bought", "base", put(jb + tb, TJ), 4, [(0, 0, 50)], "#15161a", part="dc_jack_screw", note="the power supply plugs in here", visual=[(tm(put(jb, TJ)), "#15161a", "plastic"), (tm(put(tb, TJ)), "#2f8f5b", "plastic")])
    for k, q in ((1, "+"), (-1, "-")): z.pads[f"jack.{q}"] = ("base", tuple(float(v) for v in (TJ @ (jx + jl, 2.6 * k, l1 + 5, 1))[:3]), tuple(float(v) for v in TJ[:3, 0]))
    # motor driver: signal pins in front of the chip, power pins at its left end, the motor's white socket behind
    g = box(uln[0] + .7, uln[1] - .7, uln[2] + .7, uln[3] - .7, l1 + .3, l1 + 1.9); chip = box(-28, -8, 58, 65, l1 + 1.9, l1 + 5.5); wh = box(-27, -13, 69, 76, l1 + 1.9, l1 + 9); hd = box(-23.2, -12.8, 50, 52.6, l1 + 1.9, l1 + 4.4) + box(-36.8, -34.2, 59, 64.2, l1 + 1.9, l1 + 4.4)
    mk = lambda pts: union(cyl((x, y, l1 + 1.9), up, .32, 8.4, seg=6) for x, y in pts); si = [(-21.8 + 2.54 * k, 51.3) for k in range(4)]; pw = [(-35.5, 60.3), (-35.5, 62.9)]
    b.add("stepper", "bought", "base", g + chip + wh + hd, 4, [(0, 0, 40)], PCB, part="uln2003", look="pcb", note="drives the plate motor",
          visual=[(tm(g), PCB, "pcb"), (tm(chip + hd), "#1b1d22", "plastic"), (tm(wh), "#f2f0e8", "plastic"), (tm(mk(si + pw)), "#d8b25a", "metal")])
    at = lambda x, y, zz=l1 + 4.4: ("base", (float(x), float(y), float(zz)), (0.0, 0.0, 1.0)); z.pads |= {f"stepper.IN{k + 1}": at(*q) for k, q in enumerate(si)} | {"stepper.-": at(*pw[0]), "stepper.+": at(*pw[1])}
    z.pads |= {f"stepper.M{k + 1}": at(-25 + 2.5 * k, 72.5, l1 + 9) for k in range(5)} | {f"motor.M{k + 1}": ("base", (-25.0, -4.0 + 2.0 * k, z.motor_z - 9), (-1.0, 0.0, 0.0)) for k in range(5)}
    for k, (x, y) in enumerate(lidpts): b.screw(f"scr_lid_{k}", "base", "M3x8", (x, y, z.lid0), up, ("lid", "body"), 5, "closes the base")

    # ---- plate motor
    can, shaft = m_motor(); M = np.eye(4); M[2, 3] = z.motor_z
    b.add("motor", "bought", "base", put(can - cyl((0, 0, -2), (0, 0, 1), 2.7, 9), M), 2, [(0, 0, -50)], STEEL, part="stepper_28byj48", look="metal", note="turns the plate",
          visual=[(tm(put(can, M)), STEEL, "metal"), (tm(put(box(-25.1, -17.9, -7.4, 7.4, -17.6, -.7), M)), "#2766d8", "plastic")])
    b.add("motor_shaft", "bought", "plate", put(shaft, M), 2, [(0, 0, -50)], "#d8b25a", mass_g=.8, look="metal", note="flat end of the motor's shaft; comes with the motor")
    for k, (x, y) in enumerate(mot): b.screw(f"scr_motor_{k}", "base", "M3x8", (x, y, z.motor_z - 1), up, ("motor", "body"), 2, "holds the plate motor")

    # ---- rollers and plate
    for k, a in enumerate(z.rol_a):
        T = put_at(a, z.rol_r); axl = cyl((-9.5, 0, z.rol_z), (1, 0, 0), 3.9, 19) - box(-20, 20, -9, 9, z.rol_z - 9, z.rol_z - 3.5)
        b.printed(f"axle_{k}", "base", put(axl, T), 7, [(0, 0, 50)], DARKM, up, touches={f"roller_{k}": 12.0})
        b.add(f"roller_{k}", "bought", "base", put(put(m_608(), frame((0, 0, z.rol_z), (0, 1, 0), (1, 0, 0))), T), 7, [(0, 0, 50)], STEEL, part="bearing_608", look="metal", note="carries the plate, so the motor only turns it")
    pr = z.plate_r; plate = prism(CS.circle(pr, 160), z.plate0, z.plate, 0, .8) + (ext(CS.circle(pr, 160) - CS.circle(pr - 2.4, 160), z.deck + 2.5, z.plate0 + .1)) + cyl((0, 0, z.motor_z + 4.0), up, 6.5, z.plate0 - z.motor_z - 3.9)
    plate -= box(-1.65, 1.65, -2.65, 2.65, 0, z.motor_z + 9) ^ cyl((0, 0, 0), up, 2.7, 60)
    b.printed("plate", "plate", plate, 8, [(0, 0, 60)], DARKM, dn)

    # ---- cove: the dark, plain background behind the object
    half = math.radians(54); ring = lambda r0, r1, h: CS([np.array([(r * math.cos(t), r * math.sin(t)) for r, ts in ((r1, np.linspace(math.pi - h, math.pi + h, 60)), (r0, np.linspace(math.pi + h, math.pi - h, 60))) for t in ts])])
    z1 = z.deck + s.cove_h
    arc = ring(96.0, 98.4, half); cove = ext(arc, z.deck, z1) + (union(cyl((x, y, z.deck), up, 4.6, 14) + cyl((x, y, z.deck + 14), up, 4.6, 9, r2=.6) for x, y in covpt) - cyl((0, 0, 0), up, 96.2, 300, seg=160))
    lim = []                                                                                          # rounded top corners, cut in the unrolled wall
    for sg in (-1, 1):
        w = 14.0
        for k in range(32):
            a0, a1 = half - w / 97 * (1 - k / 32), half - w / 97 * (1 - (k + 1) / 32) + 1e-3; h = w - math.sqrt(max(0, w * w - (w * (k + .5) / 32) ** 2)); lim.append(put(ext(ring(90, 105, (a1 - a0) / 2), z1 - h, z1 + 1), rotz(sg * math.degrees((a0 + a1) / 2))))
    cove -= union(lim) + union(cyl((x, y, z.deck - 1), up, PM3, 10.5) for x, y in covpt)
    b.printed("cove", "base", cove, 3, [(0, 0, 90)], "#17181b", up)
    for k, (x, y) in enumerate(covpt): b.screw(f"scr_cove_{k}", "base", "M3x12", (x, y, z.deck0), up, ("body", "cove"), 3, "holds the dark wall")

    # ---- post with the lift servo and the arm's bearing
    XZ = frame((0, 0, 0), (1, 0, 0), (0, -1, 0)); out = CS.hull_points(np.vstack([disc(35, (0, z.zp)).to_polygons()[0], [(-33, z.deck), (50, z.deck), (-33, z.deck + 14), (50, z.deck + 14)]]))
    post = put(ext(out, -z.yi, -z.yo, 1.6), XZ); jr = 20.0; g = R.GAP["free"] + R.PROCESS_ERR["bore"] / 2
    ax = lambda y, r, l, r2=None: cyl((0, y, z.zp), (0, -1, 0), r, l, r2, seg=96)
    post -= ax(0, jr + g, 200) + ax(z.yi + 1, 26.4, 7.5) + ax(z.yi - 6.5, 26.4, 6.4 - g, jr + g)
    SV = frame((z.sx, z.ye, z.sz), (1, 0, 0), (0, -1, 0)); pc = R.GAP["snug"] + R.PROCESS_ERR["pocket"] + s.clear; cx = d["off"] - d["L"] / 2; L, W = d["L"] / 2 + pc + .4, d["W"] / 2 + pc
    pk = box(cx - L, cx + L, -W, W, -d["below"] - .6, 40) + box(cx - d["ear_l"] / 2 - .8, cx + d["ear_l"] / 2 + .8, -W - .3, W + .3, 0, 40) + cyl((0, 0, 10), up, 19.3, 30)
    pk += union(cyl((cx + k * d["hole"] / 2, 0, -8), up, R.SCREWS["M2"]["pilot"] / 2, 9) for k in (-1, 1)) + box(cx - L - 4.5, cx - L + 1, -4.6, 4.6, -d["below"] - .6, -d["below"] + 5)
    lx = z.sx + cx - L; post -= put(pk, SV) + box(lx - 4.5, lx + 4.7, z.yi - 7, z.yi - 1.9, z.deck - 1, z.sz)
    post -= union(cyl((x, y, z.deck - 1), up, PM3 + .05, 11) for x, y in postscr)
    gc = [(-12, z.deck + 10), (46, z.deck + 3.6)]; post -= put(union(cyl((x, y, -z.yo - 5.6), up, PM3, 9) for x, y in gc), XZ)
    b.printed("post", "base", post, 3, [(0, 0, 80)], s.color_shell, (0, -1, 0))
    for k, (x, y) in enumerate(postscr): b.screw(f"scr_post_{k}", "base", "M3x12", (x, y, z.deck0 - 1.5), up, ("body", "post"), 3, "holds the post")
    from .walker import servo_visual, m_servo, m_horn
    b.add("servo_lift", "bought", "base", put(m_servo("mg90s"), SV), 9, [(0, -60, 0)], "#23262d", part="mg90s", note="lifts the arm", visual=servo_visual("mg90s", SV))
    for k, (x, _, zz) in enumerate(P.servo_screw_points("mg90s")): b.screw(f"scr_servo_{k}", "base", "M2x8", tuple((SV @ (x, 0, zz, 1))[:3]), (0, 1, 0), ("servo_lift", "post"), 9, "holds the servo by its ears")

    # ---- pinion on the servo's horn. Tooth 0 of the wheel points at the servo at the design pose; the pinion shows it a gap.
    tp, _ = gear(Z1); th = math.pi + z.gdir                                                          # direction from pinion to wheel, world angle
    pin2 = (tp + disc(MOD * Z1 / 2 - 1.25 * MOD)).rotate(math.degrees(th) + 180 / Z1)
    hornT = SV @ np.eye(4)
    rec = bought(("rec2", .2), lambda: P.horn_recess(.2, "double", "mg90s")).translate((0, 0, z.horn)); HR = 8.0; hs = z.g0 + 1.3
    pinion = prism(disc(17.6), z.top + 1.2, z.g0 - .5, .4, .4) + ext(pin2, z.g0 - .6, z.g1, .0)
    pinion -= rec + cyl((0, 0, z.htop - .01), up, 3.1, 30) + union(cyl((k * HR, 0, 0), up, R.SCREWS["M2"]["clearance"] / 2, 40) + cyl((k * HR, 0, hs), up, R.head_recess_d("M2") / 2, 20) for k in (-1, 1))
    b.add("horn_lift", "bought", "pinion", put(bought(("horn2", "mg90s"), horn2).translate((0, 0, z.horn)), hornT), 10, [(0, -40, 0)], CREAMY, mass_g=.7, touches={"servo_lift": 12.0}, note="two-arm horn from the servo's bag")      # the spline bites into the hub
    b.printed("pinion", "pinion", put(pinion, hornT), 10, [(0, -50, 0)], DARKM, (0, -1, 0), touches={"inner_arm": 1e5})
    # ^ tooth against tooth: the sweep turns both joints freely, which gears cannot do. checks/c2_rig.py turns them together, in mesh.
    for k in (-1, 1): b.screw(f"scr_pinion_{(k + 1) // 2}", "pinion", "M2x6", tuple((SV @ (k * HR, 0, hs, 1))[:3]), (0, 1, 0), ("pinion", "horn_lift"), 11, "joins gear and horn")
    b.screw("scr_pinion_c", "pinion", "M2.5x6", tuple((SV @ (0, 0, z.htop, 1))[:3]), (0, 1, 0), ("horn_lift", "servo_lift"), 11, "horn centre screw (it is in the servo's bag)")

    # ---- inner arm: axle, wheel sector, the front bar and the drum's bar in one flat print
    w0, w1 = z.w0, z.w1; ga = z.gdir - math.radians(z.mid); span = z.half + math.radians(17); teeth, rr = gear(Z2, sector=(-span, span)); cw = z.cw_u * np.array([math.cos(z.cw_a), math.sin(z.cw_a)])
    fan = CS([np.vstack([[(0, 0)], [(rr * math.cos(t), rr * math.sin(t)) for t in np.linspace(-span - .03, span + .03, 40)]])])
    prof = disc(31) + (teeth + fan).rotate(math.degrees(ga)) + CS.hull_points(np.vstack([slot((0, 0), (0, 0), 24).to_polygons()[0], slot((z.lap1, 0), (z.lap1, 0), 15).to_polygons()[0]])) + CS.hull_points(np.vstack([slot((0, 0), (0, 0), 22).to_polygons()[0], disc(17, cw).to_polygons()[0]]))
    prof = prof.offset(-3, mf.JoinType.Round).offset(3, mf.JoinType.Round) + prof
    inner_arm = ext(prof, w0, w1) + cyl((0, 0, -z.yo + .8), up, 30, w0 + z.yo - .7, seg=96) + cyl((0, 0, -z.yi + 12.5), up, jr, -z.yo - (-z.yi + 12.5) + 1, seg=96)
    laps = [(z.lap0 + 6, 0), (z.lap0 + 24, 6), (z.lap0 + 42, 0)]; cws = [tuple(cw + 10 * np.array([math.cos(t), math.sin(t)])) for t in (math.radians(60), math.radians(180), math.radians(300))]
    inner_arm -= union(cyl((u, t, 0), up, CM3, 200) + cyl((u, t, w1 - 3), up, HM3, 20) for u, t in laps) + union(cyl((u, t, 0), up, CM3, 200) for u, t in cws)
    caps = [(12 * math.cos(t), 12 * math.sin(t)) for t in (math.radians(90), math.radians(210), math.radians(330))]
    jw = -z.yi + 12.5; inner_arm -= union(cyl((u, t, jw - 1), up, PM3, 11) for u, t in caps)
    b.printed("inner_arm", "arm", arm(inner_arm), 12, [(0, -70, 0)], s.color_arm, (0, 1, 0))
    cap = hull(cyl((0, 0, -z.yi + .8), up, 25.8, 5.6, seg=96), cyl((0, 0, jw - .02), up, 26.4 - (12.5 - 6.5) - .1, .01, seg=96))
    cap -= union(cyl((u, t, 0), up, CM3, 200) + cyl((u, t, 0), up, HM3, jw - 5.0) for u, t in caps)
    b.printed("arm_cap", "arm", arm(cap), 15, [(0, 60, 0)], s.color_accent, (0, -1, 0))
    for k, (u, t) in enumerate(caps): b.screw(f"scr_cap_{k}", "arm", "M3x12", aw(u, t, jw - 5.0), (0, -1, 0), ("arm_cap", "inner_arm"), 15, "keeps the arm in the post")

    # ---- gear cover: a round shield that hides the teeth and keeps fingers out. It hangs on two posts beside the small gear.
    pv, pn = np.array([0, z.zp]), np.array([z.sx, z.sz]); arcp = lambda q, a0, a1: [pv + q * np.array([math.cos(t), math.sin(t)]) for t in np.linspace(a0, a1, 40)]; sw = span + z.half + .06; f0, f1 = w1 + 1.0, w1 + 3.6
    crest = CS([np.array(arcp(ro := MOD * Z2 / 2 + MOD + 1.5, z.gdir - sw, z.gdir + sw) + arcp(27, z.gdir + sw, z.gdir - sw))]); face = crest + disc(21.5, pn) + union2(CS.hull_points(np.vstack([disc(5.2, q).to_polygons()[0], disc(12, pn).to_polygons()[0]])) for q in gc)
    face = face.offset(3, mf.JoinType.Round).offset(-6, mf.JoinType.Round).offset(3, mf.JoinType.Round); cover = ext(face, f0, f1) ^ (ext(face, 0, f1 - .9) + ext(face.offset(-.7, mf.JoinType.Round), 0, f1))
    fence = (disc(21.5, pn) - disc(19.3, pn)) - disc(ro + .8, pv) - CS.square((200, 60)).translate((-100, z.deck - 60 + .3)); cover += ext(fence, -z.yo + .2, f0 + .1) + union(cyl((x, y, -z.yo), up, 3.7, f0 + .1 + z.yo) for x, y in gc)
    cover -= union(cyl((x, y, 0), up, CM3, 200) + cyl((x, y, f1 - 1.8), up, HM3, 20) for x, y in gc)
    b.printed("gear_cover", "base", put(cover, XZ), 15, [(0, -50, 0)], s.color_shell, (0, 1, 0))
    for k, (x, y) in enumerate(gc): b.screw(f"scr_cover_{k}", "base", "M3x20", (x, -(f1 - 1.8), y), (0, 1, 0), ("gear_cover", "post"), 15, "holds the gear cover")

    # ---- balance drum, filled with steel shot
    cw_ = z.cw_r; cup = ext(disc(cw_, cw), w1, w1 + z.cw_h - 3, 0) ^ (ext(disc(cw_, cw), w1 + 1.2, w1 + 90) + ext(disc(cw_ - .6, cw), w1 + .5, w1 + 9) + ext(disc(cw_ - 1.2, cw), w1, w1 + 9))
    lids = [tuple(cw + (cw_ - 8) * np.array([math.cos(t), math.sin(t)])) for t in (math.radians(0), math.radians(120), math.radians(240))]
    cup -= ext(disc(cw_ - 2.2, cw), w1 + 8.2, w1 + 90) - union(cyl((u, t, 0), up, 4.4, 300) for u, t in lids); cup = cup + (ext(disc(cw_, cw), w1 + 9, w1 + z.cw_h - 3) ^ union(cyl((u, t, w1 + 5), up, 4.4, z.cw_h - 8) for u, t in lids))
    cup -= union(cyl((u, t, w1 - 1), up, PM3, 8.4) for u, t in cws) + union(cyl((u, t, w1 + z.cw_h - 3 - 8.5), up, PM3, 20) for u, t in lids)
    b.printed("drum", "arm", arm(cup), 12, [(0, -60, 0)], s.color_accent, (0, -1, 0))
    for k, (u, t) in enumerate(cws): b.screw(f"scr_drum_{k}", "arm", "M3x12", aw(u, t, w0), (0, -1, 0), ("inner_arm", "drum"), 12, "holds the drum")
    dl = ext(disc(cw_, cw), w1 + z.cw_h - 3, w1 + z.cw_h) ^ union(ext(disc(cw_ - 1.6 * k / 5, cw), 0, w1 + z.cw_h - 1.6 + 1.6 * (1 - math.cos(math.pi / 2 * k / 5)) + (.32 if k == 5 else 0)) for k in range(6)); dl -= union(cyl((u, t, 0), up, CM3, 300) for u, t in lids)
    b.printed("drum_lid", "arm", arm(dl), 13, [(0, -60, 0)], s.color_accent, (0, 1, 0))
    for k, (u, t) in enumerate(lids): b.screw(f"scr_drumlid_{k}", "arm", "M3x10", aw(u, t, w1 + z.cw_h), (0, 1, 0), ("drum_lid", "drum"), 13, "closes the drum")
    shot_g = shot_needed(s, z); vol = shot_g / 4.75 * 1000; fw0 = w1 + 8.25; area = math.pi * (cw_ - 2.4) ** 2 - 3 * 61; fh = vol / area
    b.add("shot", "bought", "arm", arm(ext(disc(cw_ - 2.4, cw), fw0, fw0 + fh) - union(cyl((u, t, 0), up, 4.6, 300) for u, t in lids)), 13, [(0, -30, 0)], "#a8673c", mass_g=shot_g, look="metal", part="steel_shot", note=f"about {round(shot_g, -1):.0f} g balances a {s.phone_g:.0f} g phone")

    # ---- outer arm and phone cradle
    o1 = w0 - .3; o0 = o1 - 8; oprof = CS.hull_points(np.vstack([slot((z.lap0, 0), (z.lap0, 0), 15).to_polygons()[0], slot((z.end - 15, 6), (z.end - 15, 6), 14).to_polygons()[0]])); crs = [(z.end - 34, 4), (z.end - 14, 10)]
    o1b = w0; outer = ext(oprof, o0, o1b) - union(cyl((u, t, w0 - 9.0), up, PM3, 20) for u, t in laps) - union(cyl((u, t, 0), up, CM3, 200) + cyl((u, t, o1b - 2.6), up, HM3, 20) for u, t in crs)
    b.printed("outer_arm", "arm", arm(outer), 16, [(0, 60, 0)], s.color_arm, (0, 1, 0))
    for k, (u, t) in enumerate(laps): b.screw(f"scr_lap_{k}", "arm", "M3x12", aw(u, t, w1 - 3), (0, 1, 0), ("inner_arm", "outer_arm"), 16, "joins the two halves of the arm")
    U = s.lens_r; c0, c1 = z.cradle_w[0], o0; tl = -18.0; bp0, bp1 = U - 6.0, U - .6                  # back plate: the phone leans on it
    web = CS.hull_points(np.vstack([slot((z.end - 34, 4), (z.end - 34, 4), 9).to_polygons()[0], [(bp1, tl - 5), (bp1, 46), (bp0 - 8, 46), (bp0 - 8, tl - 5)]]))
    cradle = ext(web, c1 - 8, c1) + box(bp0, bp1, tl - 5, 46, c0, c1 - .01) + box(bp0, U + 17.5, tl - 4, tl, c0, c1 - .01) + box(U + 14.6, U + 17.5, tl - 4, tl + 3.5, c0, c1 - .01)
    jy = [c0 + 14, c0 + 44]; cradle -= union(cyl((u, t, c1 - 8.6), up, PM3, 9.5) for u, t in crs)
    nut = ext(CS.circle(5.85 / math.sqrt(3), 6), 0, 9)
    for w in jy: cradle -= put(cyl((0, 0, -20), up, CM3, 60) + nut, frame((bp1 - 2.5, 30, w), (0, 0, 1), (1, 0, 0)))
    b.printed("cradle", "arm", arm(cradle), 17, [tuple(np.array([0, 60, 0.]))], DARKM, (0, 1, 0))
    for k, (u, t) in enumerate(crs): b.screw(f"scr_cradle_{k}", "arm", "M3x12", aw(u, t, o1b - 2.6), (0, 1, 0), ("outer_arm", "cradle"), 17, "holds the phone cradle")
    pw = 72.0; j = tl + pw + .4                                                                          # jaw drawn for a 72 mm phone
    jaw = box(bp0 - 5.2, bp0 - .2, 12, j + 4, c0 + 3, c0 + 55) + box(bp0 - 5.2, U + 17.5, j, j + 4, c0 + 3, c0 + 55) + box(U + 14.6, U + 17.5, j - 3.5, j + 4, c0 + 3, c0 + 55)
    for w in jy: jaw -= put(hull(cyl((0, 0, -30), up, CM3, 60), cyl((0, 21, -30), up, CM3, 60)), frame((bp0, 37.5, w), (0, 0, 1), (1, 0, 0)))
    b.printed("jaw", "arm", arm(jaw), 18, [tuple(40 * et)], s.color_accent, (0, 1, 0))
    for k, w in enumerate(jy):
        b.add(f"nut_{k}", "bought", "arm", arm(put(ext(CS.circle(5.5 / math.sqrt(3), 6), 0, 2.4) - cyl((0, 0, -1), up, 1.45, 9), frame((bp1 - 2.45, 30, w), (0, 0, 1), (1, 0, 0)))), 18 - 1, [tuple(40 * er)], STEEL, part="nut_m3", look="metal", note="lets the phone jaw be clamped")
        b.screw(f"scr_jaw_{k}", "arm", "M3x10", aw(bp0 - 5.2, 30, w), tuple(er), ("jaw", f"nut_{k}"), 18, "clamps the jaw at your phone's width")
    ph = put(prism(rrect(pw, 150, 10), 0, 8.5, 1, 1), frame((U, tl + pw / 2 + .1, 58), (0, 1, 0), (1, 0, 0))); lens = cyl((U - .0, 0, 0), (1, 0, 0), 6, .2)
    ph = ph - cyl((U - 1, 0, 0), (1, 0, 0), 7, 1.6); scr_ = put(prism(rrect(pw - 5, 145, 8), 8.4, 8.6), frame((U, tl + pw / 2 + .1, 58), (0, 1, 0), (1, 0, 0)))
    b.add("phone", "bought", "arm", arm(ph), 19, [(0, 170, 0)], "#2b2d33", mass_g=s.phone_g, look="glass", note="your own phone, 65 to 85 mm wide", visual=[(tm(arm(ph)), "#2b2d33", "metal"), (tm(arm(scr_)), "#7fa8d8", "screenlit"), (tm(arm(cyl((U + .8, 0, 0), (1, 0, 0), 5.5, .6))), "#0a0b0d", "glass")])
    swb = box(-10.5, 10.5, -7.5, 7.5, 0, 2) + box(-9.4, 9.4, -6.4, 6.4, -16, 0) + box(-7, -6, -2.5, 2.5, -24, -16) + box(6, 7, -2.5, 2.5, -24, -16)
    b.add("switch", "bought", "base", put(swb, TS), 4, [tuple(30 * TS[:3, 2])], "#1b1d22", part="switch_wired", note="the main switch, its two wires already on",
          visual=[(tm(put(swb, TS)), "#1b1d22", "plastic"), (tm(put(hull(box(-8, 8, -5.5, 5.5, 1.9, 2.1), box(4, 8, -5.5, 5.5, 2, 4)), TS)), s.color_accent, "plastic")])
    for k, x in (("1", -6.5), ("2", 6.5)): z.pads[f"switch.{k}"] = ("base", tuple(float(v) for v in (TS @ (x, 0, -24, 1))[:3]), tuple(float(v) for v in -TS[:3, 2]))
    e = d["off"] - d["L"] - .6
    for k, t in enumerate(("GND", "V+", "PWM")): z.pads[f"servo_lift.{t}"] = ("base", tuple(float(v) for v in (SV @ (e, 1.2 * (k - 1), 3.5 - d["below"], 1))[:3]), tuple(float(v) for v in -SV[:3, 0]))
    return describe(s, z, b, A)


PINS = dict(turn_1=1, turn_2=2, turn_3=13, turn_4=10, sda=11, scl=12)      # GPIO3 is a strapping pin: left free. 4 to 9 lie under the bar
JACK = 20.0      # degrees from the middle of the back to the power socket


def horn2():
    from build123d import Pos, Cylinder
    h = P.horn("double", "mg90s")
    for x in (-13.5, -8, 8, 13.5): h -= Pos(x, 0, 0) * Cylinder(.75, 20)
    return h


def rotz(a): T = np.eye(4); c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); T[:2, :2] = [[c, -s], [s, c]]; return T
def put_at(a, r): T = rotz(a); T[:3, 3] = T[:3, 0] * r; return T


def shot_needed(s, z):
    """Grams of shot: the arm balances a little below the middle height, so the servo's load changes sign near the top."""
    phone = s.phone_g * (s.lens_r + 4) + 62 * (s.lens_r - 12) + 52 * 200 + 40 * 60; return round(phone * .70 / z.cw_u / math.cos(math.radians(10)) - 75, 0)


# ---------------------------------------------------------------- where the camera is: the ONE source for capture, firmware and app
def camera_poses(m, heights=None, per=None, error=lambda: (0.0, 0.0)):
    """[(q, camera 4x4, plate 4x4)] in world mm, all from Machine.fk. Every second ring is turned by half a step."""
    s = m.meta["rig"]; heights, per = heights or s["heights"], per or s["photos"]; out = []; C = np.array(m.meta["camera"]["design"]); Pl = np.array(m.meta["camera"]["plate"])
    for h, el in enumerate(np.linspace(s["low"], s["high"], heights) if heights > 1 else [(s["low"] + s["high"]) / 2]):
        for k in range(per):
            e = error(); a = math.radians(el - s["mid"] + e[1]); t = 2 * math.pi * (k + .5 * (h % 2)) / per + math.radians(e[0])
            q = dict(turn=(t + math.pi) % (2 * math.pi) - math.pi, arm=a, pinion=RATIO * a); T = m.fk(q); out.append((q, T["arm"] @ C, T["plate"] @ Pl))
    return out


def arm_load(m, q):
    """Torque in N.m about the arm's axis from the weight of everything on it; positive = the phone side sinks."""
    j = next(x for x in m.joints if x.name == "arm"); T = m.fk(dict(arm=q))["arm"]; t = 0.0
    for i in m.items:
        if i.link == "arm": c = T @ np.r_[m.mesh(i).center_mass, 1]; t += m.mass(i) * 1e-3 * 9.81 * (c[0] - j.origin[0]) * 1e-3
    return t


def describe(s, z, b, A):
    R3 = np.eye(4); R3[:3, 0], R3[:3, 1], R3[:3, 2] = (0, 1, 0), A[:3, 1], A[:3, 0]; R3[:3, 3] = A[:3, 3] + A[:3, 0] * s.lens_r; Pl = np.eye(4); Pl[2, 3] = z.plate + .15
    m = Machine(name=s.name, title=s.title, blurb=s.blurb, root="base", items=b.items)
    m.joints = [Joint("turn", "base", "plate", (0, 0, z.plate0), (0, 0, 1), -math.pi, math.pi, servo="motor", part="stepper_28byj48", pin=""),
                Joint("arm", "base", "arm", (0, 0, z.zp), (0, -1, 0), -z.half, z.half, servo="servo_lift", part="mg90s", sign=1, pin=""),
                Joint("pinion", "base", "pinion", (z.sx, z.ye, z.sz), (0, 1, 0), -RATIO * z.half, RATIO * z.half)]
    m.poses = {"low": dict(turn=0, arm=-z.half, pinion=-RATIO * z.half), "middle": {}, "high": dict(turn=0, arm=z.half, pinion=RATIO * z.half)}
    sub = {i.name for i in b.items if i.link == "arm"}
    m.meta = dict(accent=s.color_accent, fixed_base=True, walks=False, rig=dict(low=s.low, high=s.high, mid=z.mid, heights=s.heights, photos=s.photos, lens_r=s.lens_r),
                  camera=dict(link="arm", design=R3.tolist(), plate=Pl.tolist(), focus_mm=s.lens_r - 30), gears=dict(driver="pinion", driven="arm", ratio=RATIO, teeth=(Z1, Z2), module=MOD),
                  held_by={**{f"foot_{k}": "its own glue" for k in range(6)}, "esp32": "rails, a stop and the clamp bar", "stepper": "a snug frame and foam tape", "jack": "a frame on the lid and a cable tie", "switch": "its own spring clips", "plate": "its weight, on the motor's flat shaft",
                           **{f"{a}_{k}": "the plate above it" for k in range(3) for a in ("roller", "axle")}, "phone": "lip, jaw and its own weight", "shot": "the closed drum", "motor_shaft": "it is part of the motor"},
                  subassemblies=dict(electronics=dict(items=["lid", "esp32", "driver", "stepper", "jack", "board_clamp"], step="wire", insert=[(0, 0, -60)]),
                                     arm=dict(items=["inner_arm", "drum", "drum_lid", "shot", *(f"scr_drum_{k}" for k in range(3)), *(f"scr_drumlid_{k}" for k in range(3))], step="arm", insert=[(0, -70, 0)])),
                  remove={}, tools=["A 2.5 mm hex key: 33 of the 44 screws need it", "Phillips screwdrivers PH0, PH1", "A small flat screwdriver, tweezers, tape and a pen", "Fine sandpaper: print one roller axle, the arm cap and the post first, try the fit, and sand until the parts turn freely, before you print the rest", "Kitchen scale for the steel shot", "Two desk lamps, each with a sheet of baking paper over the shade", "Printer for the marker sheet (machines/rig/mat_to_print.pdf, at 100%) and a ruler to check it"],
                  firmware=False, warnings=[turntable_guide.UNTRIED, "Use a 5 V supply only. A 9 V or 12 V one fits the same socket and destroys the motors and the boards.", "Never have the power supply and the computer's USB cable connected at the same time.", "Pull the supply out of the wall before you touch any wire.", "Fill the drum before the phone goes in: with an empty drum and a phone in the cradle the arm drops and the rig stands much less firmly. Hold the base with one hand when you take the phone out.", "Keep fingers out of the gear at the side while it runs."],
                  after=[(a, b.replace("SHOT_TABLE", " ".join(f"Phone {g} g: {round(shot_needed(replace(s, phone_g=g), z), -1):.0f} g of shot." for g in (170, 200, 240, 280)))) for a, b in turntable_guide.AFTER])
    far = dict(inner_arm=(0, -70, 40), drum=(-80, -70, 20), shot=(-80, -115, 20), drum_lid=(-80, -165, 20), gear_cover=(0, -170, -10), pinion=(0, -120, -20), horn_lift=(0, -85, -20), servo_lift=(0, -50, -20), arm_cap=(0, 10, 130), outer_arm=(75, -70, 95),
               cradle=(140, -70, 145), nut_0=(140, -30, 145), nut_1=(140, -110, 145), jaw=(100, -70, 225), phone=(150, 60, 175))      # pulled apart, the arm leaves along its own line instead of landing before the plate
    for i in m.items:
        if i.name in far: i.explode = far[i.name]
        elif isinstance(i, Screw) and i.joins and i.joins[0] in far: i.explode = tuple(float(a - 18 * b) for a, b in zip(far[i.joins[0]], i.axis))
    m.meta |= dict(front="The arm's post stands at the flat side of the base; the power plug goes in at the back.")
    v = lambda a, *p: [(a, tuple(map(float, q))) for q in p]
    Q = z.pads; W = []; add = lambda *a, **k: W.append(boards.cable(Q, *a, **k)); J = ("jumper", "jumper"); B = lambda *q: ("base", tuple(map(float, q))); G = lambda k: f"esp32.GPIO{PINS[k]}"
    add("lift servo lead", [(c, f"servo_lift.{t}", f"driver.{t} 0", 26) for c, t in (("brown", "GND"), ("red", "V+"), ("orange", "PWM"))], [B(5, z.yi - 5.5, z.deck + 3), B(5, z.yi - 5.5, 34)], 250, 2.0, ("built in", "servo plug"), 16)
    add("plate motor lead", [(c, f"motor.M{k + 1}", f"stepper.M{k + 1}", 28) for k, c in enumerate(("blue", "pink", "yellow", "orange", "red"))], [], 200, 2.6, ("built in", "motor plug"), 8)
    add("switch wire 1", [("red", "switch.1", "jack.+", 18)], [B(60, -30, 14), B(-20, -28, 14)], 250, 2.3, ("built in", "bare end, 6 mm"), 4); add("switch wire 2", [("red", "switch.2", "driver.V+ screw", 18)], [], 150, 2.3, ("built in", "bare end, 6 mm"), 4)
    add("power, black", [("black", "jack.-", "driver.GND screw", 18)], [], 150, 2.3, ("bare end, 6 mm", "bare end, 6 mm"), 4)
    add("servo board to brain", [("black", "driver.GND left", "esp32.GND", 28), ("red", "driver.V+ left", "esp32.5V", 28), ("orange", "driver.VCC left", "esp32.3V3", 28)], [], 200, 3.0, J, 15)
    add("data to servo board", [("blue", G("sda"), "driver.SDA left", 28), ("green", G("scl"), "driver.SCL left", 28)], [], 200, 2.4, J, 15)
    add("motor driver power", [("black", "driver.GND right", "stepper.-", 28), ("red", "driver.V+ right", "stepper.+", 28)], [B(38, -20, 20), B(20, 40, 20)], 200, 2.4, J, 15)
    add("motor driver signals", [(c, G(f"turn_{k}"), f"stepper.IN{k}", 28) for k, c in ((1, "yellow"), (2, "white"), (3, "purple"), (4, "gray"))], [], 200, 3.0, J, 15)
    m.wires = W; m.nets = [("psu.+", "jack.+", "the supply's own plug"), ("psu.-", "jack.-", "the supply's own plug")] + [(c["a"], c["b"], f'{c["color"]} {c["awg"]}AWG') for w in W for c in w.cores]
    m.pins = dict(PINS) | {"arm": "socket 0"}; m.joints[1].pin = "socket 0"
    m.meta |= dict(plug_in=True, no_solder="Nothing in this machine is soldered. Every wire plugs in or is held by a screw.", pads={k: [l, [round(float(x), 2) for x in p], [round(float(x), 3) for x in v]] for k, (l, p, v) in Q.items()}, say=turntable_guide.words(m, Q))
    m.steps = turntable_guide.steps(m)
    m.joints[0].pin = ",".join(f"GPIO{PINS[f'turn_{k}']}" for k in (1, 2, 3, 4))
    m.supply = dict(v_bus=5.0, buck="psu_5v4a", battery="psu_5v4a", v_batt_low=5.0, efficiency=1.0)      # a wall supply is converter and battery in one
    m.extra_parts = [("steel_shot", 1, "second bottle: one holds 508 g, a phone over 200 g needs more"), ("psu_5v4a", 1, "the power supply"), ("jumper_ff_20", sum(len(w.cores) for w in W if w.ends[0] == "jumper"), "all thin wires; they push on"), ("wire_18awg", 1, "15 cm of the black one"), ("zip_ties", 1, "holds the power socket"),
                     ("foam_tape", 1, "holds the motor driver"), ("usb_c_cable", 1, "loads the program"), ("multimeter", 1, "the tests in the guide"), ("wire_stripper", 1, "bares the ends of the thick wires")]
    return m


def repair(spec, report):
    """Findings in, one better spec out; None when nothing here can help. Same contract as the walker family: called again until the report is clean."""
    fit = report.get("fit") or {}; md = RigSpec.__dataclass_fields__; ch = {}
    n = {x for k in ("static", "sweep") for f in fit.get(k, []) for x in (f["a"], f["b"])} | {x for f in fit.get("order", []) for x in (f["item"], *f.get("hits", {}))}
    def toward(f, by):                                                              # a step, never past the range that is known to work
        lo, hi = md[f].metadata["lo"], md[f].metadata["hi"]; v = getattr(spec, f); w = max(v + by, lo) if by < 0 else min(v + by, hi)
        if (w - v) * by > 0: ch[f] = type(v)(w)
    if n & {"drum", "drum_lid", "shot", "gear_cover"}: toward("high", -4)                 # the drum swings lowest when the phone is highest
    if n & {"cradle", "phone", "outer_arm", "jaw"}: toward("low", 3); toward("high", -4)
    if "cove" in n: toward("cove_h", -12)
    if not ch and n & {"inner_arm", "pinion"}: toward("high", -4); toward("low", 3)
    if (report.get("power") or {}).get("ok_load") is False: toward("phone_g", -20)         # the same machine, promised for a lighter phone
    return replace(spec, **ch) if ch else None
