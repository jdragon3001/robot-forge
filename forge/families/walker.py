"""Family 'walker': a four-legged robot with hip-yaw + knee legs, a dome or rounded shell, a face and an optional nodding neck.

One WalkerSpec -> one Machine. Mechanics (tray, servo pockets, leg links, horn joints, deck, battery bay) never look at the
skin; the skin (shell, crown, head, ears, tail) only hangs on fixed interfaces: the rim at z = Z.rim, two shell bosses,
the crown opening, the flat back of the head and the battery door.

Frames: x forward, y left, z up, mm; the design pose is the standing pose. Leg-local frame: X = u (outward along the leg),
Y = h (the way the knee servo's shaft points: forward on front legs, backward on rear legs), Z = up.
"""
from __future__ import annotations
import math, re
from dataclasses import dataclass, field, replace
from types import SimpleNamespace as NS
import numpy as np
from ..assembly import Machine, Item, Screw, Joint, Wire, Step, Foot, ROOT, part
from .. import partslib as P, rules as R
from .solid import (box, cyl, ball, rrect, supere, loft, prism, hull, union, mirror_y, put, frame, tm, bought, CS, mf, slab)


def F(default, help, lo=None, hi=None, choices=None, **k):
    md = dict(help=help, **k)
    if choices: md["choices"] = choices
    elif lo is not None: md.update(lo=lo, hi=hi)
    return field(default=default, metadata=md)


SKINS = ["tortoise", "cat", "dog", "bear", "frog", "robot"]


@dataclass
class WalkerSpec:
    name: str = F("walker", "machine folder name", hidden=True)
    title: str = F("Walker", "the robot's title", hidden=True)
    blurb: str = F("A small walking robot.", "one plain sentence", hidden=True)
    # mechanics
    body_l: float = F(66.0, "distance between front and rear hip axes in mm; longer looks more like a dog", 66, 84)
    body_w: float = F(60.0, "distance between left and right hip axes in mm", 60, 74)
    upper: float = F(27.0, "upper leg: hip axis to knee axis in mm", 27, 33)
    lower: float = F(38.0, "lower leg: height of the knee axis above the floor in mm; taller lifts the belly", 36, 48)
    foot_d: float = F(23.0, "width of the round foot in mm; bigger looks heavier and cuter", 20, 26)
    splay: float = F(6.0, "how far the foot stands outside the knee in mm", 3, 9)
    leg_angle: float = F(57.0, "direction of the legs at rest, degrees from straight ahead", 55, 60)
    neck: bool = F(True, "a ninth servo that nods the head; without it the head is fixed")
    # skin
    skin: str = F("tortoise", "which animal it looks like; every one has passed the full fit check (checks/c2_looks.py)", choices=SKINS)
    mouth: str = F("auto", "nose and mouth cut into the chin; auto follows the animal", choices=["auto", "beak", "smile", "cat", "dog", "bear", "frog", "robot"])
    ears: str = F("auto", "ears; auto follows the animal", choices=["auto", "none", "pointy", "round", "floppy", "eyebumps"])
    tail: str = F("auto", "tail; auto follows the animal", choices=["auto", "none", "stub", "long", "ball"])
    shell_h: float = F(41.0, "height of the back shell in mm; tall is a dome, low is sleek", 33, 50)
    shell_round: float = F(2.5, "shell outline: 2 is an oval, 4 is nearly a rectangle", 2.5, 4.0)
    head_w: float = F(48.0, "head width in mm", 48, 56)
    head_h: float = F(46.0, "head height in mm", 46, 52)
    face: str = F("sleepy", "eyes on the screen", choices=["sleepy", "round", "happy", "sharp"])
    color_skin: str = F("#efc66b", "colour of head and legs, #rrggbb")
    color_shell: str = F("#4f9488", "colour of the back shell, #rrggbb")
    color_crown: str = F("#f6ecd6", "colour of the lid on top of the shell, #rrggbb")
    color_accent: str = F("#ff6f4d", "colour of the tail and the switch, #rrggbb")
    color_tray: str = F("#f6ecd6", "colour of the belly tray and deck, #rrggbb")
    # bought parts
    servo: str = F("mg90s", "servo part id", hidden=True)
    buck_legs: str = F("bec_8a", "5 V converter for the eight leg servos", hidden=True)
    buck_head: str = F("buck_mini", "small 5 V converter for the brain, screen, sensor and neck", hidden=True)
    battery: str = F("battery_2s", "battery part id", hidden=True)
    board: str = F("esp32_s3_zero", "controller part id", hidden=True)
    clear: float = F(0.0, "extra servo pocket clearance per side from the fit gauge, mm", hidden=True)


EARS = dict(tortoise="none", cat="pointy", dog="floppy", bear="round", frog="eyebumps", robot="none")
TAILS = dict(tortoise="stub", cat="long", dog="long", bear="ball", frog="none", robot="none")
HEADQ = dict(tortoise=2.8, cat=2.8, dog=3.0, bear=2.5, frog=2.7, robot=4.6)      # head outline: 2 = oval, 5 = boxy
# what an animal changes when the wish leaves a field alone: everything but the tortoise is longer, lower and all one colour
LOOKS = dict(cat=dict(body_l=84.0, lower=42.0, shell_h=33.0, shell_round=2.8, head_w=50.0, color_skin="#e8934c", color_shell="#e8934c", color_crown="#c8692c", color_tray="#fbeeda"),
             dog=dict(body_l=84.0, lower=44.0, shell_h=33.0, shell_round=3.0, head_w=48.0, head_h=48.0, color_skin="#d9ab74", color_shell="#d9ab74", color_crown="#8a5a38", color_tray="#fbeeda"),
             bear=dict(body_l=78.0, lower=40.0, shell_h=38.0, shell_round=2.6, head_w=52.0, head_h=48.0, color_skin="#94694a", color_shell="#94694a", color_crown="#94694a", color_tray="#e9d2ae"),
             frog=dict(body_l=76.0, lower=36.0, shell_h=33.0, shell_round=2.5, head_w=56.0, color_skin="#86b84e", color_shell="#86b84e", color_crown="#5f9438", color_tray="#f3f0c8"),
             robot=dict(body_l=80.0, lower=42.0, shell_h=33.0, shell_round=4.0, head_w=52.0, color_skin="#dfe3e8", color_shell="#dfe3e8", color_crown="#ff6f4d", color_tray="#3d434c"))


def dressed(s: WalkerSpec):
    """The spec with the animal's own proportions and colours wherever the wish left the default."""
    f = WalkerSpec.__dataclass_fields__
    return replace(s, **{k: v for k, v in LOOKS.get(s.skin, {}).items() if getattr(s, k) == f[k].default})
DARK, STEEL, BRASS, PCB, CREAMY = "#1b1d22", "#c8ccd2", "#d8b25a", "#1e6b4c", "#f2efe6"
G = .3            # design gap between parts that do not move
WALL = R.STRUCT_WALL
PILOT = R.SCREWS["M2"]["pilot"] / 2
CLR = R.SCREWS["M2"]["clearance"] / 2


def have(pid): return pid if (ROOT / "parts" / f"{pid}.yaml").exists() else None


def grams(pid, default):
    try: v = part(pid).get("mass_g")
    except FileNotFoundError: v = None
    return float(default if v is None else v)


def layout(s: WalkerSpec):
    """Every height and distance that two parts share, in one place."""
    d, h = P.servo_dims(s.servo), P.horn_dims(s.servo); D = P.D
    z = NS(top=P.servo_top(s.servo), pc=R.GAP["snug"] + R.PROCESS_ERR["pocket"] + s.clear)
    z.horn = z.top + max(.5, d["spline_h"] - h["engage"])      # horn underside above the ear plane, seated on the spline
    z.htop = z.horn + h["hub_h"]; z.arm = z.htop - h["rise"] - h["arm_t"]
    z.pl0 = z.top + 2.1; z.pl1 = z.arm + h["arm_t"] + 3.5                  # printed plate over the horn
    z.web = WALL                                               # plastic of the plate under the middle screw's head: it clamps the leg to the metal shaft
    z.off = d["L"] / 2 - d["off"]                              # shaft axis to case centre
    z.deep = d["below"] + .6                                 # pocket depth under the ears
    z.halfL = d["hole"] / 2 + 3.2                              # half length of a servo block
    z.halfW = d["W"] / 2 + z.pc + 2.1                          # half width of a servo block
    z.hx, z.hy = s.body_l / 2, s.body_w / 2
    z.knee = s.lower; z.ear = z.knee + z.off + z.halfL - z.pl1 # hump top flush with the hip plate
    z.floor0 = z.ear - z.deep - 2.4; z.floor = z.floor0 + 2.4
    z.rim = z.ear + z.pl1 + 2.8                                # underside of deck and shell, above the horn screw heads
    z.deck = z.rim + 2.4
    z.rx, z.ry = z.hx + 29, z.hy + 25                          # shell outline
    z.wall = z.ear + 7.5                                       # top of the tray wall
    z.R = min(17.0, s.upper - z.halfW - 2.4)                   # tray corner radius: the legs swing round it, 0.7 mm clear
    z.nx, z.ny = z.hx + 7, -(z.pl0 + z.pl1) / 2                # neck axis x; servo set back so that the arm is central
    z.nz = z.deck + .3 + d["W"] / 2
    lift = .35 * (s.head_w - 48) + .4 * (s.upper - 27) + (1.5 if s.skin == "robot" else 0)      # a wide head stays above the swinging front legs
    z.hz = z.nz + 2 + (s.head_h - 42) / 2 * 1.0 + lift         # head centre height
    z.hb = z.rx + 12.5                                           # flat joint at the back of the head
    z.hf = z.hb + 26                                           # face plane
    z.bat = NS(l=D(s.battery, "l", 61), w=D(s.battery, "w", 16), h=D(s.battery, "h", 15))
    z.bay = NS(l=D(s.battery, "bay_l", 66), w=D(s.battery, "bay_w", 18), h=D(s.battery, "bay_h", 17))       # packs vary: the bay is bigger
    z.bk = [NS(pid=p, l=D(p, "l", l), w=D(p, "w", w), h=D(p, "h", h), play=y) for p, l, w, h, y in ((s.buck_legs, 48, 22, 7, 0), (s.buck_head, 16, 13.2, 5, 3))]
    z.bkh = max(k.h + k.play for k in z.bk)                                                                # the small one's height is a guess: 3 mm spare
    z.padh = D("silicone_foot", "h", 4.0) - 1.6; z.padr = D("silicone_foot", "d", 8.0) / 2
    return z


# ---------------------------------------------------------------- bought parts as meshes
def m_servo(pid):
    """partslib's servo plus the threaded hole for the centre screw in the end of its spline."""
    k = P.servo_top(pid) + P.servo_dims(pid)["spline_h"]
    return bought(("servo", pid), lambda: P.servo(pid)) - cyl((0, 0, k - 5.5), (0, 0, 1), 1.0, 9)
def m_horn(pid):
    def mk():
        from build123d import Pos, Cylinder
        h = P.horn("single", pid)
        for r in HORN_R: h -= Pos(r, 0, 0) * Cylinder(.75, 20)      # the small holes the arm is moulded with
        return h
    return bought(("horn1", pid), mk)
def m_screw(size): return bought(("screw", size), lambda: P.screw(size))


HORN_R = (8.0, 13.5)      # the two arm holes used
BENCH = 1                 # guide steps before the first part goes on, beyond the gauge: the servo hub is soldered first


def servo_visual(pid, T):
    d = P.servo_dims(pid); cx = d["off"] - d["L"] / 2; s = m_servo(pid); top = P.servo_top(pid)
    spl = cyl((0, 0, top), (0, 0, 1), d["spline_d"] / 2 + .05, d["spline_h"] + 1)
    seam = box(cx - 20, cx + 20, -9, 9, -.0, d["ear_t"]); w = d["W"] / 2
    lab = union(box(cx - 9, cx + 9, y0, y1, -d["below"] + 3.5, -3.5) for y0, y1 in ((-w - .06, -w + .1), (w - .1, w + .06)))
    bar = union(box(cx - 9, cx + 9, y0, y1, -d["below"] + 5.5, -d["below"] + 8) for y0, y1 in ((-w - .1, -w + .1), (w - .1, w + .1)))
    lead = union(box(cx - d["L"] / 2 - 2.2, cx - d["L"] / 2 + .1, y - .55, y + .55, -d["below"] + 2, -d["below"] + 3.1) for y in (0,))
    return [(tm(put(a, T)), c, l) for a, c, l in ((s - spl, "#23262d", "plastic"), (s ^ spl, BRASS, "metal"), (lab, "#2b57a8", "plastic"),
                                                 (bar, "#e9e6dc", "plastic"), (lead, "#c9541f", "rubber"))]


class Build:
    """Collects items; shapes arrive as manifolds in the world frame."""
    def __init__(b): b.items = []
    def add(b, name, kind, link, s, step, insert, color, **k):
        v = k.pop("visual", None)
        b.items.append(Item(name, kind, link, tm(s), color=color, step=step + BENCH, insert=insert, visual=v, **k)); return s
    material = "PLA"
    def printed(b, name, link, s, step, insert, color, up, **k): return b.add(name, "printed", link, s, step, insert, color, print_up=tuple(map(float, up)), **({"material": b.material} | k))
    def screw(b, name, link, size, head, axis, joins, step, note="", bought=False):
        a = np.asarray(axis, float); a /= np.linalg.norm(a)
        x = (1, 0, 0) if abs(a[0]) < .9 else (0, 1, 0); x = np.cross(x, a)
        g = {"M2x6": .16, "M2x8": .2, "M2x10": .24, "M2.5x6": .3}[size]
        pid = None if size == "M2.5x6" and not bought else have("screw_" + size.lower().replace(".", ""))      # a centre screw that holds only the horn comes in the servo bag
        b.items.append(Screw(name, "screw", link, tm(put(m_screw(size), frame(head, x, -a))), color=STEEL, look="metal", mass_g=g, part=pid, step=step + BENCH, size=size,
                             head=tuple(map(float, head)), axis=tuple(map(float, a)), joins=tuple(joins), insert=[tuple(-a * 45)], note=note))


# ---------------------------------------------------------------- shared mechanical features (servo-local frame)
def joint_cut(s, z, pid):
    """What a horn joint removes from the plate above it: hub, arm, centre-screw shaft, two screw holes. With z.web the middle screw's head sits
    on that much plastic, so it holds the plate itself and not only the horn."""
    c = .25                                   # play for the many horns sold; the three screws clamp it
    rec = bought(("rec1", pid, c), lambda: P.horn_recess(c, "single", pid)).translate((0, 0, z.horn))
    s = [rec, cyl((0, 0, z.htop + z.web - .01), (0, 0, 1), 2.9, 30)] + ([cyl((0, 0, z.htop - .01), (0, 0, 1), R.SCREWS["M2.5"]["clearance"] / 2, 30)] if z.web else [])
    s += [cyl((r, 0, z.arm), (0, 0, 1), CLR, 30) for r in HORN_R] + [cyl((r, 0, z.pl1), (0, 0, 1), 2.4, 30) for r in HORN_R]
    return union(s)


def joint_hardware(b, tag, T, link_a, link_b, servo, plate, z, pid, step, approach):
    """Horn on the spline, then two screws through the plate into the horn arm, then the centre screw. T: servo frame."""
    w = lambda p: tuple((T @ np.r_[p, 1])[:3]); ax = -T[:3, 2]; hn = f"horn_{tag}"
    b.add(hn, "bought", link_b, put(m_horn(pid), T @ frame((0, 0, z.horn))), step - 1, [tuple(T[:3, 2] * 40)], CREAMY, mass_g=.6,
          touches={servo: 12.0}, note="single-arm horn from the servo's bag")   # 12 mm3: the spline teeth bite into the hub
    for k, r in enumerate(HORN_R):
        b.screw(f"scr_{hn}_{k}", link_b, "M2x6", w((r, 0, z.pl1)), ax, (plate, hn), step, "horn to leg")
    b.screw(f"scr_{hn}_c", link_b, "M2.5x6", w((0, 0, z.htop + z.web)), ax, (plate, hn, servo) if z.web else (hn, servo), step, "carries the leg: metal screw in the metal shaft" if z.web else "horn centre screw (one is in each servo's bag)", bought=bool(z.web))


def pillow(pts, z0, z1, bottom, top):
    """Convex prism with soft edges: (inset, distance from the end) pairs. The first bottom pair starts at 45 degrees, so it prints."""
    cs = CS([np.asarray(pts, float)]); cut = lambda o, z: cs.offset(-o, mf.JoinType.Round, 2, 32).extrude(.01).translate((0, 0, z))
    return hull(*[cut(o, z0 + h) for o, h in bottom], *[cut(o, z1 - h - .01) for o, h in top])


def servo_block_cut(z, d, outer=9.0, inner=9.0):
    """Pocket, ear-screw pilots and a lead window at both ends (makers differ on which end the lead leaves)."""
    L, W, c = d["L"] / 2 + z.pc + .5, d["W"] / 2 + z.pc, -z.off
    s = [box(c - L, c + L, -W, W, -z.deep, 60), hull(box(c - L, c + L, -W, W, -.5, 0), box(c - L - .5, c + L + .5, -W - .5, W + .5, 0, .01))]
    s += [box(c - d["ear_l"] / 2 - .5, c + d["ear_l"] / 2 + .5, -W, W, 0, 60)]                          # room for the ears
    s += [cyl((c + k * d["hole"] / 2, 0, -7.0), (0, 0, 1), PILOT, 8) for k in (-1, 1)]
    s += [box(c - z.halfL - inner, c + z.halfL + outer, -4.3, 4.3, -z.deep, -9.0)]
    return union(s)


# ---------------------------------------------------------------- legs
def leg_shapes(s, z, d):
    """(femur, tibia, pad) in the leg frame, X = u, Y = h, Z world height."""
    e, u, k = z.ear, s.upper, z.knee; back = -(z.deep + 2.4); W = z.halfW; hc = k + z.off
    hump = put(pillow(rrect(2 * W, 2 * z.halfL, 7.6), 0, -back, ((2.9, 0), (1.45, 1.45), (.5, 3.1), (0, 5.4)), ((0, 2.2), (.4, .9), (1.2, 0))), frame((u, back, hc), (1, 0, 0), (0, 1, 0)))
    c = 7.4 * math.sqrt(2)
    plan = [(0, 7.4), (u - W + .8, 7.4), (u - W + .8, 0), (u - W + 4, 0), (u - W + 4, back + 1), (u - W + 3, back), (-back - c, back), (-7.4 / math.sqrt(2), -7.4 / math.sqrt(2))]
    pl = prism(CS([np.array(plan)[::-1]]) + CS([supere(7.4, 7.4, 2, 64)]), e + z.pl0, e + z.pl1)
    fem = hump + pl
    kn = frame((u, 0, k), (0, 0, -1), (0, 1, 0))               # knee servo frame: shaft end down
    fem = fem - put(servo_block_cut(z, d), kn) - put(joint_cut(s, z, s.servo), frame((0, 0, e)))
    # lower leg: a round stump under the servo, one cheek up to the horn
    a = s.foot_d / 2; sp = s.splay; y0, y1 = -10.5, z.pl1; pad = z.padh
    def ring(zz, w, ya, yb, cx):                              # a fat foot moves outwards rather than into the tray
        cx = max(cx, z.R + 1.3 + w / 2 - u); return (rrect(w, yb - ya, min(w, yb - ya) * .47) + [cx, (ya + yb) / 2], zz)
    st = k - 9.5
    rings = [ring(pad, 2 * a - 3.4, y0 + 2.2, y1 - 4.4, sp), ring(pad + 2.2, 2 * a + .6, y0 + .2, y1 - 2.6, sp), ring(pad + 7, 2 * a + 1.2, y0, y1 - .8, sp * .85),
             ring(st - 5, 2 * a, y0 + .4, y1, sp * .4), ring(st, 2 * a - 1.4, y0 + .8, y1, sp * .3)]
    col = loft(rings)
    cheek = hull(put(prism(supere(8.2, 8.2, 2, 64), z.pl0, z.pl1, 0, 1.0), frame((0, 0, k), (1, 0, 0), (0, 1, 0))),
                 put(prism(rrect(17, 4, 1.9), z.pl0, z.pl1, 0, .6), frame((sp * .5, 0, k - 15), (1, 0, 0), (0, 1, 0))))
    toes = union(ball((sp + (a + .2) * math.cos(t), (y0 + y1) / 2 - 1 + 11.5 * math.sin(t), pad + 2.4), 4.0, (1, 1, .85)) for t in (-.72, 0, .72)) ^ box(-60, 60, -60, 60, pad, 60)
    kh = frame((0, 0, k), (0, 0, -1), (0, 1, 0))
    rr = math.hypot(W, z.halfL - z.off) + .9
    hd = P.horn_dims(s.servo); way = box(-hd["arm_w1"] / 2 - .5, hd["arm_w1"] / 2 + .5, -40, z.arm + .1, k - hd["r1"] - .5, k)      # the horn's tip passes here on the way in
    tib = (col + toes) - cyl((0, -40, k), (0, 1, 0), rr, 40 + z.pl0 - .1) - way + cheek - put(joint_cut(s, z, s.servo), kh)
    pc = (sp, (y0 + y1) / 2 - 1)
    tib = tib - cyl((*pc, 0), (0, 0, 1), z.padr + .2, pad + 1.65)
    padm = cyl((*pc, 0), (0, 0, 1), z.padr - 1, 1.0, z.padr) + cyl((*pc, 1.0), (0, 0, 1), z.padr, pad + .6)
    tib = tib.translate((u, 0, 0)); padm = padm.translate((u, 0, 0))
    return fem, tib, padm, (u + pc[0], pc[1])


LEGS = {"fl": (1, 1), "fr": (1, -1), "rl": (-1, 1), "rr": (-1, -1)}


def legs(b, s, z, d):
    fem, tib, pad, pc = leg_shapes(s, z, d); joints, feet = [], []; info = {}
    for n, (sx, sy) in LEGS.items():
        t = math.radians(s.leg_angle); u = np.array([sx * math.cos(t), sy * math.sin(t), 0]); h = np.array([sx * math.sin(t), -sy * math.cos(t), 0])
        T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 3] = u, h, (sx * z.hx, sy * z.hy, 0)
        if np.linalg.det(T) < 0: T2 = T.copy(); T2[:3, 1] *= -1; w = lambda m: put(mirror_y(m), T2)
        else: w = lambda m, T=T: put(m, T)
        up, lo = f"{n}_upper", f"{n}_lower"; org = np.array([sx * z.hx, sy * z.hy, 0.0]); pt = lambda x, y, zz: tuple(org + u * x + h * y + [0, 0, zz])
        hs, ks = f"servo_{n}_hip", f"servo_{n}_knee"
        Th = frame((*org[:2], z.ear), (sx, 0, 0)); Tk = frame(pt(s.upper, 0, z.knee), (0, 0, -1), h); Thh = frame((*org[:2], z.ear), u)
        b.add(hs, "bought", "body", put(m_servo(s.servo), Th), 3, [(0, 0, 60)], DARK, part=s.servo, visual=servo_visual(s.servo, Th), note="turns a hip")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_{hs}_{k}", "body", "M2x8", (Th @ np.r_[p, 1])[:3], (0, 0, -1), (hs, "tray"), 3, "servo ear")
        joint_hardware(b, f"{n}_hip", Thh, "body", up, hs, f"upper_{n}", z, s.servo, 6, None)
        b.printed(f"upper_{n}", up, w(fem), 6, [(0, 0, 50)], s.color_skin, h, note="upper leg, holds the knee servo")
        b.add(ks, "bought", up, put(m_servo(s.servo), Tk), 7, [tuple(h * 55)], DARK, part=s.servo, visual=servo_visual(s.servo, Tk), note="bends a knee")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_{ks}_{k}", up, "M2x8", (Tk @ np.r_[p, 1])[:3], -h, (ks, f"upper_{n}"), 7, "servo ear")
        joint_hardware(b, f"{n}_knee", Tk, up, lo, ks, f"lower_{n}", z, s.servo, 9, None)
        b.printed(f"lower_{n}", lo, w(tib), 9, [tuple(h * 45)], s.color_skin, (0, 0, 1), note="lower leg and foot")
        b.add(f"pad_{n}", "bought", lo, w(pad), 10, [(0, 0, -20)], "#2a2c31", part=have("silicone_foot"), mass_g=grams("silicone_foot", .2), look="rubber", note="rubber foot, for grip")
        joints += [Joint(f"{n}_hip", "body", up, (sx * z.hx, sy * z.hy, z.ear), (0, 0, -float(sy)), -math.radians(45), math.radians(45), servo=hs, part=s.servo, sign=-sy),
                   Joint(f"{n}_knee", up, lo, pt(s.upper, 0, z.knee), tuple(np.cross(u, (0, 0, 1.0)) * 1.0), -math.radians(5), math.radians(65), servo=ks, part=s.servo)]
        j = joints[-1]; j.sign = 1 if np.dot(j.axis, h) > 0 else -1
        r = 8.0; feet.append(Foot(lo, pt(pc[0], pc[1], r), r))
        info[n] = NS(u=u, h=h, pt=pt, org=org, up=up, lo=lo, hs=hs, ks=ks, sx=sx, sy=sy)
    return joints, feet, info


# ---------------------------------------------------------------- tray
def tray(b, s, z, d):
    f0, f1, hx, hy, r = z.floor0, z.floor, z.hx, z.hy, z.R; ex = hx + z.R; mid = 22.6 + (hy - 30)
    def body(off, za, zb, ch):
        c = [prism(supere(r - off, r - off, 2, 64), za, zb, ch, 0).translate((sx * hx, sy * hy, 0)) for sx in (1, -1) for sy in (1, -1)]
        side = [hull(prism(rrect(2 * (ex - off), 2 * (mid - off), 5 - min(off, 2)), za, zb, ch, 0))]
        waist = [prism(rrect(2 * (hx - r + .4 - off), 2 * (hy + 8.5 - off), 6), za, zb, ch, 0)]        # reaches the corner discs: a gap here leaves the inner ear screws without a wall
        return union(c + side + waist)
    t = body(0, f0, z.wall, 1.8) - body(1.8, f1, z.wall + 1, 0)
    blk = union(box(-z.off - z.halfL, -z.off + z.halfL, -z.halfW, z.halfW, -z.deep - .5, 0).translate((0, 0, z.ear)) for _ in (0,))
    cut = servo_block_cut(z, d, 3.4, 5.0).translate((0, 0, z.ear)); blocks, cuts = [], []
    for sx in (1, -1):
        for sy in (1, -1):
            T = frame((sx * hx, sy * hy, 0), (sx, 0, 0)); blocks.append(put(blk, T)); cuts.append(put(cut, T))
    t = t + union(blocks) ^ body(0, f0, z.rim, 1.8) - union(cuts)
    # the bridge between belly and back, as on the animal: a hollow pod at each side that closes the gap under the shell
    lean = max(0.0, s.leg_angle - 57) * .8; bx = min(7.2 + (hx - 33) - lean, 24.0); prof = ((f0, hy + 13.6), (f0 + 2, hy + 15.6), (f0 + 12, hy + 20.6), (f0 + 24, hy + 23.6), (z.rim - .6, hy + 25.2))
    yk = hy + 12.4                                    # past here the knee servos swing by: only a narrow rib goes on outwards
    for sy in (1, -1):
        full = lambda o: hull(*[prism(rrect(2 * (bx - o), yo - o - (hy + 2), 4) + [0, sy * (yo - o + hy + 2) / 2], zz, zz + .01) for zz, yo in prof])
        pod = lambda o: full(o) ^ (box(-60, 60, *sorted((0, sy * (yk - o))), 0, 200) + box(-4.3 - (hx - 33) + lean + o, 4.3 + (hx - 33) - lean - o, *sorted((0, sy * 200)), 0, 200))
        t = t + (pod(0) - pod(2.0).translate((0, 0, 1.6)) - box(-bx + 2, bx - 2, *sorted((sy * (hy + 9), sy * (yk - 2))), z.rim - 4, z.rim + 1))
    t = t - union(cuts)
    # pillars that carry the deck and the shell
    yb = shell_boss_y(z); yi = clamp_y0(z, s) + 5.0; px = 4.6
    for sy in (1, -1):
        p = prism(rrect(2 * px, yb + 4.4 - yi, 2.2) + [0, sy * (yi + yb + 4.4) / 2], f0 + 1, z.rim)
        foot = prism(rrect(2 * px + 1.8, yb + 5.0 - yi, 3) + [0, sy * (yi + yb + 5.0) / 2], f0, f1 + 4, 1.4, 1.2)
        t = t + p + foot - cyl((0, sy * yb, f0 - 1), (0, 0, 1), R.driver_channel_d("M2") / 2, z.rim - 4 - f0 + 1) - cyl((0, sy * yb, 0), (0, 0, 1), CLR, 200)
        t = t - cyl((0, sy * deck_screw_y(z), z.rim - 7.5), (0, 0, 1), PILOT, 20)
    # power bay: battery down the middle, a converter on edge at each side, tops level under one clamp bar
    by = z.bay.w / 2; bx0 = -ex + 2.2; bx1 = bx0 + 8 + z.bay.l; bh = 9.5; top = f1 + .3 + max(k.w for k in z.bk) + .2; ledge = top + .4
    z.b = NS(x0=bx0 + 8, x1=bx1, z0=f1 + .3, top=top, ky=by + 1.9)
    for sy, K in zip((1, -1), z.bk):
        Y = lambda a, c: sorted((sy * a, sy * c)); lift = f1; kh = K.h + K.play
        t = t + box(-ex + 1, bx1 + 1.6, *Y(by, by + 1.6), f0 + 1, f1 + bh)
        for sx in (1, -1): t = t + box(*sorted((sx * (K.l / 2 + .5), sx * (K.l / 2 + 2.3))), *Y(by + 1, z.b.ky + kh + 1.8), f0 + 1, lift + 7)
        for sx in (1, -1): t = t + box(*sorted((sx * 8, sx * (K.l / 2 + 2.3))), *Y(z.b.ky + kh + .4, z.b.ky + kh + 2.2), f0 + 1, lift + 7)
        t = t + box(-px, px, *Y(z.b.ky + kh + .4, yi + 1.5), f0 + 1, ledge) - cyl((0, sy * clamp_y(z), ledge - 7), (0, 0, 1), PILOT, 7.2)
        for x in (-18, -12, 12, 18):                                                                # air to the converters
            if abs(x) < K.l / 2: t = t - prism(rrect(2.8, kh - 1, 1.3) + [x, sy * (z.b.ky + kh / 2)], f0 - 1, lift + .5)
    B = z.bat
    t = t + box(bx1, bx1 + 1.6, -by - 1.6, by + 1.6, f0 + 1, f1 + bh)
    # rear door opening, its two screw posts, and the switch in the chest
    zt = f1 + z.bay.h; z.doorz = (f1, zt)
    t = t - box(-ex - 5, -ex + 8, -by, by, f1, z.wall + 1)      # open to the top: no bridge to print
    for sy in (1, -1):
        t = t + hull(box(-ex + .5, -ex + 8, *sorted((sy * by, sy * (by + 5.6))), f0 + 1, zt - 1))
        t = t - cyl((-ex - 1, sy * (by + 2.8), z.floor + 8), (1, 0, 0), PILOT + .05, 8.5)
    sw = switch_dims(); z.sw = NS(x=ex, z=f1 + z.bay.h + 1.2 + sw.ch / 2, **vars(sw))       # above the battery
    cw, ct = sw.bw / 2 + 2.6, z.sw.z + sw.bh / 2 + 2.4
    ch = put(prism(rrect(2 * cw, ct - f0, 5), 0, 8, 0, .8), frame((ex - 8, 0, (ct + f0) / 2), (0, 1, 0), (1, 0, 0))) ^ body(0, f0, ct + 5, 1.8)
    t = t + (ch - box(ex - 20, ex - 2.2, -cw + 1.8, cw - 1.8, f1, ct - 1.8) - box(ex - 20, ex - 2.2, -cw + 4, cw - 4, f1, ct + 5))
    t = t - box(ex - 4, ex + 5, -sw.cw / 2, sw.cw / 2, z.sw.z - sw.ch / 2, z.sw.z + sw.ch / 2)
    b.printed("tray", "body", t, 2, [(0, 0, -70)], s.color_tray, (0, 0, 1), note="belly tray: everything is screwed to it")
    # clamp bar over both converters
    cz = ledge + .05; cy = clamp_y(z)
    bar = prism(rrect(2 * px - .6, 2 * cy + 7, 3), cz, cz + 2.6, .4, .6)
    for sy in (1, -1): bar = bar - cyl((0, sy * cy, 0), (0, 0, 1), CLR, 200)
    b.printed("power_clamp", "body", bar, 5, [(0, 0, 50)], s.color_tray, (0, 0, 1), note="holds both converters down")
    for k, sy in enumerate((1, -1)): b.screw(f"scr_clamp_{k}", "body", "M2x8", (0, sy * cy, cz + 2.6), (0, 0, -1), ("power_clamp", "tray"), 5, "converter clamp")
    for sy, K, n, why in zip((1, -1), z.bk, ("buck_legs", "buck_head"), ("5 V for the eight leg servos", "5 V for the brain, the screen, the sensor and the neck")):
        c = (0, sy * (z.b.ky + K.h / 2), z.b.z0 - .1); g = slab(K.l, K.h, K.w, 1.2, .3, .3, c)
        lab = slab(K.l * .6, K.h + .1, K.w * .5, .5, 0, 0, (0, c[1], c[2] + K.w * .25))
        b.add(n, "bought", "body", g, 4, [(0, 0, 60)], "#23252b", part=have(K.pid), mass_g=grams(K.pid, 14 if n == "buck_legs" else 4), look="plastic", note=why,
              visual=[(tm(g), "#23252b", "plastic"), (tm(lab), "#f2b632", "plastic")])
    # battery, door
    bc = ((z.b.x0 + z.b.x0 + B.l) / 2, 0, z.b.z0 - .1); g = slab(B.l, B.w, B.h, 2.5, 1.2, 1.2, bc)
    b.add("battery", "bought", "body", g, 21, [(-110, 0, 0)], "#2d6fd2", part=s.battery, look="battery", note="two-cell LiPo; slides out of the back",
          visual=[(tm(g), "#2d6fd2", "battery"), (tm(slab(B.l * .5, B.w + .1, B.h * .6, .6, 0, 0, (bc[0], 0, bc[2] + B.h * .2))), "#f4f4f0", "plastic"),
                  (tm(slab(7, 6, 5, 1, .3, .3, (z.b.x0 - 4.2, 0, bc[2] + 4))), "#f0c419", "plastic")])


def shell_boss_y(z): return z.ry - 14.0
def deck_screw_y(z): return shell_boss_y(z) - 8.6
def clamp_y0(z, s): return z.bay.w / 2 + 1.9 + z.bkh + 3.4
def clamp_y(z): return z.b.ky + z.bkh + 3.4
def switch_dims():
    D = P.D; return NS(cw=D("switch", "cutout_l", 19.2), ch=D("switch", "cutout_w", 13.2), bw=D("switch", "l", 21.0), bh=D("switch", "w", 15.0), deep=D("switch", "depth", 25.0))


def switch(b, s, z):
    w = z.sw; x = w.x
    sh = slab(1.5, w.bw, w.bh, .7, 0, 0, (x + .8, 0, w.z - w.bh / 2)) + box(x - w.deep, x + .3, -w.cw / 2 + .15, w.cw / 2 - .15, w.z - w.ch / 2 + .15, w.z + w.ch / 2 - .15)
    rock = put(slab(w.cw - 3, w.ch - 2.4, 1.6, 1, 0, .5), frame((x + 1.0, 0, w.z), (0, 1, 0), (1, 0, .12)))
    b.add("switch", "bought", "body", sh, 4, [(45, 0, 0)], DARK, part=have("switch"), mass_g=grams("switch", 2), note="main power switch, snaps into the chest",
          visual=[(tm(sh), DARK, "plastic"), (tm(rock), "#ff6f4d", "plastic")])


# ---------------------------------------------------------------- deck and boards
def deck(b, s, z, d):
    o = 2.0 + .4; pr = supere(z.rx - o, z.ry - o, s.shell_round); a, c = z.rim, z.deck
    t = prism(CS([pr]), a, c)
    yb = shell_boss_y(z)
    for sy in (1, -1): t = t - box(-6.2, 6.2, *sorted((sy * (yb - 4.9), sy * 90)), a - 1, c + 1)      # the shell's bosses come down here
    t = t - prism(rrect(38 + (z.hx - 33) * .8, 21, 5) + [27 + (z.hx - 33) * .6, 16.8], a - 1, c + 1) - prism(rrect(22, 15, 5) + [-z.hx - 3, -25], a - 1, c + 1)
    t = t - box(z.nx + 14, 200, -z.R + 1, 14, a - 1, c + 1)
    if s.neck: t = t - box(z.nx - 9.5, 200, -4.8, 14, a - 1, c + 1)                                          # room for the head to nod
    for sy in (1, -1): t = t - cyl((0, sy * deck_screw_y(z), 0), (0, 0, 1), CLR, 300)
    # hub board: nine servo plugs and the two 5 V rails
    H = NS(x=-3.5, l=70.0, w=30.0, t=1.6, z=c + 4.0); z.hub = H
    hp = [(H.x + i * (H.w / 2 - 2.2), j * (H.l / 2 - 2.2)) for i in (-1, 1) for j in (-1, 1)]
    for x, y in hp: t = t + cyl((x, y, a), (0, 0, 1), 3.0, H.z - a, 2.5) - cyl((x, y, H.z - 6), (0, 0, 1), PILOT, 10)
    # controller: slides back against the shell wall, stop behind, a bar with two screws over it
    E = NS(l=P.D(s.board, "l", 23.5), w=P.D(s.board, "w", 18), t=P.D(s.board, "t", 1.0), h=P.D(s.board, "h_total", 4.0)); z.esp = E
    E.x0 = -(z.rx - 6.2); E.x1 = E.x0 + E.l; E.z = c + 3.2; ey = E.w / 2 + .2
    for sy in (1, -1):
        t = t + box(E.x0 + 2, E.x1 + 1.8, *sorted((sy * (ey - 1.3), sy * (ey + 1.8))), a, E.z) + box(E.x0 + 2, E.x1 + 1.8, *sorted((sy * ey, sy * (ey + 1.8))), a, E.z + E.t)
        t = t + cyl((E.x1 - 5, sy * (ey + 4), a), (0, 0, 1), 2.9, E.z + E.t - a) - cyl((E.x1 - 5, sy * (ey + 4), c - 1.6), (0, 0, 1), PILOT, 20)
    t = t + box(E.x1 + .2, E.x1 + 1.8, -ey - 1.8, ey + 1.8, a, E.z + E.t + 1.2)
    # motion sensor on two posts
    I = NS(l=P.D("imu_mpu6050", "l", 21), w=P.D("imu_mpu6050", "w", 16), t=P.D("imu_mpu6050", "t", 1.6), x=-z.hx - 4.5, y=25.5 + (z.hy - 30) * .7, z=c + 1.6); z.imu = I
    fr = prism(rrect(I.l + 5, I.w + 5, 2.5) + [I.x, I.y], a, c + 3.0, 0, .4) - prism(rrect(I.l + 2, I.w + 2, .8) + [I.x, I.y], c, c + 9)
    t = t + (fr ^ prism(CS([supere(z.rx - o - 1.6, z.ry - o - 1.6, s.shell_round)]), a, c + 9))                    # its corner stays clear of the sloping shell
    if s.neck: t = t + neck_mount(s, z, d)
    else: t = t + box(z.nx - 8, z.nx + 8, -3.4, 3.4, a, z.nz - 6) - union(cyl((z.nx + k * 5, 0, a - 1), (0, 0, 1), PILOT, 30) for k in (-1, 1))
    b.printed("deck", "body", t, 11, [(0, 0, 60)], s.color_tray, (0, 0, 1), note="electronics deck")
    for k, sy in enumerate((1, -1)): b.screw(f"scr_deck_{k}", "body", "M2x8", (0, sy * deck_screw_y(z), c), (0, 0, -1), ("deck", "tray"), 11, "deck")
    # boards
    g = slab(H.w, H.l, H.t, 1.5, 0, 0, (H.x, 0, H.z)); hd = []
    for x, y in hp: g = g - cyl((x, y, 0), (0, 0, 1), 1.1, 300)
    row = lambda r: (r - 12.5) * 2.54                         # the board has 10 x 24 holes; a rung of pins on every second row, see hub_svg
    for k in range(9): hd.append(box(H.x, H.x + 7.62, row(4 + 2 * k) - 1.25, row(4 + 2 * k) + 1.25, H.z + H.t, H.z + H.t + 2.5))
    pins = union(cyl((H.x + 1.27 + 2.54 * i, row(4 + 2 * k), H.z + H.t), (0, 0, 1), .32, 8.5, seg=6) for k in range(9) for i in range(3))
    cap = union(cyl((H.x - 7.6, y, H.z + H.t + 5), (0, k, 0), 5, 20) for y, k in ((8.6, 1), (-8.6, -1))); trm = union(cyl((H.x - 7.6, y, H.z + H.t), (0, 0, 1), 1.6, 1.0) for y in (-3.8, 0, 3.8))      # one capacitor lying down for each rail, solder joints between them
    b.add("servo_hub", "bought", "body", g + union(hd) + cap + trm, 12, [(0, 0, 50)], PCB, part=have("perfboard_3x7"), mass_g=14.0, look="pcb",
          visual=[(tm(g), "#14523a", "pcb"), (tm(union(hd)), DARK, "plastic"), (tm(pins), BRASS, "metal"), (tm(cap), "#26304a", "metal"), (tm(trm), STEEL, "metal")],
          note="servo hub: every servo plugs in here; shares out 5 V")
    for k, (x, y) in enumerate(hp): b.screw(f"scr_hub_{k}", "body", "M2x6", (x, y, H.z + H.t), (0, 0, -1), ("servo_hub", "deck"), 12, "board")
    g = slab(E.l, E.w, E.t, .8, 0, 0, ((E.x0 + E.x1) / 2, 0, E.z)); zt = E.z + E.t
    usb = slab(7.3, 9, 3.0, 1.2, 0, 0, (E.x0 + 3.0, 0, zt)); chip = slab(7, 7, .9, .2, 0, 0, (E.x0 + 12.5, 0, zt)); btn = union(slab(3, 3.6, 1.6, .3, 0, 0, (E.x0 + 3, y, zt)) for y in (-6.6, 6.6))
    gold = union(cyl((E.x0 + 2 + 2.54 * i, y, zt - .02), (0, 0, 1), .8, .08, seg=12) for i in range(9) for y in (-7.9, 7.9)); ant = slab(1.8, 7, .8, .2, 0, 0, (E.x1 - 1.5, 0, zt))
    b.add("esp32", "bought", "body", g + usb + chip + btn + ant, 12, [(0, 0, 50)], DARK, part=s.board, mass_g=grams(s.board, 4), look="pcb", note="the brain",
          visual=[(tm(g), "#16181d", "pcb"), (tm(usb), STEEL, "metal"), (tm(chip), "#0b0c0e", "plastic"), (tm(btn), "#e9e6dc", "plastic"), (tm(gold), BRASS, "metal"), (tm(ant), "#c9d2da", "plastic")])
    cb = slab(6, 2 * ey + 14, 2.4, 2, .3, .5, (E.x1 - 5, 0, zt + .05)) - box(E.x1 - 9, E.x1 - 1, -6.6, 6.6, zt, zt + 1.2)
    for sy in (1, -1): cb = cb - cyl((E.x1 - 5, sy * (ey + 4), 0), (0, 0, 1), CLR, 300)
    b.printed("board_clamp", "body", cb, 13, [(0, 0, 40)], s.color_tray, (0, 0, -1), note="bar that holds the controller")
    for k, sy in enumerate((1, -1)): b.screw(f"scr_esp_{k}", "body", "M2x6", (E.x1 - 5, sy * (ey + 4), zt + 2.45), (0, 0, -1), ("board_clamp", "deck"), 13, "controller bar")
    g = slab(I.l, I.w, I.t, 1, 0, 0, (I.x, I.y, I.z)) - union(cyl((I.x + k * 7.6, I.y + 5.4, 0), (0, 0, 1), 1.6, 300) for k in (-1, 1)); ch = slab(4, 4, .9, .2, 0, 0, (I.x, I.y, I.z + I.t))
    b.add("imu", "bought", "body", g + ch, 12, [(0, 0, 40)], "#1f4fa0", part=have("imu_mpu6050"), mass_g=grams("imu_mpu6050", 2), look="pcb", note="feels tilt and turning; sits on foam tape in its tray",
          visual=[(tm(g), "#1f4fa0", "pcb"), (tm(ch), "#0b0c0e", "plastic")])


# ---------------------------------------------------------------- neck
def neck_mount(s, z, d):
    """Two posts; the servo drops in from above and is screwed through its ears from the left."""
    yb = z.ny; cx = z.nx - z.off; o = d["L"] / 2 + z.pc; t = []
    for k in (-1, 1):
        x0, x1 = sorted((cx + k * o, cx + k * z.halfL)); zt = z.nz + 5.2
        p = hull(box(x0, x1, yb - 9.5, yb, z.rim, zt - 1), box(x0 + .6, x1 - .6, yb - 9, yb - .6, zt - 1, zt)) + box(x0, x1, yb - 14, yb, z.rim, z.deck + 3)
        t.append(p - cyl((cx + k * d["hole"] / 2, yb + 1, z.nz), (0, -1, 0), PILOT + .05, 7.5))
    return union(t)


def neck(b, s, z, d):
    T = frame((z.nx, z.ny, z.nz), (1, 0, 0), (0, 1, 0)); hb, hz = z.hb, z.hz; ax = (0, 1, 0)
    if s.neck:
        b.add("servo_neck", "bought", "body", put(m_servo(s.servo), T), 16, [(0, 0, 50)], DARK, part=s.servo, visual=servo_visual(s.servo, T), note="nods the head")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_servo_neck_{k}", "body", "M2x8", (T @ np.r_[p, 1])[:3], (0, -1, 0), ("servo_neck", "deck"), 16, "servo ear")
        joint_hardware(b, "neck", T, "body", "head", "servo_neck", "neck", z, s.servo, 18, None)
    y0, y1 = z.ny + z.pl0, z.ny + z.pl1
    W, H = s.head_w, s.head_h; q = HEADQ[s.skin]
    ring = lambda x, dw, n=96: (supere(W / 2 - dw, H / 2 - dw, q, n), x)
    cap = put(loft([ring(0, 7.0), ring(1.6, 4.4), ring(3.4, 2.4), ring(5.4, .9), ring(7.2, .15), ring(8, 0)]), frame((hb - 8, 0, hz), (0, 1, 0), (1, 0, 0)))
    arm = hull(cyl((z.nx, y0, z.nz), ax, 8.2, y1 - y0), box(z.nx + 14, z.nx + 15, y0, y1, z.nz - 6.5, z.nz + 6.5))
    x0 = z.nx + 14.2
    nk = hull(box(x0, x0 + .5, y0, y1, z.nz - 6.5, z.nz + 6.5), put(prism(supere(11, 11, 2.3, 64), 0, .5), frame((hb - 6, 0, hz - 3), (0, 1, 0), (1, 0, 0))))
    n = arm + nk + cap
    if s.neck: n = n - put(joint_cut(s, z, s.servo), T)
    else:
        n = n - box(z.nx - 9, z.nx + 16, -20, 20, z.nz - 30, z.nz - 5.9) + box(z.nx - 8, z.nx + 8, y0, y1, z.nz - 5.9, z.nz)
        n = n - union(cyl((z.nx + k * 5, 0, z.nz - 7), (0, 0, 1), CLR, 30) for k in (-1, 1)) - union(cyl((z.nx + k * 5, 0, z.nz - 2.9), (0, 0, 1), 2.6, 30) for k in (-1, 1))
    n = n + ears(s, z)                      # before the screw channels are cut, so an ear never closes one
    # way for the four display wires
    n = n - box(hb - 20, hb + 1, 5.0, 11.0, hz - 12.5, hz - 8.5) - hull(box(hb - 3, hb + 1, -9, 11.0, hz - 12.5, hz - 8.5), box(hb - 3, hb + 1, 5, 11, hz - 12.5, hz - 8.5))
    pts = [(sy * (W / 2 - 6.2), dz) for dz in (9.5, -9.5) for sy in (1, -1)]; z.hs = pts      # driven on the bench, before the head goes on
    for y, dz in pts: n = n - cyl((hb - 20, y, hz + dz), (1, 0, 0), CLR + .05, 40) - cyl((hb - 40, y, hz + dz), (1, 0, 0), R.driver_channel_d("M2") / 2, 40 - 4.0)
    for k in () if s.neck else (-1, 1): b.screw(f"scr_neck_{k + 1}", "head", "M2x6", (z.nx + k * 5, 0, z.nz - 2.9), (0, 0, -1), ("neck", "deck"), 18, "neck to deck")
    b.printed("neck", "head", n, 15, [(-60, 0, 0)], s.color_skin, (-1, 0, 0), note="neck and back of the head")
    for k, (y, dz) in enumerate(pts): b.screw(f"scr_head_{k}", "head", "M2x8", (hb - 4.0, y, hz + dz), (1, 0, 0), ("neck", "head"), 15, "head")


def ears(s, z):
    e = EARS[s.skin] if s.ears == "auto" else s.ears; hb, hz, W, H = z.hb, z.hz, s.head_w, s.head_h; o = []
    fr = lambda y, zz: frame((hb, y, zz), (0, 1, 0), (-1, 0, 0))      # local z = backwards, off the print bed
    for sg in (1, -1):
        if e == "pointy":
            pts = [(-9, -8), (9, -8), (8.4, 1), (2.8, 14), (.5, 15), (-2, 13.4), (-9, 0)]; pts = [(sg * -1 * x, y) for x, y in pts]
            m = prism(CS([_hullpts(pts)]), 0, 6.0, .0, 1.6); m = put(m, _yz(hb, sg * (W / 2 - 9.5), hz + H / 2 - 1.5))
        elif e == "round": m = put(prism(supere(9, 9, 2, 48), 0, 6, 0, 2.2) - prism(supere(5.4, 5.4, 2, 48), -1, 1.2, 0, 0), _yz(hb, sg * (W / 2 - 5), hz + H / 2 + 1))
        elif e == "floppy":
            m = put(hull(prism(rrect(11, 8, 3), 0, 6, 0, 2).translate((sg * 2, 6, 0)), prism(supere(8.4, 8.4, 2, 48), 0, 5.5, 0, 2).translate((sg * -4.0, -16, 0))), _yz(hb, sg * (W / 2 - .5), hz + H / 2 - 10))
        elif e == "eyebumps": m = put(prism(supere(9.5, 9.5, 2, 48), 0, 8, 0, 4), _yz(hb, sg * (W / 2 - 11), hz + H / 2 + 1))
        else: continue
        o.append(m)
    return union(o)


def _yz(x, y, zz):
    """local X -> world y, local Y -> world z, local Z -> world -x (a mirrored frame is avoided by flipping X)."""
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = (0, -1, 0), (0, 0, 1), (-1, 0, 0), (x, y, zz); return T


def _hullpts(p):
    c = CS([np.array(p, float)]); return (c if c.area() > 0 else CS([np.array(p, float)[::-1]])).hull().to_polygons()[0]


# ---------------------------------------------------------------- head with the display
def marks(skin, H):
    """[(points (y, z) from the head's middle, line radius)] of the nose and mouth under the screen."""
    d = -(H - 46) / 4; arc = lambda y0, z0, r, a, b: [(y0 + r * math.sin(t), z0 + d - r * math.cos(t)) for t in np.radians(np.linspace(a, b, 9))]
    w = [(arc(sg * 2.6, -12.0, 2.6, -90, 90), .75) for sg in (1, -1)]
    return dict(tortoise=[(arc(0, -8.4, 6.2, -52, 52), .85)], cat=w + [([(sg * 8.6, dz + d), (sg * 12.2, dz + .8 + d)], .6) for sg in (1, -1) for dz in (-11.4, -13.6)],
                dog=[([(-1.5, -10.4 + d), (1.5, -10.4 + d)], 1.3)] + [([(0, -11 + d), (0, -12.6 + d)], .7)] + [(arc(sg * 2.9, -12.4, 2.9, -90, 70), .75) for sg in (1,)] + [(arc(-2.9, -12.4, 2.9, -70, 90), .75)],
                bear=[([(-2.0, -10.6 + d), (2.0, -10.6 + d)], 1.4), (arc(0, -10.4, 4.0, -50, 50), .75)], frog=[(arc(0, 4.5, 18.5, -34, 34), .85)],
                robot=[([(k * 3.2, -11.2 + d), (k * 3.2, -14.2 + d)], .75) for k in range(-3, 4)],
                beak=[([(-4.2, -9.6 + d), (4.2, -9.6 + d), (0, -15.4 + d), (-4.2, -9.6 + d)], 1.0)])["tortoise" if skin == "smile" else skin]


def head(b, s, z):
    hb, hf, hz, W, H = z.hb, z.hf, z.hz, s.head_w, s.head_h; q = HEADQ[s.skin]; up = frame((0, 0, hz), (0, 1, 0), (1, 0, 0))
    r = lambda x, dw, dh=None: (supere(W / 2 - dw, H / 2 - (dw if dh is None else dh), q), x)
    out = put(loft([r(hb + .1, 0), r(hf - 11, 0), r(hf - 7.7, .5), r(hf - 5.2, 1.5), r(hf - 3.2, 2.9), r(hf - 1.6, 4.4), r(hf, 6.0)]), up)
    inn = put(loft([r(hb - 1, 1.8), r(hf - 11, 1.8), r(hf - 7.5, 2.3), r(hf - 5, 3.2), r(hf - 2.4, 5.4)]), up)
    vw, vh = 31.0, 20.0; vz = 1.5; ox = P.D("oled_096_ssd1306", "l", 27.3); oh = P.D("oled_096_ssd1306", "w", 27.8); ot = P.D("oled_096_ssd1306", "t", 1.2)
    glw, glh = P.D("oled_096_ssd1306", "glass_l", 26.7), P.D("oled_096_ssd1306", "glass_w", 19.3); aw, ah = P.D("oled_096_ssd1306", "active_l", 21.74), P.D("oled_096_ssd1306", "active_w", 10.86)
    at = lambda x: frame((x, 0, hz + vz), (0, 1, 0), (1, 0, 0))
    sh = out - inn - put(prism(rrect(vw, vh, 6), -5, 5), at(hf)); xv = hf - 2.4       # inner side of the face wall
    y4 = W / 2 - 6.2; bz = 1.5
    posts = union(cyl((hb + .1, y, hz + dz), (1, 0, 0), 2.6, hf - 2 - hb) for y, dz in z.hs)
    bosses = union(cyl((xv - 4.2, sg * 17.8, hz + bz), (1, 0, 0), 2.5, 5) for sg in (1, -1))
    keep = put(loft([r(hb + .1, 1), r(hf - 11, 1), r(hf - 7.5, 1.5), r(hf - 5, 2.4), r(hf - 3.2, 3.9), r(hf - 1.6, 5.3)]), up)
    room = box(xv - 4.8, xv, -15.2, 15.2, hz - 15.2, hz + 15.2)             # boards run 26 to 30 mm: slide it until the picture is central
    sh = sh + ((posts + bosses) ^ keep) - (room ^ inn) - put(prism(rrect(vw + 2.6, vh + 2.6, 7), -1.45, 0), at(xv))
    for y, dz in z.hs: sh = sh - cyl((hb - 1, y, hz + dz), (1, 0, 0), PILOT, 8)
    for sg in (1, -1): sh = sh - cyl((xv - 6, sg * 17.8, hz + bz), (1, 0, 0), PILOT, 7.2)
    # nose and mouth are cut into the chin, so the face still prints flat on the bed
    for line, r in marks(s.skin if s.mouth == "auto" else s.mouth, H):
        q3 = [ball((hf + .15 - (.0 if abs(y) < 13 else .6), y, hz + dz), r, seg=12) for y, dz in line]
        sh = sh - (union(hull(p, q) for p, q in zip(q3, q3[1:])) if len(q3) > 1 else q3[0].scale((1, 1, 1)))
    b.printed("head", "head", sh, 14, [(60, 0, 0)], s.color_skin, (-1, 0, 0), note="face half of the head")
    vis = put(prism(rrect(vw - .5, vh - .5, 5.8), -.2, 2.2, 0, .5) + prism(rrect(vw + 2.0, vh + 2.0, 6.8), -1.3, -.1), at(xv)) - put(prism(rrect(aw + 1.8, ah + 1.8, 1.5), -9, 9), at(xv))
    b.printed("visor", "head", vis, 14, [(-30, 0, 0)], "#0e0f12", (1, 0, 0), look="glass", note="dark frame round the screen")
    x1 = xv - 1.4; gt = 1.5
    pcb = put(prism(rrect(ox, oh, 1.5), 0, ot), frame((x1 - gt - ot, 0, hz), (0, 1, 0), (1, 0, 0)))
    for sy in (1, -1):
        for sz in (1, -1): pcb = pcb - cyl((x1 - 9, sy * 11.75, hz + sz * 11.9), (1, 0, 0), 1, 20)
    hdr = box(x1 - gt - ot - 2.5, x1 - gt - ot + .01, -5.1, 5.1, hz - oh / 2 + .3, hz - oh / 2 + 2.8)
    gl = put(prism(rrect(glw, glh, .8), 0, gt - .05), frame((x1 - gt + .02, 0, hz + vz), (0, 1, 0), (1, 0, 0)))
    b.add("oled", "bought", "head", pcb + hdr, 14, [(-30, 0, 0)], "#1f4fa0", part="oled_096_ssd1306", look="pcb", note="the face",
          visual=[(tm(pcb), "#1f4fa0", "pcb"), (tm(hdr), DARK, "plastic")])
    b.add("oled_glass", "bought", "head", gl, 14, [(-30, 0, 0)], "#05070a", mass_g=0.0, look="screen", note="screen surface; part of the display module")
    xb = x1 - gt - ot - .1
    # a bridge: it presses on the board's two edges, never on the parts and solder in the middle; printed lying on its side
    arc = [(-2.4, 20.5), (-2.4, 14.2), (-3.9, 12.7), (-3.9, -12.7), (-2.4, -14.2), (-2.4, -20.5), (0, -20.5), (0, -11.5), (-1.5, -10), (-1.5, 10), (0, 11.5), (0, 20.5)]
    br = prism(arc, hz + bz - 3.2, hz + bz + 3.2).translate((xb, 0, 0))
    for sg in (1, -1): br = br - cyl((xb - 9, sg * 17.8, hz + bz), (1, 0, 0), CLR, 20)
    b.printed("face_bar", "head", br, 14, [(-30, 0, 0)], s.color_tray, (0, 0, 1), note="presses the edges of the display board against the visor")
    for k, sg in enumerate((1, -1)): b.screw(f"scr_face_{k}", "head", "M2x6", (xb - 2.4, sg * 17.8, hz + bz), (1, 0, 0), ("face_bar", "head"), 14, "display bar")
    z.oled = NS(x=xb, z=hz, aw=aw, ah=ah, vz=vz, front=x1)


# ---------------------------------------------------------------- skin
def shell(b, s, z):
    H = s.shell_h; rx, ry, p, z0 = z.rx, z.ry, s.shell_round, z.rim; turtle = s.skin == "tortoise"
    up = 0 if turtle else H * .16                      # other animals have flanks: straight up first
    arc = (H - up) * .78; Rr = arc / math.sin(math.radians(41.5)); prof = [(0, 0)]
    for a in np.linspace(4, 41.5, 11): prof.append((up + Rr * math.sin(math.radians(a)), Rr * (1 - math.cos(math.radians(a)))))
    top = prof[-1][1] + (H - up - arc) * .885; prof.append((H, top))
    rg = lambda off, lo=0.0, extra=0.0: loft([(supere(rx - o - off, ry - o - off, p), z0 + zz + (lo if k == 0 else 0)) for k, (zz, o) in enumerate(prof)] +
                                            ([(supere(rx - top - off - extra, ry - top - off - extra, p), z0 + H + extra)] if extra else []))
    rim = lambda o: loft([(supere(rx + 1.5 - o, ry + 1.5 - o, p), z0), (supere(rx + 2.0 - o, ry + 2.0 - o, p), z0 + 6.4), (supere(rx - .4 - o, ry - .4 - o, p), z0 + 9.0)])
    out, skin = (rg(0) + rim(0), rg(.75) + rim(.75)) if turtle else (rg(0), rg(.75)); inn = rg(2.0, lo=-1, extra=2.0)          # a flared edge, like the real animal
    sh = out - inn
    if s.skin == "tortoise": sh = sh - (grooves(z0, H, rx, ry) - skin)
    # flat inward lip that carries the crown; its underside keeps the 45 degree slope, so it prints without support
    lip = loft([(supere(rx - top - 1.8 + 1.2, ry - top - 1.8 + 1.2, p), z0 + H - 4.2), (supere(rx - top - 1.8 + 1.2, ry - top - 1.8 + 1.2, p), z0 + H)]) ^ out
    hole = loft([(supere(rx - top - 2.0, ry - top - 2.0, p), z0 + H - 4.3), (supere(rx - top - 5.6, ry - top - 5.6, p), z0 + H - .7), (supere(rx - top - 5.6, ry - top - 5.6, p), z0 + H + 1)])
    sh = sh + (lip - hole)
    # the crown slides forward under a wide hook and one screw from behind locks it; shelves carry hook and post
    a = rx - top; zt = z0 + H; xh = a - 12.0; xp = -(a - 7.0)
    def shelf(x0, x1, w):                    # x0 = inner edge, 45 degrees below
        x0, x1, sg = abs(x0), abs(x1), 1 if x1 > 0 else -1; k = x1 - x0
        return hull(box(*sorted((sg * x0, sg * x1)), -w, w, zt - 1.6, zt), box(*sorted((sg * (x1 - .1), sg * x1)), -w, w, zt - 1.6 - k, zt)) ^ out
    sh = sh + shelf(xh - 3.4, a - 1, 12) + shelf(xp + 7.6, -a + 1, 8)
    side = lambda pts, w: put(prism(CS([np.array(pts, float)]) if CS([np.array(pts, float)]).area() > 0 else CS([np.array(pts, float)[::-1]]), -w, w), frame((0, 0, zt), (1, 0, 0), (0, -1, 0)))
    sh = sh + side([(xh + 2.4, -.5), (xh + 2.4, 3.6), (xh - 1.8, 3.6), (xh - 1.8, 2.9), (xh, 1.1), (xh, -.5)], 9.0)
    sh = sh + prism(rrect(7.0, 8.0, 1) + [xp + 3.5, 0], zt - .5, zt + 4.6, 0, .5) - cyl((xp - 1, 0, zt + 2.5), (1, 0, 0), PILOT, 12)
    # bosses that take the two screws from below
    yb = shell_boss_y(z)
    for sy in (1, -1): sh = sh + (prism(rrect(11, 20, 2.5) + [0, sy * (yb + 5.6)], z0, z0 + 12, .3, 1.5) ^ out) - cyl((0, sy * yb, z0 - 1), (0, 0, 1), PILOT, 8)
    # neck opening with a self-supporting arch, USB opening, air slots
    hw = 14.5; hh = 30.0 + (z.hz - z.nz - 2) * 1.0
    hh = min(hh, H - 6)
    arch = hull(box(z.nx - 4, rx + 30, -hw, hw, z0 - 1, z0 + hh - 10), box(z.nx - 4, rx + 30, -4.5, 4.5, z0 + hh - 1, z0 + hh)); sh = sh - arch
    zu = z.esp.z + z.esp.t + 1.6
    sh = sh - put(prism(rrect(13.5, 8.2, 3.5), 0, 16), frame((-rx - 4, 0, zu), (0, 1, 0), (1, 0, 0)))
    st = 19
    b.printed("shell", "body", sh, st, [(0, 0, 90)], s.color_shell, (0, 0, 1), note="back shell")
    for k, sy in enumerate((1, -1)): b.screw(f"scr_shell_{k}", "body", "M2x10", (0, sy * yb, z0 - 4), (0, 0, 1), ("tray", "shell"), st, "shell, from below")
    # crown
    r = lambda o, zz: (supere(rx - top - o, ry - top - o, p), z0 + H + zz)
    dome = lambda d: loft([r(.4 + d, .05 - d), r(.1 + d, .8), r(.8 + d, 2.4 - d * .6), r(2.6 + d, 4.0 - d), r(6 + d, 5.8 - d), r(12, 7.4 - d), r(19, 8.4 - d), r(26, 8.8 - d)])
    cr = dome(0)
    if s.skin == "cat":              # stripes across the back
        cr = cr - (union(prism(rrect(3.4, w, 1.6) + [x, 0], z0 + H - 1, z0 + H + 20) for x, w in ((-34, 34), (-24, 46), (-14, 54), (-4, 46))) - dome(.8))
    if turtle:                       # one six-sided scute in the middle, six round it
        hx = lambda q: prism([(q * 1.25 * math.cos(math.radians(60 * k)), q * math.sin(math.radians(60 * k))) for k in range(6)], z0 + H - 1, z0 + H + 20)
        g = hx(15.7) - hx(14.3) + union(box(15, 90, -.7, .7, z0 + H - 1, z0 + H + 20).rotate((0, 0, a)) - hx(15) for a in (0, 47, 133, 180, 227, 313)); cr = cr - (g - dome(.85))
    cr = cr - side([(xh - .25, -1), (xh - .25, .9), (xh - 2.05, 2.7), (xh - 2.05, 4.0), (xh + 5.7, 4.0), (xh + 5.7, -1)], 9.4)
    cr = cr - prism(rrect(7.0 + 3.6, 8.6, .8) + [xp + 3.5 + 1.55, 0], zt - 1, zt + 4.9) - cyl((xp - 20, 0, zt + 2.5), (1, 0, 0), CLR, 22)
    xs = xp - 3.6; rh = R.head_recess_d("M2") / 2; cr = cr - cyl((xs - 20, 0, zt + 2.5), (1, 0, 0), rh, 20) - box(xs - 20, xs, -rh, rh, zt + 2.5, zt + 20)
    b.printed("crown", "body", cr, 20, [(-3.2, 0, 60), (-3.2, 0, 0)], s.color_crown, (0, 0, 1), note="service hatch: one screw at the back and you see the electronics")
    b.screw("scr_crown", "body", "M2x10", (xs, 0, zt + 2.5), (1, 0, 0), ("crown", "shell"), 20, "hatch")
    z.shell_top = z0 + H


def grooves(z0, H, rx, ry):
    """Scute lines: a marginal ring of sixteen, eight large scutes above it, each with one growth ring."""
    w = .75; g = [box(-200, 200, -200, 200, z0 + 9.0, z0 + 10.5)]
    def sector(a, half, za, zb): c = math.cos(half); q = math.sin(half); return prism([(0, 0), (200 * c, -200 * q), (200 * c, 200 * q)], za, zb).rotate((0, 0, a))
    for k in range(8):
        a = 22.5 + 45 * k; g.append(box(0, 200, -w, w, z0 + 9.7, z0 + H + 1).rotate((0, 0, a)))
        g.append(sector(45 * k, math.radians(16.2), z0 + 15.5, z0 + H - 5) - sector(45 * k, math.radians(14.4), z0 + 16.9, z0 + H - 6.4))
    for k in range(16): g.append(box(0, 200, -w, w, z0 - 1, z0 + 9.7).rotate((0, 0, 22.5 * k + 11.25)))
    return union(g)


def door(b, s, z):
    ex = z.hx + z.R; by = z.bay.w / 2; z0, z1 = z.floor0 + .6, z.rim - 1.0; w = 2 * (by + 6.2); T = frame((-ex - .1, 0, (z0 + z1) / 2), (0, 1, 0), (-1, 0, 0))
    hgt = z1 - z0; t = put(prism(rrect(w, hgt, 5), 0, 2.4, .4, .8), T)
    kind = TAILS[s.skin] if s.tail == "auto" else s.tail; c = np.array([-ex - .1, 0, z.floor + z.bay.h / 2])
    bump = put(prism(rrect(2 * by - .6, z.bay.h - 1.4, 4), 0, 8.0, 0, 2.6), frame(c, (0, 1, 0), (-1, 0, 0)))
    cav = put(prism(rrect(2 * by - 3.8, z.bay.h - 4.6, 2.4), -1, 6.2, 0, 2.2), frame(c, (0, 1, 0), (-1, 0, 0)))       # room for the battery plug
    path = dict(stub=[(-4, 0, 6.2), (-10, 1.5, 5.4), (-15, 4.5, 4.2), (-18.5, 8, 2.8)], long=[(-4, 0, 5.4), (-12, 2, 4.8), (-20, 7.5, 4.4), (-28, 15, 4.2), (-37, 24, 4.3), (-46, 33, 4.3), (-54, 41, 4.0), (-59, 45.5, 3.4)],
                ball=[(-4, 0, 6.2), (-10, 2, 7.5), (-16.5, 5, 10.0)], none=[])[kind]
    bl = [ball(c + [x, 0, zz], r, seg=36) for x, zz, r in path]
    t = t + bump + union(hull(p, q) for p, q in zip(bl, bl[1:])) - cav
    t = t ^ box(-ex - 200, -ex - .1, -100, 100, z.floor0 - 20, 300)
    for sg in (1, -1): t = t - cyl((-ex + 1, sg * (by + 2.8), z.floor + 8), (-1, 0, 0), CLR, 5) - cyl((-ex - 2.5, sg * (by + 2.8), z.floor + 8), (-1, 0, 0), 2.6, 12)
    b.printed("tail", "body", t, 22, [(-50, 0, 0)], s.color_skin, (-1, 0, 0), note="battery door")
    for k, sg in enumerate((1, -1)): b.screw(f"scr_tail_{k}", "body", "M2x8", (-ex - 2.5, sg * (by + 2.8), z.floor + 8), (1, 0, 0), ("tail", "tray"), 22, "battery door")


# ---------------------------------------------------------------- the whole machine
# GPIO3 is a strapping pin and stays free; the battery is read on GPIO1 because ADC2 does not work with Wi-Fi on
PINS = dict(fl_hip=2, fl_knee=4, fr_hip=5, fr_knee=6, rl_hip=7, rl_knee=8, rr_hip=9, rr_knee=10, neck=13, sda=11, scl=12, vbat=1)


def build(s: WalkerSpec) -> Machine:
    s = dressed(s); z = layout(s); d = P.servo_dims(s.servo); b = Build(); b.material = "PETG"      # it touches servos that reach 55 C, where PLA goes soft
    joints, feet, L = legs(b, s, z, d); tray(b, s, z, d); switch(b, s, z); deck(b, s, z, d); neck(b, s, z, d); head(b, s, z); shell(b, s, z); door(b, s, z)
    if not s.neck:
        for i in b.items: i.link = "body" if i.link == "head" else i.link
    if s.neck: joints.append(Joint("neck", "body", "head", (z.nx, z.ny, z.nz), (0, -1, 0), -math.radians(18), math.radians(20), servo="servo_neck", part=s.servo, sign=-1))
    for j in joints: j.pin = f"GPIO{PINS[j.name]}"
    hub = lambda k: ("body", (z.hub.x + 5, -25 + 5.6 * k, z.hub.z + 12)); wires = []; zu = z.ear + z.pl1 + 1.2
    for k, (n, i) in enumerate(L.items()):
        opening = ("body", (24, 14, z.deck)) if i.sx > 0 else ("body", (-z.hx - 3, -20, z.deck))
        inner = ("body", (i.sx * 11, i.sy * 15, z.b.top + 6))
        wires.append(Wire(f"{n}_hip lead", [("body", (i.sx * (z.hx - z.off - d["L"] / 2 - 2), i.sy * z.hy, z.floor + 3)), ("body", (i.sx * 11, i.sy * z.hy, z.ear - 2)), inner, opening, hub(2 * k)], 250))
        wires.append(Wire(f"{n}_knee lead", [(i.up, i.pt(s.upper, -z.deep + 4, z.knee + z.off + z.halfL + 1)), (i.up, i.pt(2, 0, zu)), inner, opening, hub(2 * k + 1)], 250))
    if s.neck: wires.append(Wire("neck lead", [("body", (z.nx - z.off - 13, z.ny - 15, z.nz)), hub(8)], 250))
    hl = "head" if s.neck else "body"
    wires.append(Wire("display cable", [(hl, (z.oled.x - 3, 0, z.hz - 12)), (hl, (z.hb - 9, 8, z.hz - 10)), ("body", (24, 12, z.deck + 3)), ("body", (z.esp.x1, 6, z.esp.z + 3))], 200))
    if not s.neck:                          # two steps fall away
        for i in b.items: i.step -= 2 if i.step > 17 + BENCH else 0
    spread(b.items, L)
    m = Machine(s.name, s.title, s.blurb, items=b.items, joints=joints, wires=wires, feet=feet, steps=steps(s, z), root="body")
    q = math.radians; lift = tuck_angle(s, z)
    J = [j.name for j in joints]; zero = {j: 0.0 for j in J}; P0 = lambda **k: zero | {a: float(v) for a, v in k.items() if a in zero}
    m.stand = dict(zero)
    m.poses = dict(stand=dict(zero), lie_down=P0(**{f"{n}_knee": lift for n in L}, neck=q(-16)), look_up=P0(neck=q(18)), look_down=P0(neck=q(-16)),
                   sit=P0(rl_knee=q(50), rr_knee=q(50), rl_hip=q(20), rr_hip=q(20), neck=q(10)), wave=P0(fl_hip=q(35), fl_knee=q(62), rr_hip=q(-15), fr_hip=q(-10), neck=q(12)),
                   bow=P0(fl_knee=q(48), fr_knee=q(48), fl_hip=q(25), fr_hip=q(25), neck=q(-10)), stretch=P0(fl_hip=q(35), fr_hip=q(35), rl_hip=q(-35), rr_hip=q(-35)))
    m.remove = {"battery": dict(first=["tail", "scr_tail*"], path=[(-110, 0, 0)])}
    m.pins = dict(PINS) if s.neck else {k: v for k, v in PINS.items() if k != "neck"}
    m.nets = nets(s, L)
    wh = 7.4 * .45
    try: e = part(s.battery); wh = (e["electrical"].get("v_nom") or 7.4) * (e["electrical"].get("capacity_ah") or .45)
    except (FileNotFoundError, KeyError): pass
    m.supply = dict(v_bus=5.0, buck=s.buck_legs, battery=s.battery, battery_wh=round(wh, 2), efficiency=.88, v_batt_low=7.0, r_source=.06,
                    rails=[dict(name="legs", buck=s.buck_legs, loads={s.servo: 8}),
                           dict(name="head", buck=s.buck_head, loads=({s.servo: 1} if s.neck else {}) | {s.board: 1, "oled_096_ssd1306": 1, "imu_mpu6050": 1})])
    m.extra_parts = [(p, n, why) for p, n, why in (("wire_30awg", 2, "25 thin wires, 3.5 m in all: 12 between controller and hub, 4 to the sensor, 8 to the screen, 1 for the battery reading"), ("pin_header_36", 1, "nine rows of three pins on the servo hub"), ("cap_1000uf", 2, "servo hub: one on each 5 V rail, stops restarts when all legs push"),
                     ("resistor_100k", 1, "servo hub: battery sense, from battery + to the sense pin"), ("resistor_47k", 1, "servo hub: battery sense, from the sense pin to ground"),
                     ("cap_100nf", 1, "servo hub: battery sense, from the sense pin to ground"), ("xt30_pigtail", 1, "battery lead to the switch; you need the half that fits into the battery's plug, so hold it against the battery before you solder")) if have(p)]
    held = {"battery": "a snug bay and the tail door", "tail": "", "esp32": "rails, a stop and the clamp bar", "switch": "its own spring clips", "visor": "sits between the face and the display",
            "oled": "pressed by the face bar", "oled_glass": "glued to the display board by its maker", "buck_legs": "slot and clamp bar", "buck_head": "foam tape in its slot, under the clamp bar", "imu": "foam tape in its tray"}
    held |= {f"pad_{n}": "its own adhesive, in a recess" for n in L}; held.pop("tail")
    bench = ["head", "visor", "oled", "oled_glass", "face_bar", "neck"] + [i.name for i in b.items if i.name.startswith(("scr_face_", "scr_head_"))]
    m.meta = dict(held_by=held, subassemblies={"head": dict(items=bench, step=(18 if s.neck else 16) + BENCH, insert=[(0, 8, 45), (0, 8, 0)] if s.neck else [(0, 0, 50)])}, wire_mass_g=18.0, imu_pos=(z.imu.x, z.imu.y, z.imu.z), imu_axes="+x+y+z", root_origin=(0, 0, 0), accent=s.color_accent, foot_mu=.8, face=s.face, skin=s.skin,
                  screen=dict(item="oled_glass", active=(z.oled.aw, z.oled.ah), centre=(z.oled.front, 0, z.hz + z.oled.vz)),
                  tools=["The charger and the USB-C cable in the parts table are tools: you keep them for the next robot. Better than the listed charger is one that can be set to 0.45 A.", "A 2 mm drill bit, turned by hand, only for holes that a screw should pass through freely, never for the holes it bites into; and a 1.5 or 1.6 mm one for the holes in the servo horns.",
                         "PETG filament, not PLA, for every part and for the gauge. The parts hold servos that can reach 55 degrees C, and PLA goes soft at 55 to 60.",
                         "Soldering iron and solder: the hub board, the switch, the converters, the display and the motion sensor need joints.", "A multimeter, to check 5 V and the polarity before the first servo is plugged in.",
                         "Nothing to buy for the horns: a servo's bag normally holds a single-arm horn. Look in the first bag before you print. The bag's own short middle screw is not used: the 6 mm one from the list goes through the leg as well."],
                  warnings=["LiPo batteries can burn. Charge on a hard surface with a balance charger, never inside the robot, and stop using one that is swollen or below 6.4 V.",
                            "Never power the servos from the USB plug. Use the battery."], after=after(s))
    m.spec = {"walks": dict(value="1 m on a hard floor", test="100 randomised runs in MuJoCo"), "mass_g": dict(value=round(m.total_mass()), limit=480, test="sum of CAD volumes and part records"),
              "belly_clear_mm": dict(value=round(z.floor0, 1), limit=12, test="CAD, standing pose"), "foot_lift_mm": dict(value=round(foot_lift(s, z, q(65)), 1), limit=15, test="forward kinematics at the knee limit"),
              "hip_swing_deg": dict(value=45, test="collision sweep of every pair of links"), "size_mm": dict(value=size(m), test="CAD bounds, standing"),
              "battery_change": dict(value="2 screws, legs stay on", test="removal path in the fit check"), "supply_margin": dict(value=1.25, test="forge.power, all servos stalled")}
    for i in m.items:
        if i.name.startswith("horn_") and i.name.endswith("_hip"): i.step = 5.6 + BENCH
    m.meta["drawings"] = {2: hub_svg()}; m.meta["rest"] = "Walk about 4 minutes, then let it rest for 10: the motors get hot."
    number(m); return m


def spread(items, L):
    """The exploded picture: layers go up, legs go out, the head comes apart forwards, the battery backwards."""
    at = dict(tray=(0, 0, 0), power_clamp=(0, 0, 58), buck_legs=(0, 0, 40), buck_head=(0, 0, 40), switch=(34, 0, 0), battery=(-95, 0, 0), tail=(-150, 0, 0), deck=(0, 0, 88), servo_hub=(0, 0, 118), esp32=(-14, 0, 112),
              board_clamp=(-14, 0, 128), imu=(-10, 14, 112), shell=(0, 0, 168), crown=(0, 0, 205), servo_neck=(22, 0, 122), horn_neck=(22, 34, 122), neck=(48, 0, 122), face_bar=(76, 0, 122), oled=(92, 0, 122),
              oled_glass=(92, 0, 122), visor=(112, 0, 122), head=(138, 0, 122))
    for n, i in L.items():
        o = i.u * 62; lo = o + i.h * 46 + [0, 0, -14]
        at |= {i.hs: (0, 0, 34), f"horn_{n}_hip": tuple(o * .55 + [0, 0, 50]), f"upper_{n}": tuple(o + [0, 0, 44]), i.ks: tuple(o + i.h * 34 + [0, 0, 44]),
               f"horn_{n}_knee": tuple(o + i.h * 52 + [0, 0, 44]), f"lower_{n}": tuple(o + i.h * 68 + [0, 0, 44]), f"pad_{n}": tuple(o + i.h * 68 + [0, 0, 26])}
    for i in items:
        if isinstance(i, Screw): i.explode = tuple(np.add(at[i.joins[0]], np.asarray(i.axis) * -13.0))
        elif i.name in at: i.explode = tuple(map(float, at[i.name]))


def foot_vec(s, z): return np.array([s.splay, -(z.knee - 8.0)])      # knee axis to the centre of the contact ball, in the leg plane


def foot_lift(s, z, a):
    x, y = foot_vec(s, z); return float((x * math.sin(a) + y * math.cos(a)) - y)


def tuck_angle(s, z):
    """Knee angle at which the belly sits on the floor (or the joint limit)."""
    for a in np.radians(np.arange(5, 65, .5)):
        if foot_lift(s, z, a) >= z.floor0 + .5: return float(a)
    return math.radians(64)


def size(m):
    lo = np.min([m.mesh(i).bounds[0] for i in m.items], 0); hi = np.max([m.mesh(i).bounds[1] for i in m.items], 0); return [round(float(x)) for x in hi - lo]


def nets(s, L):
    n = [("battery.+", "switch.1", "red 22AWG"), ("switch.2", "buck_legs.IN+", "red 22AWG"), ("switch.2", "buck_head.IN+", "red 22AWG"), ("battery.-", "buck_legs.IN-", "black 22AWG"), ("battery.-", "buck_head.IN-", "black 22AWG"),
         ("buck_legs.OUT+", "servo_hub.5V legs", "red 22AWG"), ("buck_head.OUT+", "servo_hub.5V head", "orange 22AWG"), ("buck_legs.OUT-", "servo_hub.GND", "black 22AWG"), ("buck_head.OUT-", "servo_hub.GND", "black 22AWG"),
         ("servo_hub.5V head", "esp32.5V", "orange 30AWG"), ("servo_hub.GND", "esp32.GND", "black 30AWG"), ("switch.2", "resistor_100k.leg 1", "purple 30AWG"), ("resistor_100k.leg 2", "servo_hub.sense", "purple, soldered on the hub"), ("resistor_47k.leg 1", "servo_hub.sense", "purple, soldered on the hub"),
         ("resistor_47k.leg 2", "servo_hub.GND", "black, soldered on the hub"), ("cap_100nf.leg 1", "servo_hub.sense", "purple, soldered on the hub"), ("cap_100nf.leg 2", "servo_hub.GND", "black, soldered on the hub"),
         ("servo_hub.sense", f"esp32.GPIO{PINS['vbat']}", "purple 30AWG")]
    for l in L:
        for j in ("hip", "knee"): n += [(f"esp32.GPIO{PINS[f'{l}_{j}']}", f"servo_hub.{l}_{j}", "yellow 30AWG")]
    if s.neck: n.append((f"esp32.GPIO{PINS['neck']}", "servo_hub.neck", "yellow 30AWG"))
    for dev in ("oled", "imu"): n += [("esp32.3V3", f"{dev}.VCC", "red 30AWG"), ("esp32.GND", f"{dev}.GND", "black 30AWG"), (f"esp32.GPIO{PINS['sda']}", f"{dev}.SDA", "blue 30AWG"), (f"esp32.GPIO{PINS['scl']}", f"{dev}.SCL", "green 30AWG")]
    return n


def steps(s, z):
    S = [(1, "Print and test the fit gauge", "Print the file gauge.stl before anything else, in the plastic you will use for the robot. Open the first servo bag and check that it holds a horn with a single arm; the shop's page does not promise it. Turn an M2.5 x 6 mm screw from the list into the end of the servo's metal shaft by hand: it must go in easily. If it does not, that servo has another thread; ask the shop for the MG90S with an M2.5 thread, because these screws carry the legs. Try your own servo, horn, switch and one 8 mm screw in it. The servo should slide into the pocket with two dots by hand, without wobble: the parts are drawn for that one. For another pocket, change the parts first as Before you start says. The horn should drop into its slot. Then open two holes in the arm of every horn with a 1.5 or 1.6 mm drill bit, the two that sit over the holes in the gauge: a 2 mm screw driven into the small hole splits the arm. The switch should click into the square hole of the thin tab. Then print the parts.", (1, -1, .9), None),
         (2, "Solder the servo hub", "The hub is the 3 x 7 cm perfboard. Lay it down with a short edge towards you. Draw a line along the left long edge and write SIGNAL beside it. Snap the pin strip into nine pieces of three pins. Solder them across the board like the rungs of a ladder, in one column up the middle, with one empty row of holes between two rungs. Keep the four corner holes free for the screws. In every rung the pin nearest the SIGNAL line is signal, the middle one is 5 V and the last one is ground. A servo plug goes on the same way: orange or yellow wire at the SIGNAL line, red in the middle, brown or black last. Write one name beside each rung, starting with the one nearest you: fl_hip, fl_knee, fr_hip, fr_knee, rl_hip, rl_knee, rr_hip, rr_knee, neck. The first letter is front or rear, the second is the robot's own left or right. Turn the board over. Join the middle pins of the eight leg rungs with thick wire: the 5 V legs rail. The middle pin of the neck rung is the 5 V head rail and must not touch it. Join all nine ground pins with thick wire. The two big capacitors go on the same side as the pins, between the rungs and the SIGNAL edge, one near each short edge of the board. Bend their legs and lay them flat, along the long edge, clear of the corner holes. Each belongs to one 5 V rail: the leg on the striped side goes to ground, the other leg to the rail. Check this twice, a capacitor the wrong way round can burst. Between the two capacitors, solder one leg of the 100 k resistor, one leg of the 47 k resistor and one leg of the small capacitor together at one free hole, the sense point. The other legs of the 47 k resistor and the small capacitor go to ground. The other leg of the 100 k resistor stays free until step §6.1. The drawing shows both sides, hole by hole. Check with the multimeter that no two of 5 V legs, 5 V head and ground touch.", (1, -1, 1.1), "servo_hub"),
         (2, "Get the belly tray ready", "Do not drill the small screw holes of the printed parts: the screws cut their own thread in them and would not hold in a wider hole. Only where a screw should pass freely through the first part and does not, turn the 2 mm drill bit through that part by hand. Check that a servo drops into each corner of the tray without force, then take it out again.", (1, -1, .9), "tray"),
         (3, "Four hip servos", "Feed each plug through the window in its corner first, then lower the servo in with the shaft nearest the outer corner. Fix each one with two 8 mm screws. Drive them only with the servo in place and stop when the head touches the ear. Do not take them out and drive them again: there is less than 1 mm of plastic beyond the tip.", (1, -1, 1.1), "servo_fl_hip"),
         (4, "Converters and switch", "Do all soldering on the table, never in the tray: hot metal melts it. Slide a piece of heat shrink over every wire before you solder it, and shrink it over the finished joint. The big one, the leg converter, has wires; its input is the pair for the battery. The small one, the head converter, has pads with printed names: IN or VIN is its red input, GND is minus for both input and output, and OUT or VOUT gives 5 V. Set the jumper of the big converter to 5.0 V. Solder 15 cm of thick wire to each output, plus and minus. Join both minus inputs and the black wire of the XT30 lead in one joint. Join both red inputs, the thin sense wire (25 cm) and 15 cm of thick wire in a second joint. That thick wire is for switch tag 2. Stand the big converter on its edge in the slot on the left of the middle bay. Put the small one in the slot on the right, on a strip of foam tape. The XT30 plug must reach out of the back of the tray. Lead its red wire and the wire for tag 2 out through the hole in the front of the tray; make them longer if they do not reach. Solder them to the switch in front of the tray, over the table: the red XT30 wire to tag 1, the other to tag 2. It does not matter which tag you call 1. Pull the wires back in and push the switch into the hole until it clicks. The sense wire stays loose until step §6.1; put tape over its bare end.", (1, -1, 1.1), "buck_legs"),
         (5, "Clamp the converters", "Screw the bar over both converters. They must not move, and no bare wire may touch another.", (1, -1, 1.1), "power_clamp"),
         (5.1, "Wire the hub", "Battery unplugged. Lay the hub and the controller on the table beside the tray and solder there. Solder the four output wires of the converters to the hub: the big converter to 5 V legs and ground, the small one to 5 V head and ground. Solder the loose end of the sense wire to the free leg of the 100 k resistor. Solder 12 thin wires of 15 cm to the hub and 11 of them to the controller, as in the Wiring chart. The one that stays OFF the controller is its 5 V wire. Put tape over that end.", (1, -1, 1.1), "servo_hub"),
         (5.2, "Load the firmware", "No servo is plugged in yet. Load the firmware explains each part of this. Connect the controller to the computer by USB. Run: uv run python -m forge.firmware NAME --upload PORT, where PORT is the USB port that appeared when you plugged it in. Then run: arduino-cli monitor -p PORT --config baudrate=921600. Type wifi and note the name, password and address it prints. Unplug USB. Never have USB and the battery connected together. You should now see the robot's Wi-Fi name in the list on your phone the next time it has power.", (1, -1, 1.1), None),
         (5.3, "Look for a short circuit", "Everything is unplugged. Set the multimeter to its beeper and touch both contacts of the XT30 lead, first with the switch off, then with it on. It must not keep beeping. One short beep with the switch on is only the capacitors. Check that the red wire leads to the contact marked + on the plug. The robot has no fuse, so this check matters; an inline 10 A fuse in the red lead is a good extra. Switch off.", (1, -1, 1.1), "buck_legs"),
         (5.4, "First battery", "No servo is plugged in and the controller's 5 V wire is still off. Plug in the battery and switch on. Measure from ground to 5 V legs, then to 5 V head: both must show 4.9 to 5.1 V. If not, switch off, unplug and look for the fault. If they do, switch off and unplug the battery.", (1, -1, 1.1), "buck_legs"),
         (5.5, "Give the controller power", "Now solder the 5 V wire to the controller's 5V pad. Plug in the battery and switch on again. Join the robot's Wi-Fi with your phone and open the address. Compare the battery voltage it shows (the number after vbat, in the top line) with the multimeter at the battery lead. If they differ by more than 0.3 V, stop and find the bad joint at the sense point: with a wrong reading the battery protection does not work. If the app says \"No battery reading\", the same joints are to blame; the robot will not stand or walk until that is mended.", (1, -1, 1.1), "buck_legs"),
         (5.6, "Centre the hips", "Switch off, plug the four hip servos into their rungs and switch on. In the app open Trim the joints, then press Centre: each servo turns to its middle and holds. Now press a single-arm horn on each hip shaft. Look from above. On a front leg the arm points outward, ANGLE degrees away from straight ahead. On a rear leg it points outward, ANGLE degrees away from straight back.TWOTHIRDS Left and right are mirror images. The horn only fits in steps, so take the tooth nearest to that angle; Calibration corrects the rest. Switch off and unplug the battery. Unplug it every time before you solder or move a wire.", (1, -1, 1.1), "horn_fl_hip"),
         (6, "Four upper legs", "Set an upper leg over each horn so that the arm drops into its slot. The open side is the one you can push a servo into. It faces forward on a front leg and back on a rear leg. fl and rr are the same print, and so are fr and rl. Two 6 mm screws go through the leg into the horn arm. Then the M2.5 x 6 mm screw goes down the middle, through the leg and the horn, into the metal shaft of the servo. This screw carries the leg: tighten it until the leg has no play.", (1, -1, .8), "upper_fl"),
         (7, "Four knee servos", "Feed the plug through the window at the top of the leg, then push the servo in with its shaft at the bottom. Two 8 mm screws hold it. Lead its cable along the top of the leg to the middle of the body.", (1, -.7, .4), "servo_fl_knee"),
         (8, "Centre the knees", "Plug the knee servos in, plug in the battery and switch on. Choose Centre again. Press a horn on each shaft with the arm pointing straight down to the table, on the nearest tooth, the same on all four legs. Switch off and unplug the battery.", (1, -.7, .4), "horn_fl_knee"),
         (9, "Four lower legs", "Push each lower leg on sideways so that the horn arm drops into its slot. Fit two thin 6 mm screws and the thicker M2.5 screw in the middle, which carries the leg. At Centre the lower leg hangs straight down and its foot points outward.", (1, -.7, .3), "lower_fl"),
         (10, "Rubber feet", "Peel and press a rubber foot into the recess under each leg. Without them it slides instead of walking.", (1, -.8, -.5), "pad_fl"),
         (11, "The deck", "Unplug the servos from the hub. The deck has a large opening at the front left and a small one at the rear right. Turn the hub on edge. Pass the hub, then the controller, with all wires between them and the wires from the converters, up through the LARGE front opening, together. Never put one of them through each opening: they are joined, and the deck would hang in the wires. The four front servo plugs come up through the same large opening, the four rear plugs through the small one. Lay the deck on the two pillars and fix it with two 8 mm screws.", (1, -1, 1.2), "deck"),
         (12, "Boards", "Screw the servo hub to its four posts with 6 mm screws. Solder four thin wires of 10 cm to the motion sensor first, on the table. Then press it into the shallow frame at the rear left on foam tape, chip up, turned so that the X arrow printed on it points to the nose and the Y arrow to the robot's left. Cut four more thin wires of 5 cm for the display. Hold the controller above the deck with a piece of card under it. Solder to its pads 3V3, GND, SDA (GPIO11) and SCL (GPIO12) the sensor's wire and one 5 cm wire together. Twist the two bare ends first. GND already holds the wire from the hub, so solder the twisted pair beside it. Label the four loose ends and put tape over each, so that they cannot touch. Then lay the controller on its rails, USB socket on top and facing the tail. Plug each leg servo into the row with its name; the neck servo comes later.", (-1, -1, 1.3), "servo_hub"),
         (13, "Lock the controller", "Lay the small bar over the controller and tighten its two 6 mm screws.", (-1, -1, 1.3), "board_clamp"),
         (14, "Build the face", "Solder four thin wires of 20 cm to the display. Lay the face half of the head on its front. Drop in the dark visor, then the display with its pins at the bottom. Put the bar across the back and tighten its two 6 mm screws until the display just stops moving. The glass cracks if you force it.", (-1, -.6, .5), "head"),
         (15, "Join neck and face", "Still on the table: lead the display wires through the slot low in the neck. Lay the neck's round plate against the back of the face so that both outlines match, and drive four 8 mm screws from behind.", (-1, .7, .5), "neck")]
    if s.neck: S += [(16, "Neck servo", "Lower the last servo between the two posts with its shaft at the front, facing left. Two 8 mm screws go in from the left.", (.6, 1, .8), "servo_neck"),
                     (17, "Centre the neck", "Plug the neck servo in, plug in the battery and switch on. Choose Centre, then press on a single-arm horn with its arm pointing forward. Switch off and unplug the battery.", (.6, 1, .8), "horn_neck")]
    S += [(18, "Put the head on", ("Lower the head just left of the horn, then slide it to the right until the horn sits in its slot. Fit two thin 6 mm screws and the thicker M2.5 screw in the middle from the left. " if s.neck else "Stand the neck on its post and fit two 6 mm screws from above. ") + "Leave the display wires a loose bow of 3 cm behind the neck, so that it can nod. Battery unplugged, take the tape off the four loose 5 cm wires from step §13. Join each display wire to the one with the same label: VCC to 3V3, GND to GND, SDA to SDA, SCL to SCL. Slide heat shrink on first, solder with a piece of card under the joint, then shrink it. Do not solder on the clamped controller.", (.4, 1, .6), "neck"),
          (19, "Back shell", "Test everything before the shell goes on. Slide the battery into its bay from the back and plug it in. Do First power-on and Calibration now; you find them after the last step. Then switch off, unplug the battery and take it out again, so that it cannot fall out when you turn the robot over. Lower the shell over the deck, neck in the front opening. Turn the robot over and drive one 10 mm screw up through each side pillar.", (1, -1, .9), "shell"),
          (20, "Crown", "Set the crown on the shell about 3 mm too far back and push it forward until it hooks in and the edges line up. One 10 mm screw goes in from behind, in the small notch above the tail. The crown is the service hatch: open it to reach the plugs.", (-1, -.8, 1), "crown"),
          (21, "Battery", "Switch off. Slide the battery in from the back, wires last. If it rattles, stick a strip of foam tape on it.", (-1, -.8, .4), "battery"),
          (22, "Tail", "Plug the battery in, tuck the plug into the hollow of the tail, and close the bay with two 8 mm screws. These are the only two screws to undo for charging.", (-1, -.8, .3), "tail")]
    if not s.neck: S = [(n - 2 if n > 17 else n, *r) for n, *r in S]
    return [Step(n + (BENCH if k > 1 else 0), t, x.replace("NAME", s.name).replace("ANGLE", f"{s.leg_angle:.0f}").replace("TWOTHIRDS", " That is about two thirds of the way to straight sideways." if 54 <= s.leg_angle <= 66 else ""), v, f) for k, (n, t, x, v, f) in enumerate(S)]


def number(m):
    """Steps were written with keys like 6.1, so that one can be put between two others: count them 1, 2, 3 and carry items, benches and the words "step §6.1" along."""
    new = {k: i + 1 for i, k in enumerate(sorted(round(x.n, 1) for x in m.steps))}; at = lambda k: new[round(float(k), 1)]
    for x in m.steps: x.n = at(x.n); x.text = re.sub(r"§(\d+(?:\.\d+)?)", lambda q: str(at(q[1])), x.text)
    for i in m.items: i.step = at(i.step)
    for b in m.meta.get("subassemblies", {}).values(): b["step"] = at(b["step"])
    if "drawings" in m.meta: m.meta["drawings"] = {str(at(k)): v for k, v in m.meta["drawings"].items()}


def hub_svg():
    """The servo hub hole by hole, seen from above and from below: 10 x 24 holes, column 1 at the SIGNAL edge. Same positions as the solid in the model."""
    u, X0, Y0 = 13, 60, 46; W, H = 10 * u + 14, 24 * u + 14; red, org, blk, pur = "#d8322a", "#e8731f", "#22242a", "#7b46c2"; o = []
    rung = [4 + 2 * k for k in range(9)]; names = ["neck", "rr_knee", "rr_hip", "rl_knee", "rl_hip", "fr_knee", "fr_hip", "fl_knee", "fl_hip"]      # from the top of the drawing down
    def side(x0, below):
        cx = lambda c: x0 + 7 + (11 - c if below else c) * u - u / 2; cy = lambda r: Y0 + 7 + r * u - u / 2
        o.append(f'<rect x="{x0}" y="{Y0}" width="{W}" height="{H}" rx="5" fill="#dfeae2" stroke="#14523a" stroke-width="1.5"/>')
        o.extend(f'<circle cx="{cx(c):.1f}" cy="{cy(r):.1f}" r="1.9" fill="#fff" stroke="#8fae9c" stroke-width=".8"/>' for c in range(1, 11) for r in range(1, 25) if not (c in (1, 10) and r in (1, 24)))
        o.extend(f'<circle cx="{cx(c):.1f}" cy="{cy(r):.1f}" r="4.6" fill="#fff" stroke="#14523a" stroke-width="1.3"/>' for c in (1, 10) for r in (1, 24))
        return cx, cy
    txt = lambda x, y, t, a="start", c="#191b1f", w=400: o.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{a}" fill="{c}" font-weight="{w}">{t}</text>')
    cx, cy = side(X0, False); txt(X0, 18, "Step 2, from above", w=700); txt(X0, 34, "pins and capacitors on this side")
    o.append(f'<line x1="{X0 + 3}" y1="{Y0 + 4}" x2="{X0 + 3}" y2="{Y0 + H - 4}" stroke="{pur}" stroke-width="3"/><text transform="translate({X0 - 8} {Y0 + H / 2}) rotate(-90)" text-anchor="middle" font-weight="700" fill="{pur}">SIGNAL edge</text>')
    for r, n in zip(rung, names):
        o.append(f'<rect x="{cx(6) - 5.5:.1f}" y="{cy(r) - 5:.1f}" width="{2 * u + 11}" height="10" rx="2" fill="#23262d"/>'); o.extend(f'<circle cx="{cx(c):.1f}" cy="{cy(r):.1f}" r="2.6" fill="#d9b45a"/>' for c in (6, 7, 8)); txt(X0 + W + 8, cy(r) + 4, n)
    for r0, r1, leg, n in ((2, 9, 9.8, "head"), (16, 23, 15.2, "legs")):
        y0, y1 = cy(r0), cy(r1); x = cx(2); o.append(f'<rect x="{x - 7:.1f}" y="{y0:.1f}" width="{2 * u + 14}" height="{y1 - y0:.1f}" rx="5" fill="#26304a"/><rect x="{x - 7:.1f}" y="{y0:.1f}" width="8" height="{y1 - y0:.1f}" rx="3" fill="#c9cedb"/>')
        lr = 10 if n == "head" else 15; ye = y1 if n == "head" else y0; o.extend(f'<line x1="{cx(c):.1f}" y1="{ye:.1f}" x2="{cx(c):.1f}" y2="{cy(lr):.1f}" stroke="#555" stroke-width="1.6"/><circle cx="{cx(c):.1f}" cy="{cy(lr):.1f}" r="2.8" fill="#555"/>' for c in (2, 4))
        o.append(f'<text transform="translate({cx(3.35):.1f} {(y0 + y1) / 2:.1f}) rotate(-90)" text-anchor="middle" fill="#fff" font-size="9.5">{n}</text>')
    for c, t in ((6, "S"), (7, "+"), (8, "G")): txt(cx(c), cy(22) + 4, t, "middle", w=700)
    txt(X0, Y0 + H + 18, "S signal, + 5 V, G ground. The light stripe on a"); txt(X0, Y0 + H + 32, "capacitor marks its ground leg: here on the left.")
    X1 = X0 + W + 130; cx, cy = side(X1, True); txt(X1, 18, "From below", w=700); txt(X1, 34, "turned over like a page: left and right swap")
    ln = lambda pts, c, w=4.5: o.append(f'<polyline points="{" ".join(f"{cx(a):.1f},{cy(b):.1f}" for a, b in pts)}" fill="none" stroke="#fff" stroke-width="{w + 3}" stroke-linecap="round" stroke-linejoin="round"/><polyline points="{" ".join(f"{cx(a):.1f},{cy(b):.1f}" for a, b in pts)}" fill="none" stroke="{c}" stroke-width="{w}" stroke-linecap="round" stroke-linejoin="round"/>')
    ln([(7, 6), (7, 20)], red); ln([(8, 4), (8, 20)], blk); ln([(4, 15), (7, 15)], red, 3); ln([(4, 10), (5, 10), (5, 5), (7, 5), (7, 4)], org, 3)
    ln([(2, 15), (2, 17), (5, 17), (5, 21), (8, 21), (8, 20)], blk, 3); ln([(2, 10), (2, 3), (8, 3), (8, 4)], blk, 3); ln([(2, 12), (4, 12)], pur, 3); ln([(2, 13), (2, 15)], blk, 3); ln([(3, 13), (2, 13)], blk, 3)
    for c in (6, 7, 8):
        for r in rung: o.append(f'<circle cx="{cx(c):.1f}" cy="{cy(r):.1f}" r="3.2" fill="#c8ccd4" stroke="#555" stroke-width=".7"/>')
    for c, r in ((2, 10), (4, 10), (2, 15), (4, 15), (2, 12), (3, 12), (4, 12), (2, 13), (3, 13)): o.append(f'<circle cx="{cx(c):.1f}" cy="{cy(r):.1f}" r="3.2" fill="#c8ccd4" stroke="#555" stroke-width=".7"/>')
    lx = X1 + W + 12
    for y, c, t in ((4, org, "5 V head: only the neck rung"), (8, red, "5 V legs: the eight leg rungs"), (12, pur, "sense point: 100 k, 47 k and"), (13.1, None, "small capacitor meet here"), (16, blk, "ground: all nine rungs, both"), (17.1, None, "stripes, 47 k, small capacitor"), (21, None, "Red and black never touch:"), (22.1, None, "use wire with its plastic on.")):
        if c: o.append(f'<rect x="{lx}" y="{cy(y) - 7:.1f}" width="12" height="6" rx="2" fill="{c}"/>')
        txt(lx + 18, cy(y), t)
    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {lx + 195} {Y0 + H + 42}" font-family="Avenir Next,Inter,system-ui,sans-serif" font-size="11.5"><rect width="100%" height="100%" fill="#fff"/>{"".join(o)}</svg>'


def after(s):
    return [("First power-on", "Hold the robot in the air. Switch on. The joints wake one at a time and move to the standing pose; the face opens its eyes.\nIf a joint buzzes, jumps or runs to one end, switch off at once and look at that joint's plug and horn.\nIts Wi-Fi name and password are shown on the face. Join it and open the address on the screen.\nDo Calibration before the first walk. To walk, put the robot on the floor. If it is not standing, press Wake. Then put a finger on the big round pad and drag it: up is forward, down is back, left and right turn. Let go and it stops. Motors off lets all joints go limp.\nA full battery holds longer than the motors should run: let it walk for about 4 minutes, then rest for 10. The servos get hot, a weak one much hotter than the others, and hot servos soften the plastic that holds them. If a servo is too hot to touch, switch off."),
            ("Calibration", f"Set the robot on a flat table. In the app open Trim the joints and press Centre. This is the standing pose.\nLook from above: each front upper leg points outward, {s.leg_angle:.0f} degrees away from straight ahead. Each rear upper leg points outward, {s.leg_angle:.0f} degrees away from straight back. Straight out to the side would be 90. Left and right are mirror images.\nLook from the side: each lower leg hangs straight down, 0 degrees from upright. All four feet stand flat.\nPress + or - for one joint at a time until it matches, one degree for each press, then press Save. If a joint needs more than 15 degrees, take its horn off and put it back one tooth over.\nMeasure the battery at the battery lead with the multimeter and compare it with the voltage the app shows. The robot sits down by this reading. If the two are more than 0.3 V apart, do not run the robot: look for a bad joint at the sense point first. If all joints are good, change the 100 k and 47 k resistors on the hub for 1 % ones."),
            ("The battery", "When the battery is empty the robot sits down, lets its servos go limp and shows BATTERY EMPTY. Switch off and unplug the battery at once. After 30 seconds it falls asleep, but the converters and servos still draw a little, so only the switch and the plug really stop the drain. Unplug it for storage too. After charging, switch on again; a sleeping robot wakes only from a restart.\nThe listed charger gives 0.85 A, which is 1.9 times the battery's size per hour. That is faster than the usual and wears it. Never leave it alone while it charges, and charge it in a LiPo bag. A charger that can be set to 0.45 A is better.\nDo not use a battery that is swollen, dented or was run flat."),
            ("When something is wrong", "It sits down by itself and will not get up: the battery is empty. Switch off at once, unplug the battery and charge it. Left on, it is drained until it is damaged and unsafe.\nThe face says NO BATTERY READING and it will not stand or walk: a joint at the sense point on the hub is loose. Switch off, unplug, mend it, switch on and press Wake in the app.\nIt restarts when it stands up: the battery is low, or the big capacitor on the hub is missing.\nOne leg does the opposite of its twin: its plug sits in the wrong place on the hub.\nThe face stays dark: swap nothing, check the blue and green wires first.\nIt slides on the spot: the rubber feet are missing or dusty.\nA leg feels loose: tighten the middle screw of that joint, then its two arm screws.")]


def repair(s: WalkerSpec, rep: dict):
    """Turn findings into parameter changes. Returns a new spec, or None when nothing here can help.

    Every animal's own proportions (`LOOKS`, or the defaults) are proven, so sizes that take part in a finding go back to them:
    first the ones the finding points at, then, if that was not enough, all of them."""
    s = dressed(s); good = dressed(WalkerSpec(skin=s.skin)); f = WalkerSpec.__dataclass_fields__
    sizes = [n for n, x in f.items() if "lo" in x.metadata]; names = set(); fit = rep.get("fit") or {}; ch = {}
    for k in ("static", "sweep", "order", "removable", "screw_access"):
        for x in fit.get(k) or []: names |= {str(v) for q in ("a", "b", "item", "screw") for v in [x.get(q)] if v} | set(x.get("hits", {})) | set(x.get("blocked_by", {}))
    names |= {str(x.get("wire", "")) for x in fit.get("wires") or []} | {str(x.get("item", "")) for x in (rep.get("print") or {}).get("bad") or []}
    off = lambda fs: {n: getattr(good, n) for n in fs if getattr(s, n) != getattr(good, n)}
    has = lambda *w: any(k in n for n in names for k in w)
    if names:
        if has("upper_", "lower_", "knee", "hip", "pad_", "tray"): ch |= off(["body_l", "body_w", "upper", "lower", "foot_d", "splay", "leg_angle"])
        if has("head", "neck", "visor", "oled", "face"): ch |= off(["head_w", "head_h", "shell_h"])
        if has("shell", "crown", "deck", "servo_hub"): ch |= off(["shell_h", "shell_round", "body_l", "body_w"])
        ch = ch or off(sizes)
        if not ch and s.clear: ch = {"clear": 0.0}
    if any("belly" in str(x) for x in rep.get("walk") or []): ch["lower"] = min(s.lower + 2, f["lower"].metadata["hi"])
    pw = rep.get("power") or {}
    if s.neck and pw and not (pw.get("ok_converter", True) and pw.get("ok_battery", True)): ch["neck"] = False      # one servo less on the small converter
    if s.neck and not (rep.get("budget") or {}).get("ok", True): ch["neck"] = False
    ch = {k: v for k, v in ch.items() if v != getattr(s, k)}
    return replace(s, **ch) if ch else None
