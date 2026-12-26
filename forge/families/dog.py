"""Family 'dog': a small four-legged robot in the manner of Spot. Twelve servos: each leg rolls at the hip, swings at the hip
and bends at the knee. Flat body, no screen, a camera in the nose, four sensors that see the edge of the desk.

Where the proportions come from: Boston Dynamics' own numbers (1100 mm long, 500 wide, about 700 to the top of the back, hips
that roll, knees that point back). Nothing of their CAD is used; every shape here is drawn from the servo and board records.

Frames: x forward, y left, z up, mm, z = 0 at the hip axes. The design pose is the standing pose.
Stack of a leg, seen from above, outward from the body (|y|): thigh servo, thigh plate; knee servo under the thigh servo, shin plate."""
from __future__ import annotations
import math
from dataclasses import dataclass, field
from types import SimpleNamespace as NS
import numpy as np
from ..assembly import Machine, Item, Screw, Joint, Wire, Step, Foot, part
from .. import partslib as P, rules as R
from .dog_guide import steps, words, AFTER
from .solid import box, cyl, ball, rrect, supere, loft, prism, hull, union, mirror_y, put, frame, tm, CS, slab
from .walker import Build, joint_cut, joint_hardware, servo_block_cut, servo_visual, m_servo, grams, PILOT, CLR, HORN_R, STEEL, BRASS, DARK

YELLOW, BLACK, PCB = "#f5c211", "#22252b", "#17508c"
LEGS = dict(fl=(1, 1), fr=(1, -1), rl=(-1, 1), rr=(-1, -1))


@dataclass
class DogSpec:
    name: str = "spot"
    title: str = "Spot Mini"
    blurb: str = "A desk-sized robot dog with a camera for a face."
    servo: str = "mg90s"
    thigh: float = 52.0
    shin: float = 54.0
    lean: float = 36.0                # degrees the thigh points back, standing; the shin points forward to put the foot under the hip
    hip_x: float = 62.5               # hip swing axis from the middle
    hip_y: float = 12.6               # hip roll axis from the middle
    skin: str = YELLOW
    dark: str = BLACK


def layout(s):
    d, h = P.servo_dims(s.servo), P.horn_dims(s.servo); z = NS(d=d)
    z.top = P.servo_top(s.servo); z.pc = R.GAP["snug"] + R.PROCESS_ERR["pocket"]
    z.horn = z.top + max(.5, d["spline_h"] - h["engage"]); z.htop = z.horn + h["hub_h"]; z.arm = z.htop - h["rise"] - h["arm_t"]
    z.pl0, z.pl1, z.web = z.top + 2.1, z.arm + h["arm_t"] + 3.5, 1.8
    z.off = d["L"] / 2 - d["off"]; z.deep = d["below"] + .6; z.halfL = d["hole"] / 2 + 3.2; z.halfW = d["W"] / 2 + z.pc + 2.1
    z.a = math.radians(s.lean); z.b = math.asin(s.thigh * math.sin(z.a) / s.shin)
    z.td = np.array([-math.sin(z.a), 0, -math.cos(z.a)]); z.sd = np.array([math.sin(z.b), 0, -math.cos(z.b)])
    z.ye = s.hip_y + 11.9; z.yk = z.ye + 10.0                       # ears of the thigh servo and of the knee servo
    z.xe = s.hip_x - z.pl1 - (d["W"] / 2 + z.pc) - 2.5; z.yc = s.hip_y + z.off                    # ears of the roll servo: the horn plate is the back wall of the thigh servo's pocket
    z.floor = -(s.thigh * math.cos(z.a) + s.shin * math.cos(z.b)) ; z.foot_y = z.yk + (z.pl0 + z.pl1) / 2
    z.belly = -13.0; z.deck = 11.0; z.over = 19.5; z.roof = 43.0; z.nose = s.hip_x + 29.0; z.hw = 30.0
    return z


# ---------------------------------------------------------------- legs, drawn for the front left; the others are mirrored
def hip_shape(s, z):
    """Carries the thigh servo; hangs on the roll servo's horn. World frame, front left."""
    d = z.d; X = s.hip_x; T = frame((X, z.ye, 0), (-1, 0, 0), (0, 1, 0))
    c = X + z.off; x0 = z.xe + z.pl0; x1 = c + z.halfL; y0 = z.ye - z.deep - 2.4
    body = put(prism(rrect(x1 - x0, 2 * z.halfW, 3.4), 0, z.ye - y0, 1.2, .6), frame(((x0 + x1) / 2, y0, 0), (1, 0, 0), (0, 1, 0)))
    Tr = frame((z.xe, s.hip_y, 0), (0, 0, -1), (1, 0, 0))                # roll servo, horn arm down
    plate = put(prism(rrect(30, 2 * z.halfW, 5), z.pl0, z.pl1, .6, 0), Tr @ frame((5.2, 0, 0)))
    b = body + plate
    b = b - put(servo_block_cut(z, d, 0, 0), T) - put(joint_cut(s, z, s.servo), Tr)
    b = b - box(c - 6, c + 6, z.ye - z.deep + 1.5, z.ye - 9.5, -20, -z.halfW + 3)                                  # the lead leaves downward ... and
    b = b - box(z.xe + z.pl1 - .1, x1 + 5, z.ye - z.deep + 1.0, z.ye - 9.0, z.halfW - 3.0, 20) ^ box(-200, 200, -200, 200, -30, 30)
    ch = R.driver_channel_d("M2.5") / 2
    b = b - cyl((z.xe + z.htop + z.web, s.hip_y, 0), (1, 0, 0), ch, 60)                                             # a screwdriver reaches the horn through the empty pocket
    for r in HORN_R: b = b - cyl((z.xe + z.pl1, s.hip_y, -r), (1, 0, 0), 2.5, 60)
    return b, T, Tr


def thigh_shape(s, z):
    """In the leg plane: X down the thigh from the hip axis, Z outward (world |y|)."""
    d = z.d; e = z.ye; W = z.halfW; c = s.thigh - z.off; bx0, bx1 = c - z.halfL, c + z.halfL; yb = z.yk - z.deep - 2.4
    blk = prism(rrect(bx1 - bx0, 2 * W, 5.0), yb, z.yk, 1.4, .5).translate((c, 0, 0))
    hub = prism(supere(11.5, 11.5, 2, 64), e + z.pl0, e + z.pl1, .8, 0)
    arm = hull(hub, prism(rrect(6, 2 * W, 2.4), e + z.pl0, e + z.pl1, .8, 0).translate((bx0 + 1.6, 0, 0)))
    tie = prism(rrect(4.4, 2 * W, 1.6), yb + 6, e + z.pl1).translate((bx0 + .9, 0, 0))
    # a cowl round the knee servo's turret side, as on the original, stiffens the thin plate
    cowl = hull(prism(rrect(5, 2 * W, 2.0), z.yk - 1, e + z.pl1, 0, .8).translate((bx0 + 2.2, 0, 0)), prism(rrect(2, 2 * W, .8), z.yk - 1, z.yk + .01).translate((bx0 + 9.2, 0, 0)))
    t = blk + arm + tie + (cowl - box(bx0 + 3.0, 200, -W + 1.8, W - 1.8, z.yk, 200))
    kn = frame((s.thigh, 0, z.yk)); t = t - put(servo_block_cut(z, d, 0, 0), kn) - put(joint_cut(s, z, s.servo), frame((0, 0, e)))
    t = t - box(s.thigh - d["L"] + d["off"] - 5.6, bx1 - 3, -4.3, 4.3, yb + 2.4, z.yk - 9.4)              # channel for the lead at both ends inside
    t = t - box(bx0 - 3, bx0 + 6, -4.3, 4.3, yb + 2.4, z.yk - 9.4)                                         # and out toward the hip
    t = t - cyl((s.thigh, 0, z.yk - .5), (0, 0, 1), 0.01, .01)
    return t, kn


CAP = dict(id=8.0, od=10.6, l=12.0)     # soft round cap pushed over the end of the shin
def shin_shape(s, z):
    """X down the shin from the knee axis, Z outward."""
    a, b = z.yk + z.pl0, z.yk + z.pl1; m = (a + b) / 2; L = s.shin - CAP["od"] / 2
    hub = prism(supere(10.5, 10.5, 2, 64), a, b, 0, .8)
    bar = hull(prism(rrect(2, 15, .9), a, b, .4, .8).translate((14, 0, 0)), prism(rrect(2, 9.6, .9), m - 3.6, m + 3.6, .8, .8).translate((L - 13, 0, 0)))
    peg = cyl((L - 14, 0, m), (1, 0, 0), CAP["id"] / 2 + .05, 14 + 3.4)
    t = hull(hub, prism(rrect(2, 15, .9), a, b, .4, .8).translate((14, 0, 0))) + bar + peg
    t = t - put(joint_cut(s, z, s.servo), frame((0, 0, z.yk)))
    x1 = s.shin + CAP["od"] / 2; cap = (cyl((x1 - CAP["l"], 0, m), (1, 0, 0), CAP["od"] / 2, CAP["l"] - CAP["od"] / 2) + ball((s.shin, 0, m), CAP["od"] / 2)) - cyl((x1 - CAP["l"] - 1, 0, m), (1, 0, 0), CAP["id"] / 2 + .05, CAP["l"] + 1 - (x1 - L - 3.4))
    return t, cap, m


def legs(b, s, z):
    hip, Tt, Tr = hip_shape(s, z); th, kn = thigh_shape(s, z); sh, cap, m = shin_shape(s, z); joints, feet, info = [], [], {}
    A = frame((s.hip_x, 0, 0), z.td, (0, 1, 0)); K = np.array([s.hip_x, 0, 0]) + z.td * s.thigh; B = frame(K, z.sd, (0, 1, 0))
    for n, (sx, sy) in LEGS.items():
        # front to rear: the hip block is turned round so that its servo points to the rear; thigh and shin keep their direction
        def w(m, turn):
            if turn and sx < 0: m = m.mirror((1, 0, 0))
            elif sx < 0: m = m.translate((-2 * s.hip_x, 0, 0))
            return mirror_y(m) if sy < 0 else m
        def f(T, turn):
            T = T.copy(); S = np.diag([1, sy, 1, 1.0])
            if turn and sx < 0: S = S @ np.diag([-1, 1, 1, 1.0])
            elif sx < 0: S = S @ np.block([[np.eye(3), np.array([[-2 * s.hip_x], [0], [0]])], [np.zeros((1, 3)), np.ones((1, 1))]])
            T = S @ T; T[:3, 1] = np.cross(T[:3, 2], T[:3, 0]); return T          # servos cannot be mirrored: same axis, same case direction, right-handed
        hl, tl, sl = f"{n}_hip", f"{n}_thigh", f"{n}_shin"; TR, TT, TK = f(Tr, 1), f(Tt, 1), f(A @ kn, 0)
        r0, t0, k0 = f"servo_{n}_roll", f"servo_{n}_thigh", f"servo_{n}_knee"
        # roll servo in the body: its case runs inward, the horn arm outward
        Ts = f(frame((z.xe, s.hip_y, 0), (0, -1, 0), (1, 0, 0)), 1)
        b.add(r0, "bought", "body", put(m_servo(s.servo), Ts), 3, [(sx * 45, 0, 0)], DARK, part=s.servo, visual=servo_visual(s.servo, Ts), note="rolls a hip sideways")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_{r0}_{k}", "body", "M2x8", (Ts @ np.r_[p, 1])[:3], -Ts[:3, 2], (r0, "frame"), 3, "servo ear")
        joint_hardware(b, f"{n}_roll", TR, "body", hl, r0, f"hip_{n}", z, s.servo, 9, None)
        b.printed(f"hip_{n}", hl, w(hip, 1), 9, [(sx * 45, 0, 0)], s.dark, (0, -sy, 0), note="hip: holds the servo that swings the leg")
        b.add(t0, "bought", hl, put(m_servo(s.servo), TT), 10, [(0, sy * 50, 0)], DARK, part=s.servo, visual=servo_visual(s.servo, TT), note="swings a leg")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_{t0}_{k}", hl, "M2x8", (TT @ np.r_[p, 1])[:3], -TT[:3, 2], (t0, f"hip_{n}"), 10, "servo ear")
        TH = f(A @ frame((0, 0, z.ye)), 0); joint_hardware(b, f"{n}_thigh", TH, hl, tl, t0, f"thigh_{n}", z, s.servo, 12, None)
        b.printed(f"thigh_{n}", tl, w(put(th, A), 0), 12, [(0, sy * 50, 0)], s.skin, (0, sy, 0), note="upper leg: holds the knee servo")
        b.add(k0, "bought", tl, put(m_servo(s.servo), TK), 13, [(0, sy * 50, 0)], DARK, part=s.servo, visual=servo_visual(s.servo, TK), note="bends a knee")
        for k, p in enumerate(P.servo_screw_points(s.servo)): b.screw(f"scr_{k0}_{k}", tl, "M2x8", (TK @ np.r_[p, 1])[:3], -TK[:3, 2], (k0, f"thigh_{n}"), 13, "servo ear")
        TS = f(B @ frame((0, 0, z.yk)), 0); joint_hardware(b, f"{n}_knee", TS, tl, sl, k0, f"shin_{n}", z, s.servo, 14, None)
        b.printed(f"shin_{n}", sl, w(put(sh, B), 0), 14, [(0, sy * 45, 0)], s.dark, (0, -sy, 0), note="lower leg")
        b.add(f"cap_{n}", "bought", sl, w(put(cap, B), 0), 15, [tuple(z.sd * 30)], "#0e0f12", part="rubber_cap_8mm", look="rubber", touches={f"shin_{n}": 25.0}, note="rubber foot, pushed on")
        o = np.array([sx * s.hip_x, sy * z.ye, 0.0]); kp = np.array([sx * s.hip_x, sy * z.yk, 0]) + z.td * s.thigh; q = math.radians
        joints += [Joint(f"{n}_roll", "body", hl, (sx * z.xe, sy * s.hip_y, 0), (sy, 0, 0), -q(12), q(20), servo=r0, part=s.servo, sign=1 if sx * sy > 0 else -1),       # + = foot outward
                   Joint(f"{n}_thigh", hl, tl, tuple(o), (0, -1, 0), -q(14 if sx > 0 else 45), q(60 if sx > 0 else 32), servo=t0, part=s.servo, sign=-sy),                                                     # + = foot forward
                   Joint(f"{n}_knee", tl, sl, tuple(kp), (0, -1, 0), -q(30), q(62), servo=k0, part=s.servo, sign=-sy)]                                                        # + = folds
        c = np.array([sx * s.hip_x, sy * m, 0]) + z.td * s.thigh + z.sd * s.shin; feet.append(Foot(sl, tuple(c), CAP["od"] / 2))
        info[n] = NS(sx=sx, sy=sy, hip=hl, thigh=tl, shin=sl, TR=TR, TS=Ts, TT=TT, TK=TK, foot=c)
    return joints, feet, info


# ---------------------------------------------------------------- body
TRAY0, TRAY1, ROOF = 22.8, 25.2, 52.0          # tray that carries the electronics, and the top of the back
BAT = NS(x=31.2, y0=-17.0, y1=17.0, z0=8.8)    # battery lies across the roll servos and slides out to the right


def tray_x(sx, sy): return -39.0 if sx < 0 and sy < 0 else sx * 34.8        # one tray screw steps aside for the servo board
def chassis(b, s, z):
    d = z.d; yo = z.yc + z.halfL; z0 = z.belly + .6
    f = box(-z.xe, z.xe, -26, 26, z0, z0 + 2.4)
    beam = box(z.xe - z.deep - 2.4, z.xe, -yo, yo, z0, z.halfW)
    wall = hull(box(z.xe - 2.4, z.xe, -29, 29, z.halfW - 1, z.halfW), box(z.xe - 3.4, z.xe + 1.6, -29, 29, z.halfW + 4, TRAY0))
    post = union(hull(box(31.6, z.xe, *sorted((sy * 20, sy * 29.5)), z.halfW - 1, z.halfW), box(31.6, 41.4, *sorted((sy * 20, sy * 29.5)), z.halfW + 5.5, TRAY0)) for sy in (1, -1))
    half = beam + (wall - box(0, 31.6, -100, 100, 0, 100)) + post
    f = f + half + half.mirror((1, 0, 0))
    f = f + box(-31.6, 31.6, BAT.y1, BAT.y1 + .9, z.halfW - 1.0, TRAY0) - box(-z.xe + z.deep + 2.4, z.xe - z.deep - 2.4, 0, 40, 0, TRAY0 + 1)      # left side: a stop for the battery
    for sy in (1, -1): f = f + box(-14.5, 14.5, *sorted((sy * 24.2, sy * 26)), z0, -4.0)
    for sx in (1, -1):
        for sy in (1, -1): f = f - put(servo_block_cut(z, d, 0, 0), frame((sx * z.xe, sy * s.hip_y, 0), (0, -sy, 0), (sx, 0, 0)))
        for sy in (1, -1): f = f - box(*sorted((sx * 10, sx * (z.xe - 9.0))), *sorted((sy * (s.hip_y - 8.0), sy * (s.hip_y - 12.0))), -4.3, 4.3) - box(*sorted((sx * 10, sx * (z.xe - 9.0))), *sorted((sy * (z.yc + 11), sy * (z.yc + 14))), -4.3, 4.3)       # leads of the servos, whichever end they leave
        for sy in (1, -1): f = f - cyl((tray_x(sx, sy), sy * 25.2, TRAY0 - 9), (0, 0, 1), PILOT, 12) - cyl((sx * 35.6, sy * 30, 12.4), (0, -sy, 0), PILOT, 7.2)
    for sx in (1, -1): f = f - put(prism([(0, 0), (12, 0), (12, 9.5)], -60, 60), frame((sx * (z.xe - 11), 0, z0 - .8), (sx, 0, 0), (0, -sx, 0)))      # room for the upper legs swinging back
    for sx in (1, -1): f = f - box(*sorted((sx * 16.8, sx * 24.2)), -4.3, 4.3, -4.3, 12) - box(*sorted((sx * 16.8, sx * 24.2)), -4.3, 31, 6.3, 9.4)      # the hip leads come up the middle and run under the battery to the left
    # a waist on the belly, air for the converter, and two hooks for a tie
    for x in (-8, -4, 0, 4, 8): f = f - prism(rrect(2.2, 34, 1.05) + [x, 0], z0 - 1, z0 + 5)
    f = f ^ prism(rrect(2 * 41.4, 2 * yo, 4), z0, TRAY0, 1.4, 0)
    b.printed("frame", "body", f, 2, [(0, 0, -60)], s.dark, (0, 0, 1), note="chassis: four roll servos, converter below, battery on top")
    # converter flat on the floor, across the robot
    k = P.D("bec_8a", "l", 48), P.D("bec_8a", "w", 22), P.D("bec_8a", "h", 7); g = slab(k[1], k[0], k[2], 1.2, .3, .3, (0, 0, z0 + 2.5))
    b.add("buck", "bought", "body", g, 4, [(0, 0, 60)], "#23252b", part="bec_8a", look="plastic", note="makes 5 volts for everything",
          visual=[(tm(g), "#23252b", "plastic"), (tm(slab(k[1] * .55, k[0] * .6, k[2] + .1, .6, 0, 0, (0, 0, z0 + 2.5))), "#e8b02c", "plastic")])
    B = part("battery_2s_650")["dims_mm"]; g = slab(B["l"], B["w"], B["h"], 2.4, 1.2, 1.2, (0, 0, BAT.z0))
    b.add("battery", "bought", "body", g, 24, [(0, -90, 0)], "#2558b8", part="battery_2s_650", look="battery", note="two-cell LiPo, slides out of the right side",
          visual=[(tm(g), "#2558b8", "battery"), (tm(slab(B["l"] * .6, B["w"] * .6, B["h"] + .1, .6, 0, 0, (0, 0, BAT.z0))), "#f4f4f0", "plastic")])
    # two equal covers: the battery door on the right, the fuse cover on the left
    for n, sy, st, note in (("door", -1, 25, "battery door"), ("cover", 1, 21, "cover over the fuse")):
        dr = put(prism(rrect(79, 13.4, 3), 0, 2.4, 0, .8), frame((0, sy * 29.6, 15.8), (1, 0, 0), (0, sy, 0)))
        for sx in (1, -1): dr = dr - cyl((sx * 35.6, sy * 28, 12.4), (0, sy, 0), CLR, 9)
        b.printed(n, "body", dr, st, [(0, sy * 45, 0)], s.skin, (0, sy, 0), note=note)
        for k, sx in enumerate((1, -1)): b.screw(f"scr_{n}_{k}", "body", "M2x8", (sx * 35.6, sy * 32.0, 12.4), (0, -sy, 0), (n, "frame"), st, note)
    f = slab(14, 40, 10, 3, .6, .6, (-4.2, .8, -2.3)); cap = slab(14.4, 13, 10.3, 3, .6, .6, (-4.2, 8, -2.4))
    b.add("fuse", "bought", "body", f, 5, [(0, 0, 60)], DARK, part="fuse_10a", look="rubber", note="10 A fuse: opens the circuit if a wire is ever pinched", visual=[(tm(f), "#16181c", "rubber"), (tm(cap), "#2a2d33", "rubber")])
    g = slab(24, 10.2, 5.2, 1, .3, .3, (0, -25.5, .8)); b.add("plug", "bought", "body", g, 24, [(0, -60, 0)], "#f2b632", part="xt30_lead", flex=True, note="the plug you open to charge", visual=[(tm(slab(11.6, 10.2, 5.2, 1, .3, .3, (sx * 6.2, -25.5, .8))), "#f2b632", "plastic") for sx in (1, -1)])
    z.plug = (0, -25.5, 3.4); return z0


NUTS = dict(nut_battery=-12.75, nut_switch=-4.25, nut_plus=4.25, nut_minus=12.75)     # x of the four lever nuts, standing in one row, holes up
def tray(b, s, z):
    T0, T1 = TRAY0, TRAY1; xf, xr = z.nose - 4, -92.4; hw = z.hw - 2.2
    t = prism(rrect(xf - xr, 2 * hw, 8) + [(xf + xr) / 2, 0], T0, T1, .5, 0)
    for sx in (1, -1):
        for sy in (1, -1):
            t = t - cyl((tray_x(sx, sy), sy * 25.2, T0 - 1), (0, 0, 1), CLR, 20)
            x = LUG[sx]; t = t + box(x - 3.4, x + 3.4, *sorted((sy * (hw - 9), sy * hw)), T0, T1 + 3.4) - cyl((x, sy * (hw + 1), T0 + 3.0), (0, -sy, 0), PILOT, 8.6)      # side screws of the shell
            if sy > 0: t = t - prism(rrect(12, 12, 3) + [sx * 26, 20.4], T0 - 1, T1 + 1)      # left only: on the right the battery slides out
                                                # leads and thick wires come up here
            t = t - prism(rrect(12, 7, 3) + [50 if sx > 0 else -62, sy * 14], T0 - 1, T1 + 1)                               # and the leads of the legs here
    # servo board on four posts
    H = NS(x=-7.2, y=-13.0, z=T1 + 3.0); z.pca = H; hp = [(H.x + i * 27.95, H.y + j * 9.5) for i in (1, -1) for j in (1, -1)]
    for x, y in hp: t = t + cyl((x, y, T1 - .1), (0, 0, 1), 2.5, H.z - T1 + .1) - cyl((x, y, T0 - .5), (0, 0, 1), PILOT, 12) - box(H.x - 31.6, H.x + 31.6, H.y - 13.1, H.y + 13.1, H.z, H.z + 9)
    # motion sensor and battery reader sit in shallow frames on foam tape; a cradle for the lever nuts
    I = NS(x=39.6, y=0.0, z=T1 + 1.2); z.imu = I; Vm = NS(x=-47.4, y=0.0, z=T1 + 1.2); z.volt = Vm
    for c, l, w in ((I, 21, 16), (Vm, 13, 25)): t = t + prism(rrect(l + 3.6, min(w + 3.6, 31), 2) + [c.x, c.y], T1 - .1, T1 + 2.6) - prism(rrect(l + 1.0, w + 1.0, .8) + [c.x, c.y], T1, T1 + 9)
    t = t + box(-18.8, 18.8, 6.8, hw, T1 - .1, T1 + 7) - box(-17.2, 17.2, 8.2, 60, T1, T1 + 9)
    for n, (sx, sy) in LEGS.items():                         # each edge sensor lies flat on two posts; its lamps, bent down, look through a slanted hole
        E = eye_frame(s, z, sx, sy); p = E[:3, 3]; u = E[:3, 0]
        for k in (3.0, -9.0): c = p + u * k; t = t + cyl((c[0], c[1], T1 - .1), (0, 0, 1), 3.0, p[2] - T1 + .1)
        c = p + u * 3; t = t - cyl((c[0], c[1], T0 - .5), (0, 0, 1), PILOT, 12) - put(box(12, 29.5, -7.5, 7.5, -.3, 8), E)
        way, at = lamps(sx, sy)
        for a in at: a = a + way * 4.0; t = t - put(cyl(tuple(a), tuple(way), 3.0, 14), E) - put(cyl(tuple(a), tuple(-way), 3.0, 6), E)
        b.screw(f"scr_eye_{n}", "body", "M2x8", (c[0], c[1], p[2] + 1.4), (0, 0, -1), (f"eye_{n}", "tray"), 9, "edge sensor")
    # bracket for the brain: it stands upright so that the camera looks ahead
    X = NS(l=21.0, w=17.8, h=15.0, x=z.nose - 5.0, z=T1 + 12.6); z.xiao = X
    for sy in (1, -1): t = t + (box(X.x - X.h + .4, X.x - X.h + 6.4, *sorted((sy * (X.w / 2 + .25), sy * (X.w / 2 + 2.2))), T1 - .1, X.z + 6) + box(X.x - X.h - 1.5, X.x - X.h - .1, *sorted((sy * (X.w / 2 - .9), sy * (X.w / 2 + 2.2))), T1 - .1, X.z + 6))
    t = t + box(X.x - X.h - 1.5, X.x - X.h + 6.4, -X.w / 2 - 2.2, X.w / 2 + 2.2, T1 - .1, X.z - X.l / 2 - .2) - box(X.x - X.h - 3, X.x - X.h - .1, -10.2, 10.2, X.z - X.l / 2 - .2, 60)
    b.printed("tray", "body", t, 5, [(0, 0, 60)], s.dark, (0, 0, 1), note="tray for the electronics")
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))): b.screw(f"scr_tray_{k}", "body", "M2x10", (tray_x(sx, sy), sy * 25.2, T1), (0, 0, -1), ("tray", "frame"), 5, "tray to frame")
    # ---- boards
    g = slab(62.5, 25.4, 1.6, 1.5, 0, 0, (H.x, H.y, H.z))
    for x, y in hp: g = g - cyl((x, y, 0), (0, 0, 1), 1.3, 300)
    zt = H.z + 1.6; cols = [H.x - 24.1 + 2.54 * (k + (k // 4) * 1.0) + 1.2 for k in range(16)]; z.pcx = cols
    blk = union(box(cols[4 * g4] - 1.25, cols[4 * g4 + 3] + 1.25, H.y - 11.6, H.y - 4.0, zt, zt + 2.5) for g4 in range(4)); pins = union(cyl((x, H.y - 10.4 + 2.54 * r, zt), (0, 0, 1), .32, 8.4, seg=6) for x in cols for r in range(3))
    term = box(H.x - 4.0, H.x + 4.0, H.y + 4.6, H.y + 12.0, zt, zt + 8.6); side = union(box(H.x + sx * 29.8 - 1.25, H.x + sx * 29.8 + 1.25, H.y - 7.6, H.y + 7.6, zt, zt + 2.5) for sx in (1, -1)); chip = slab(9.7, 4.4, 1, .2, 0, 0, (H.x + 12, H.y + 2.6, zt))
    spin = union(cyl((H.x + sx * 29.8, H.y - 6.35 + 2.54 * r, zt), (0, 0, 1), .32, 8.4, seg=6) for sx in (1, -1) for r in range(6))
    b.add("driver", "bought", "body", g + blk + term + side + chip, 6, [(0, 0, 45)], PCB, part="pca9685_ready", look="pcb", note="servo board: every servo plugs in here",
          visual=[(tm(g), PCB, "pcb"), (tm(blk + side), DARK, "plastic"), (tm(pins + spin), BRASS, "metal"), (tm(term), "#2f7d4f", "plastic"), (tm(chip), "#0b0c0e", "plastic")])
    for k, (x, y) in enumerate(hp): b.screw(f"scr_driver_{k}", "body", "M2x6", (x, y, zt), (0, 0, -1), ("driver", "tray"), 6, "servo board")
    g = slab(21, 16, 1.6, 1, 0, 0, (I.x, I.y, I.z)); ch = slab(4, 4, .9, .2, 0, 0, (I.x, I.y, I.z + 1.6)); hd = box(I.x - 10.2, I.x + 10.2, I.y + 5.2, I.y + 7.7, I.z + 1.6, I.z + 4.1); pn = union(cyl((I.x - 8.89 + 2.54 * k, I.y + 6.45, I.z + 1.6), (0, 0, 1), .32, 8.4, seg=6) for k in range(8))
    b.add("imu", "bought", "body", g + ch + hd, 7, [(0, 0, 40)], "#1f4fa0", part="imu_ready", look="pcb", note="feels tilt and turning", visual=[(tm(g), "#1f4fa0", "pcb"), (tm(ch), "#0b0c0e", "plastic"), (tm(hd), DARK, "plastic"), (tm(pn), BRASS, "metal")])
    V = Vm; g = slab(13, 25, 1.6, .6, 0, 0, (V.x, V.y, V.z)); tb = box(V.x - 5.2, V.x + 5.2, V.y - 12, V.y - 4.4, V.z + 1.6, V.z + 11.6); hd = box(V.x - 3.8, V.x + 3.8, V.y + 9, V.y + 11.5, V.z + 1.6, V.z + 4.1); pn = union(cyl((V.x - 2.54 + 2.54 * k, V.y + 10.2, V.z + 1.6), (0, 0, 1), .32, 8.4, seg=6) for k in range(3))
    b.add("sense", "bought", "body", g + tb + hd, 7, [(0, 0, 40)], "#b3322c", part="volt_25", look="pcb", note="lets the brain read the battery", visual=[(tm(g), "#b3322c", "pcb"), (tm(tb), "#2c57b0", "plastic"), (tm(hd), DARK, "plastic"), (tm(pn), BRASS, "metal")])
    # the brain, upright: board at the back, camera looking ahead
    XT = frame((X.x - X.h, 0, X.z), (0, 0, 1), (1, 0, 0)); q = lambda m: put(m, XT)
    pcb = q(slab(X.l, X.w, 1.2, 1.6, 0, 0, (0, 0, 0))); up = q(slab(X.l, X.w, 1.0, 1.6, 0, 0, (0, 0, 7.6))); can = q(slab(11, 11, 2.0, .6, 0, 0, (2, 0, 1.2))); mid = q(slab(5, 14, 6.5, .4, 0, 0, (-6, 0, 1.2))); usb = q(slab(7.4, 9, 3.2, 1.2, 0, 0, (X.l / 2 - 3.4, 0, 1.2))); cam = q(slab(8.5, 8.5, 4.4, .8, .1, .3, (-3.2, 0, 8.6))); lens = q(cyl((-3.2, 0, 13.0), (0, 0, 1), 3.4, 2.0)); eye = q(cyl((-3.2, 0, 14.95), (0, 0, 1), 2.0, .1))
    sock = q(union(slab(17.8, 2.5, 2.5, .2, 0, 0, (0, sy * 7.6, -2.5)) for sy in (1, -1))); xp = q(union(cyl((-7.62 + 2.54 * k, sy * 7.6, -2.5), (0, 0, -1), .32, 6, seg=6) for sy in (1, -1) for k in range(7)))
    z.cam = tuple((XT @ np.array([-3.2, 0, 15.0, 1]))[:3]); z.XT = XT
    b.add("brain", "bought", "body", pcb + up + can + mid + usb + cam + lens + sock, 8, [(0, 0, 45)], "#15171b", part="xiao_s3_sense", look="pcb", note="the brain, with the camera on it",
          visual=[(tm(pcb + up), "#15171b", "pcb"), (tm(can + usb), STEEL, "metal"), (tm(mid + sock), DARK, "plastic"), (tm(xp), BRASS, "metal"), (tm(cam), "#0c0d10", "plastic"), (tm(lens), "#1a1c22", "plastic"), (tm(eye), "#31456f", "glass")])
    z.xr, z.xf = xr, xf; z.eyes = {n: eye_frame(s, z, *v) for n, v in LEGS.items()}; z.pcx = cols


LUG = {1: 65.0, -1: -70.0}


def rear(b, s, z):
    """Switch in the tail, lever nuts beside the servo board."""
    zt = TRAY1; xr = z.xr
    w = NS(cw=19.2, ch=13.2, bw=21.0, bh=15.0, deep=25.0, z=39.6); z.sw = w; x = xr - 2.2
    sh = put(slab(w.bw, w.bh, 1.5, .7), frame((x, 0, w.z), (0, 1, 0), (-1, 0, 0))) + box(x - .3, x + w.deep, -w.cw / 2 + .15, w.cw / 2 - .15, w.z - w.ch / 2 + .15, w.z + w.ch / 2 - .15); rock = put(slab(w.cw - 3, w.ch - 2.4, 1.6, 1, 0, .5), frame((x - 1.2, 0, w.z), (0, 1, 0), (-1, 0, .12)))
    b.add("switch", "bought", "body", sh, 22.6, [(-45, 0, 0)], DARK, part="switch_wired", note="main switch, snaps into the tail", visual=[(tm(sh), DARK, "plastic"), (tm(rock), "#d8342b", "plastic")])
    note = dict(nut_battery="joins battery and fuse", nut_switch="joins fuse and switch", nut_plus="joins the plus wires", nut_minus="joins the minus wires")
    for n, x in NUTS.items():
        g = slab(8.3, 18.8, 18.6, 1.0, .3, .3, (x, 17.8, zt + .05)); lv = union(box(x + 3.2, x + 4.1, 17.8 + k * 5.9 - 2.5, 17.8 + k * 5.9 + 2.5, zt + 3.5, zt + 13) for k in (-1, 0, 1)); hole = union(cyl((x - .6, 17.8 + k * 5.9, zt + 18.5), (0, 0, 1), 1.9, .25) for k in (-1, 0, 1))
        b.add(n, "bought", "body", g, 20, [(0, 0, 50)], "#d9dde0", part="lever_nut_3", look="plastic", note=note[n], visual=[(tm(g), "#cfd4d8", "plastic"), (tm(lv), "#ef7d23", "plastic"), (tm(hole), "#1a1c20", "plastic")])


def lamps(sx, sy, down=52, out=55):
    """In the sensor's frame: the way both lamps look (down and to the outside, so that an edge met at an angle is seen in time; checks/c11_dog.py), and where each lamp begins, one a little ahead of the other so that they fit side by side."""
    g = sx * sy; d, o = math.radians(down), math.radians(out); return np.array([math.cos(d) * math.cos(o), g * math.cos(d) * math.sin(o), -math.sin(d)]), [np.array([23.0, 0, 2.2]) + k * 3.2 * np.array([-g * math.sin(o), math.cos(o), 0]) for k in (1, -1)]
def eyes(b, s, z):
    """Infrared sensors with their pins to the inside and their two lamps bent down over the edge of the tray."""
    for (n, (sx, sy)) in LEGS.items():
        E = eye_frame(s, z, sx, sy); q = lambda m: put(m, E)
        g = q(slab(32, 14, 1.4, .8, 0, 0, (0, 0, 0)) - cyl((3.0, 0, -1), (0, 0, 1), 1.5, 5)); ic = q(slab(5, 4, 1.4, .2, 0, 0, (-4, 0, 1.4))); pot = q(slab(6.5, 6.5, 4.4, .4, 0, 0, (-9.6, 0, 1.4)))
        way, at = lamps(sx, sy); led = [q(cyl(tuple(a), tuple(way), 2.5, 6.1) + ball(tuple(a + way * 6.1), 2.5)) for a in at]
        leg = q(union(hull(cyl((15, y + d, 1.9), (1, 0, 0), .3, .1, seg=6), cyl((18.6, y + d, 2.6), (1, 0, 0), .3, .1, seg=6)) + hull(cyl((18.6, y + d, 2.6), (1, 0, 0), .3, .1, seg=6), cyl((a[0], a[1] + d, 2.4), (1, 0, 0), .3, .1, seg=6)) for y, a in zip((3.4, -3.4), at) for d in (1.0, -1.0)))
        hd = q(slab(2.5, 7.6, 2.5, .2, 0, 0, (-14.4, 0, 1.4))); pn = q(union(cyl((-15.6, 2.54 * k, 2.65), (-1, 0, 0), .32, 6.4, seg=6) for k in (-1, 0, 1)))
        b.add(f"eye_{n}", "bought", "body", g + pot + hd + led[0] + led[1], 9, [(-sx * 8, 0, 30), (-sx * 8, 0, 9)], "#1d3f7a", part="ir_edge", look="pcb", note="sees the edge of the desk",
              visual=[(tm(g), "#1d3f7a", "pcb"), (tm(ic), "#0b0c0e", "plastic"), (tm(pot), "#2c57b0", "plastic"), (tm(led[0]), "#dfe6ee", "glass"), (tm(led[1]), "#111216", "glass"), (tm(hd), DARK, "plastic"), (tm(pn + leg), BRASS, "metal")])


CH = {f"{l}_{j}": 2 + 3 * i + k for i, l in enumerate(("rl", "rr", "fr", "fl")) for k, j in enumerate(("roll", "thigh", "knee"))}      # sockets of the servo board
XIAO = {1: "D0", 2: "D1", 3: "D2", 4: "D3", 5: "D4", 6: "D5", 43: "D6", 44: "D7", 7: "D8", 8: "D9", 9: "D10"}                            # chip pin -> what is printed on the board
PINS = dict(vbat=1, sda=5, scl=6, eye_fl=2, eye_fr=7, eye_rl=8, eye_rr=9, power_fl=3, power_fr=43, power_rl=44, power_rr=4)
EYE_GND = dict(rl=0, rr=1, fr=14, fl=15)


def pads(z, L):
    """Where every pin is: 'item.PIN' -> (link, point, the way a plug or wire comes from)."""
    p = {}; H, zt = z.pca, z.pca.z + 1.6; up = (0, 0, 1); q = lambda T, v: tuple(float(x) for x in (T @ np.r_[v, 1])[:3])
    for k, x in enumerate(z.pcx):
        for r, n in enumerate(("GND", "V+", "PWM")): p[f"driver.{n} {k}"] = ("body", (x, H.y - 10.4 + 2.54 * r, zt + 2.5), up)
    for side, sx in (("front", 1), ("back", -1)):
        for r, n in enumerate(("V+", "VCC", "SDA", "SCL", "OE", "GND")): p[f"driver.{n} {side}"] = ("body", (H.x + sx * 29.8, H.y - 6.35 + 2.54 * r, zt + 2.5), up)
    p["driver.V+ screw"] = ("body", (H.x + 2.2, H.y + 12.2, zt + 3), (0, 1, 0)); p["driver.GND screw"] = ("body", (H.x - 2.2, H.y + 12.2, zt + 3), (0, 1, 0))
    for k, n in enumerate(("VCC", "GND", "SCL", "SDA", "XDA", "XCL", "AD0", "INT")): p[f"imu.{n}"] = ("body", (z.imu.x - 8.89 + 2.54 * k, z.imu.y + 6.45, z.imu.z + 4.1), up)
    V = z.volt; p["sense.S"] = ("body", (V.x + 2.54, V.y + 10.2, V.z + 4.1), up); p["sense.VCC"] = ("body", (V.x + 2.5, V.y - 8.2, V.z + 11.6), up); p["sense.GND"] = ("body", (V.x - 2.5, V.y - 8.2, V.z + 11.6), up)
    for row, sy in (((1, 2, 3, 4, 5, 6, 43), -1), (("5V", "GND", "3V3", 9, 8, 7, 44), 1)):
        for k, n in enumerate(row): p["brain." + (f"GPIO{n}" if isinstance(n, int) else n)] = ("body", q(z.XT, (7.62 - 2.54 * k, sy * 7.6, -2.5)), (-1, 0, 0))
    for n, E in z.eyes.items():
        for k, t in enumerate(("OUT", "GND", "VCC")): p[f"eye_{n}.{t}"] = ("body", q(E, (-15.6, 2.54 * (k - 1), 2.65)), tuple(-E[:3, 0]))
    for n, x in NUTS.items():
        for k in range(3): p[f"{n}.{k + 1}"] = ("body", (x - .6, 11.9 + 5.9 * k, TRAY1 + 18.7), up)
    for t, y in (("1", 4.0), ("2", -4.0)): p[f"switch.{t}"] = ("body", (z.xr + 23.0, y, z.sw.z), (1, 0, 0))
    p |= {"fuse.1": ("body", (-4.2, 21.0, 2.7), (0, 1, 0)), "fuse.2": ("body", (-4.2, -19.4, 2.7), (0, -1, 0)), "plug.+": ("body", (12, -24, 3.4), (1, 0, 0)), "plug.-": ("body", (12, -27, 3.4), (1, 0, 0)), "battery.+": ("body", (-26, -16.5, 13), (0, -1, 0)), "battery.-": ("body", (-26, -16.5, 16), (0, -1, 0)),
          "buck.IN+": ("body", (-6, 24.2, -6.4), (0, 1, 0)), "buck.IN-": ("body", (6, 24.2, -6.4), (0, 1, 0)), "buck.OUT+": ("body", (6, -24.2, -6.4), (0, -1, 0)), "buck.OUT-": ("body", (-6, -24.2, -6.4), (0, -1, 0))}
    d = z.d
    for n, i in L.items():
        for j, T, l, e in (("roll", i.TS, "body", d["off"] + .6), ("thigh", i.TT, i.hip, d["off"] + .6), ("knee", i.TK, i.thigh, d["off"] + .6)):
            for k, t in enumerate(("GND", "V+", "PWM")): p[f"servo_{n}_{j}.{t}"] = (l, q(T, (e, 1.2 * (k - 1), 4.0 - d["below"])), tuple(T[:3, 0]))
    return p


def cables(z, L, P):
    """Every cable: its cores pin to pin, the places it is led past, and its length."""
    W = []; B = lambda *p: ("body", tuple(map(float, p))); mid = lambda t: (lambda q: (q[0][0], tuple(np.mean([x[1] for x in q], 0) + 0.0)))([P[x] for x in t])
    def cable(name, cores, via, length, d, ends, back=9.0):
        a, b_ = [c[1] for c in cores], [c[2] for c in cores]; off = lambda t: (mid(t)[0], tuple(np.add(mid(t)[1], np.multiply(P[t[0]][2], back))))
        W.append(Wire(name, [mid(a), *via, off(b_), mid(b_)], length, d, cores=[dict(color=c, awg=g, a=x, b=y) for c, x, y, g in cores], ends=ends))
    T = TRAY0; up = lambda x, y, h=20: B(x, y, TRAY1 + h)
    lead = ("built in", "servo plug")
    for n, i in L.items():
        sx, sy = i.sx, i.sy; px = 50 if sx > 0 else -62; o = lambda j: [("brown", f"servo_{n}_{j}.GND", f"driver.GND {CH[f'{n}_{j}']}", 26), ("red", f"servo_{n}_{j}.V+", f"driver.V+ {CH[f'{n}_{j}']}", 26), ("orange", f"servo_{n}_{j}.PWM", f"driver.PWM {CH[f'{n}_{j}']}", 26)]
        hole = [B(px, sy * 14, T - 2), B(px, sy * 14, TRAY1 + 1.5)]; gx = sx * (20.5 + 1.8 * sy)
        cable(f"{n} roll lead", o("roll"), [B(gx, sy * 2, 0), B(gx, 1, 7.6), B(gx, 19, 7.6), B(sx * 25, 24, 13), B(sx * 26, 20.4, T), up(sx * 26, 20.4, 3)], 250, 2.0, lead, 16)
        hp = (i.hip, (sx * (s_hx(z) - 4), sy * 9, 10.5)); hb = (i.hip, (sx * (s_hx(z) + 24.5), sy * 14, -1)); ht = (i.hip, (sx * (s_hx(z) + 20), sy * 12, 10.8)); K = L[n].TK
        th = lambda x, y, v: (i.thigh, tuple((K @ np.array([x, y, v, 1]))[:3]))
        cable(f"{n} thigh lead", o("thigh"), [hp, *hole], 250, 2.0, lead, 16)
        cable(f"{n} knee lead", o("knee"), [th(14, 0, -14), th(14, 0, -23), th(-26, 0, -23), ht, hp, *hole], 250, 2.0, lead, 16)
    lever = "bare end, 11 mm"
    cable("battery lead", [("red", "battery.+", "plug.+", 16), ("black", "battery.-", "plug.-", 16)], [B(-14, -23, 12)], 60, 4.0, ("built in", "XT30 plug"), 3)
    chan = [B(8, -17, 2), B(7, 19, 2)]; left, right = [B(-24, 24, 13), B(-26, 20.4, T), up(-26, 20.4)], [B(24, 24, 13), B(26, 20.4, T), up(26, 20.4)]
    cable("plug red", [("red", "plug.+", "nut_battery.1", 16)], [*chan, *left], 150, 2.6, ("built in", lever), 3); cable("plug black", [("black", "plug.-", "nut_minus.1", 16)], [*chan, *right], 150, 2.6, ("built in", lever), 3)
    cable("fuse first end", [("red", "fuse.1", "nut_battery.2", 16)], left, 110, 2.6, ("built in", lever), 3); cable("fuse second end", [("red", "fuse.2", "nut_switch.1", 16)], [*chan, *left], 150, 2.6, ("built in", lever), 3)
    cable("switch wire 1", [("red", "switch.1", "nut_switch.2", 18)], [up(-40, 5, 21)], 150, 2.3, ("built in", lever), 3); cable("switch wire 2", [("black", "switch.2", "nut_plus.1", 18)], [up(-40, 2, 21)], 150, 2.3, ("built in", lever), 3)
    cable("converter in, red", [("red", "buck.IN+", "nut_plus.2", 18)], left, 120, 2.3, ("built in", lever), 3); cable("converter in, black", [("black", "buck.IN-", "nut_minus.2", 18)], right, 120, 2.3, ("built in", lever), 3)
    for c, a, t in (("red", "OUT+", "V+"), ("black", "OUT-", "GND")): cable(f"converter out, {c}", [(c, f"buck.{a}", f"driver.{t} screw", 18)], [*chan, *right[:2], B(23, 14, TRAY1 + 12)], 150, 2.3, ("built in", "bare end, 6 mm"), 4)
    for c, a, t in (("red", "nut_plus.3", "VCC"), ("black", "nut_minus.3", "GND")): cable(f"battery reader, {c}", [(c, a, f"sense.{t}", 18)], [up(-20, 2, 21)], 90, 2.3, (lever, "bare end, 6 mm"), 3)
    J = ("jumper", "jumper"); G = lambda k: f"brain.GPIO{PINS[k]}"
    cable("servo board to brain", [("black", "driver.GND front", "brain.GND", 28), ("red", "driver.V+ front", "brain.5V", 28), ("orange", "driver.VCC front", "brain.3V3", 28)], [up(27, -8, 21), up(45, 0, 17)], 200, 3.0, J, 15)
    cable("data to servo board", [("blue", G("sda"), "driver.SDA front", 28), ("green", G("scl"), "driver.SCL front", 28)], [up(47, -5, 17), up(30, -10, 21)], 200, 2.4, J, 15)
    cable("motion sensor", [("orange", "driver.VCC back", "imu.VCC", 28), ("black", "driver.GND back", "imu.GND", 28), ("green", "driver.SCL back", "imu.SCL", 28), ("blue", "driver.SDA back", "imu.SDA", 28)], [up(-37, -8, 21), up(0, 4, 21)], 200, 3.0, J, 15)
    cable("battery reading", [("purple", "sense.S", G("vbat"), 28)], [up(-43, 7, 20), up(0, 3, 22), up(40, -4, 17)], 200, 1.2, J, 15)
    for n, i in L.items():
        a = [up(24 if i.sx > 0 else -30, i.sy * 15, 14)] + ([up(26, i.sy * 9, 20)] if i.sx > 0 else [up(-24, 3, 22), up(20, 2, 22)])
        cable(f"edge sensor {n}", [("yellow", f"eye_{n}.OUT", G(f"eye_{n}"), 28), ("white", f"eye_{n}.VCC", G(f"power_{n}"), 28)], [*a, up(45, i.sy * 6, 15)], 200, 2.0, J, 15)
        cable(f"edge sensor {n}, black", [("black", f"eye_{n}.GND", f"driver.GND {EYE_GND[n]}", 28)], [up(24 if i.sx > 0 else -28, i.sy * 15, 14)], 200, 1.2, J, 15)
    return W


def s_hx(z): return z.nose - 29.0


def build(s: DogSpec = None, **change) -> Machine:
    from dataclasses import replace
    s = replace(s or DogSpec(), **change); z = layout(s); b = Build(); b.material = "PETG"
    joints, feet, L = legs(b, s, z); chassis(b, s, z); tray(b, s, z); eyes(b, s, z); rear(b, s, z); shell(b, s, z)
    m = Machine(s.name, s.title, s.blurb, items=b.items, joints=joints, feet=feet); zero = {j.name: 0.0 for j in joints}; m.stand = dict(zero)
    held = {f'cap_{n}': 'pushed on tight, with a drop of glue' for n in L} | dict(buck='foam tape on the floor of the frame', battery='its bay and the battery door', fuse='foam tape, on top of the converter', plug='hangs beside the battery', imu='foam tape in its frame', sense='foam tape in its frame', brain='its slot; the back holds it down', switch='its own spring clips', face='foam tape in its recess') | {k: 'its cradle, under the back' for k in NUTS}
    m.meta = dict(z=None, held_by=held, imu_pos=(z.imu.x, z.imu.y, z.imu.z), imu_axes="+x+y+z", root_origin=(0, 0, 0), foot_mu=.8, wire_mass_g=30.0, accent=s.skin)
    m.meta.pop("z"); m._z, m._L = z, L; P = pads(z, L); m.meta["pads"] = {k: [l, [round(float(x), 2) for x in p], [round(float(x), 3) for x in d]] for k, (l, p, d) in P.items()}
    m.gait = dict(speed=.15)
    m.wires = cables(z, L, P); m.nets = [(c["a"], c["b"], f'{c["color"]} {c["awg"]}AWG') for w in m.wires for c in w.cores]
    for j in joints: j.pin = f"socket {CH[j.name]}"
    m.pins = dict(PINS) | {k: f"socket {v}" for k, v in CH.items()}
    m.meta |= dict(pin_power={f"brain.GPIO{PINS[f'power_{n}']}": f"edge sensor {n}" for n in L}, stall_guard_s=1.0, ik=dict(l1=s.thigh / 1000, l2=s.shin / 1000, a=z.a, b=z.b, d=(z.foot_y - s.hip_y) / 1000, hip_x=s.hip_x / 1000, hip_y=s.hip_y / 1000), speed=.15)
    m.supply = dict(v_bus=5.0, buck="bec_8a", battery="battery_2s_650", battery_wh=4.81, efficiency=.88, v_batt_low=7.0, r_source=.06, rails=[dict(name="all", item="buck", buck="bec_8a", loads={s.servo: 12, "xiao_s3_sense": 1, "imu_ready": 1, "pca9685_ready": 1, "ir_edge": 4})])
    m.poses = {k: pose(m.meta["ik"], **v) for k, v in POSE.items()}; number(m.items)
    m.remove = dict(battery=dict(first=["door", "scr_door*", "plug"], path=[(0, -110, 0)]))
    m.extra_parts = [("jumper_ff_20", sum(len(w.cores) for w in m.wires if w.ends[0] == "jumper"), "all thin wires; they push on"), ("wire_18awg", 1, "18 cm of it: the battery reader's red and black wire"),
                     ("foam_tape", 1, "holds the converter, fuse and small boards"), ("zip_ties", 1, "tidies the wires"), ("charger_2s", 1, "charges the battery, outside the dog"), ("lipo_bag", 1, "charge the battery in it"), ("usb_c_cable", 1, "loads the program"),
                     ("multimeter", 1, "every test in the guide"), ("wire_stripper", 1, "bares the ends of the thick wires")]
    m.meta |= dict(say=words(m, CH, XIAO, PINS), plug_in=True, flat_pose="lie_down", face=False, sag_v=.3, vbat_div=5.0, cam=dict(link="body", pos=[float(x) for x in z.cam], dir=[1, 0, 0], fov=66), edge_eyes={n: [[float(x) for x in E[:3, 3] + E[:3, :3] @ (np.mean(lamps(*LEGS[n])[1], 0) + lamps(*LEGS[n])[0] * 8)], [float(x) for x in E[:3, :3] @ lamps(*LEGS[n])[0]]] for n, E in z.eyes.items()},
                   front="Front is where the camera looks. Left and right are the dog's own, as if you sat on its back.", after=AFTER, rest="Walk about 3 minutes, then let it rest for 10: the motors get hot.", no_solder="Nothing in this robot is soldered. Every wire plugs in, clicks in or is held by a screw.",
                   tools=["Phillips PH0 and PH1 screwdrivers, a small flat one, tweezers, a 1.5 mm drill bit to turn by hand, tape, a pen, scissors, glue for rubber (contact cement or super glue), two cups and a mug. A hot glue gun is good to have.", "PETG filament, not PLA: the motors can reach 55 degrees and PLA goes soft there.", "A phone with Wi-Fi. It is the remote control."],
                   warnings=["A LiPo battery can burn. Charge it only outside the dog, in the fire-safe bag, and stay beside it. Never use one that is swollen, dented or below 6.4 V.", "Never connect the USB cable and the battery at the same time.", "Switch off and pull the yellow plug before you touch any wire."])
    m.steps = steps(m, CH)
    m.spec = dict(walks=dict(value="1 m on a hard floor", test="100 randomised runs in MuJoCo"), joints=dict(value=12, test="count"), mass_g=dict(value=round(m.total_mass()), limit=600, test="sum of CAD volumes and part records"), solder_joints=dict(value=0, test="every wire end is a plug, a lever or a screw"))
    return m


ORDER = {3: 3, 4: 3, 5: 4, 6: 5, 7: 6, 8: 6, 11: 15, 12: 16, 13: 17, 15: 20, 16: 21, 21: 7, 22: 23, 23: 24, 23.5: 24, 23.6: 24, 24: 24, 25: 25, 26: 26}      # the layers of the drawing -> the steps of the guide
def number(items):
    for i in items:
        n = i.name; k = i.step
        if n == "fuse" or n.startswith("fuse"): i.step = 4
        elif k == 9: i.step = 10 if n == "brain" else 13
        elif k == 10: i.step = 12 if "eye" in n else 14
        elif k == 14: i.step = 19 if n.startswith("horn") else 18
        elif k == 26: i.step = 25
        else: i.step = ORDER[k]


POSE = dict(stand={}, lie_down=dict(H=.050, xf=.016, xr=-.006), crouch=dict(H=.066, xf=.006), sit=dict(H=.092, Hr=.056, xf=-.012, xr=.016), bow=dict(H=.056, Hr=.093, xf=.022, xr=.004), stretch=dict(H=.090, xf=.034, xr=-.034), tall=dict(H=.0955))
def pose(ik, H=None, Hr=None, xf=0., xr=0.):
    """Joint angles that put each foot H below its hip, xf or xr ahead of it."""
    from ..train import leg_ik
    if H is None: return {f"{n}_{j}": 0.0 for n in LEGS for j in ("roll", "thigh", "knee")}
    return {f"{n}_{j}": round(float(v), 4) for n, (sx, _) in LEGS.items() for j, v in zip(("roll", "thigh", "knee"), leg_ik(ik, xf if sx > 0 else xr, ik["d"], H if sx > 0 or Hr is None else Hr))}


def shell(b, s, z):
    """The yellow back: a long box with soft edges and a dark face."""
    t = 1.8; xf, xr = z.nose, z.xr - 2.2; z0 = TRAY0 - .0; hw = z.hw
    def solid(o, zb, zt):
        r = lambda i, zz: (rrect(xf - xr - 2 * o - 2 * i, 2 * hw - 2 * o - 2 * i, max(1.5, 9.5 - o - i)) + [(xf + xr) / 2, 0], zz)
        return loft([r(0, zb), r(0, zt - 5), r(.8, zt - 2.4), r(2.4, zt - .8), r(4.4, zt)])
    sh = solid(0, z0, ROOF) - solid(t, z0 - 1, ROOF - t)
    for sx in (1, -1):
        for sy in (1, -1): sh = sh - cyl((LUG[sx], sy * (hw - 6), TRAY0 + 3.0), (0, sy, 0), CLR, 12)
    c = z.cam; sh = sh - cyl((xf - 10, c[1], c[2]), (1, 0, 0), 4.4, 20) - put(slab(z.sw.cw, z.sw.ch, 9, .4), frame((xr - 4, 0, z.sw.z), (0, 1, 0), (1, 0, 0)))
    u = z.XT[:3, 3] + [2.8, 0, 0]; sh = sh - prism(rrect(8.4, 13.4, 3.6) + [u[0], u[1]], ROOF - 6, ROOF + 2)                 # the USB cable goes in from above
    for y in (-17.5, 17.5): sh = sh - box(-66, 50, y - .7, y + .7, ROOF - .6, ROOF + 1)
    fw, fh, fz = 2 * hw - 17, 19.0, TRAY0 + 13.6; F = lambda o, x0, x1: put(prism(rrect(fw + 2 * o, fh + 2 * o, 5 + o), x0, x1), frame((0, 0, fz), (0, 1, 0), (1, 0, 0)))
    fc = F(0, xf - .8, xf + .9) - cyl((xf - 10, c[1], c[2]), (1, 0, 0), 4.4, 20); sh = sh - F(.15, xf - .8, xf + 5)
    b.printed("face", "body", fc, 22.5, [(40, 0, 0)], s.dark, (1, 0, 0), note="dark face, glued into its recess")
    b.printed("shell", "body", sh, 22, [(0, 0, 80)], s.skin, (0, 0, -1), note="the back")
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))): b.screw(f"scr_shell_{k}", "body", "M2x8", (LUG[sx], sy * hw, TRAY0 + 3.0), (0, -sy, 0), ("shell", "tray"), 23, "shell")


def eye_frame(s, z, sx, sy):
    """Edge sensor: x along the board toward the lamps and the outside, z up."""
    return frame((55.0 if sx > 0 else -61.4, sy * 19.0, TRAY1 + 4.0), (sx, 0, 0), (0, 0, 1))
