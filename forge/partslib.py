"""Solid models of bought parts, sized from parts/*.yaml. One source: change the record, the pocket moves.

Local frames
  servo   origin on the output shaft axis at the UNDERSIDE of the mounting ears; +z = out of the shaft;
          the case runs from x = +off toward -x (shaft sits near the +x end).
  board   origin at the centre of the board's bottom face, +z = component side.
  screw   origin at the underside of the head, thread runs to -z.
"""
from __future__ import annotations
from build123d import (Box, Cylinder, Cone, Sphere, Pos, Rot, Align, fillet, chamfer, Axis, Compound, Part,
                       RectangleRounded, extrude, Location, Vector, Plane, Circle, Rectangle, SlotOverall, loft)
from .assembly import part, ROOT
from .rules import SCREWS

LO = (Align.CENTER, Align.CENTER, Align.MIN)
HI = (Align.CENTER, Align.CENTER, Align.MAX)


def D(pid, name, default):
    """A size from the parts record, or the default when the record has none yet."""
    try: v = part(pid)["dims_mm"].get(name)
    except (FileNotFoundError, KeyError, TypeError): v = None
    return float(v) if v is not None else default


def servo_dims(pid="mg90s"):
    g = lambda n, d: D(pid, n, d)
    return dict(L=g("body_l", 22.8), W=g("body_w", 12.2), below=g("below_ears", 16.0), ear_t=g("ear_t", 2.5),
                ear_l=g("ear_l", 32.3), above=g("case_above_ears", 4.2), turret_d=g("turret_d", 11.8),
                turret_h=g("turret_h", 4.0), hole=g("hole_spacing", 27.8), hole_d=g("hole_d", 2.0),
                off=g("shaft_from_end", 6.0), spline_d=g("spline_d", 4.8), spline_h=g("spline_h", 3.2),
                wire_w=4.0, wire_h=1.6)


def servo(pid="mg90s"):
    """Servo body with ears, turret and spline."""
    d = servo_dims(pid); cx = d["off"] - d["L"] / 2
    s = Pos(cx, 0, -d["below"]) * Box(d["L"], d["W"], d["below"] + d["ear_t"] + d["above"], align=LO)
    ears = Pos(cx, 0, 0) * Box(d["ear_l"], d["W"], d["ear_t"], align=LO)
    for sx in (-1, 1):
        ears -= Pos(cx + sx * d["hole"] / 2, 0, 0) * Cylinder(d["hole_d"] / 2, 20)
    top = d["ear_t"] + d["above"]
    s = s + ears + Pos(0, 0, top) * Cylinder(d["turret_d"] / 2, d["turret_h"], align=LO)
    s += Pos(-d["turret_d"] / 2, 0, top) * Cylinder(2.9, d["turret_h"], align=LO)
    return s + Pos(0, 0, top + d["turret_h"]) * Cylinder(d["spline_d"] / 2, d["spline_h"], align=LO)


def servo_top(pid="mg90s"):
    """z of the turret's top face (the horn turns just above it)."""
    d = servo_dims(pid); return d["ear_t"] + d["above"] + d["turret_h"]


def servo_pocket(clear, pid="mg90s", wire_side=-1, depth=40):
    """Negative: drop a servo in from +z until the ears land. Leaves room for the lead at its far end."""
    d = servo_dims(pid); cx = d["off"] - d["L"] / 2
    p = Pos(cx, 0, -d["below"] - clear) * Box(d["L"] + 2 * clear, d["W"] + 2 * clear, depth, align=LO)
    return p + Pos(cx + wire_side * (d["L"] / 2 + 1.2), 0, -d["below"] - clear) * Box(3.4, d["wire_w"] + 1, depth, align=LO)


def servo_screw_points(pid="mg90s"):
    d = servo_dims(pid); cx = d["off"] - d["L"] / 2
    return [(cx - d["hole"] / 2, 0, d["ear_t"]), (cx + d["hole"] / 2, 0, d["ear_t"])]


def horn_dims(pid="mg90s"):
    g = lambda n, d: D(pid, n, d)
    return dict(hub_d=g("horn_hub_d", 7.0), hub_h=g("horn_hub_h", 3.8), arm_t=g("horn_arm_t", 1.5), arm_w0=g("horn_arm_w_root", 5.8),
                arm_w1=g("horn_arm_w_tip", 4.0), r1=g("horn_arm_r_single", 17.0), r2=g("horn_arm_r_double", 16.0),
                bore=g("spline_d", 4.8), engage=g("horn_engage", 2.8), rise=g("horn_hub_rise", 0.0))


def horn(kind="double", pid="mg90s"):
    """Plastic horn. Origin on the shaft axis at the horn's underside (hub end that faces the servo); the hub stands `rise` above the arms."""
    h = horn_dims(pid); z = h["hub_h"] - h["rise"] - h["arm_t"]
    s = Cylinder(h["hub_d"] / 2, h["hub_h"], align=LO)
    r = h["r1"] if kind == "single" else h["r2"]
    for sg in ([1] if kind == "single" else [1, -1]):
        a = extrude(_taper(h["arm_w0"], h["arm_w1"], r, sg), h["arm_t"])
        s += Pos(0, 0, z) * a
    s -= Cylinder(h["bore"] / 2, h["engage"], align=LO)
    return s - Cylinder(1.25, 20)


def _taper(w0, w1, r, sg, grow=0.0):
    from build123d import make_hull, Sketch
    a = Circle(w0 / 2 + grow); b = Pos(sg * (r - w1 / 2), 0) * Circle(w1 / 2 + grow)
    return make_hull((a + b).edges())


def horn_recess(clear, kind="double", pid="mg90s", depth=None):
    """Negative of a horn, open toward -z (the servo side)."""
    h = horn_dims(pid); depth = depth or h["hub_h"]
    s = Pos(0, 0, -20) * Cylinder(h["hub_d"] / 2 + clear, 20 + h["hub_h"], align=LO)
    r = h["r1"] if kind == "single" else h["r2"]
    for sg in ([1] if kind == "single" else [1, -1]):
        s += Pos(0, 0, h["hub_h"] - h["rise"] - h["arm_t"] - depth) * extrude(_taper(h["arm_w0"], h["arm_w1"], r, sg, clear), h["arm_t"] + depth)
    return s


def screw(size="M2x8", style="pan"):
    """Head up, thread to -z. Threads drawn at the major diameter."""
    M, L = size.split("x"); s = SCREWS[M]; h = s[style]
    body = Cylinder(h["head_d"] / 2, h["head_h"], align=LO)
    if style == "hex":
        from build123d import RegularPolygon
        body -= Pos(0, 0, h["head_h"] / 2) * extrude(RegularPolygon(s["d"] * .48, 6), 5)
    else:
        for a, b in ((.6, .13), (.13, .6)):
            body -= Pos(0, 0, h["head_h"]) * Box(h["head_d"] * a, h["head_d"] * b, h["head_h"] * .9)
    return body + Cylinder(s["d"] / 2, float(L), align=HI)


def board(l, w, t=1.6, h=3.0, holes=(), parts=()):
    """Generic circuit board: slab, mounting holes, component boxes [(x, y, lx, ly, h)]."""
    s = Box(l, w, t, align=LO)
    for x, y, dd in holes: s -= Pos(x, y, 0) * Cylinder(dd / 2, 10)
    for x, y, lx, ly, hh in parts: s += Pos(x, y, t) * Box(lx, ly, hh, align=LO)
    return s


def block(l, w, h, r=1.0):
    return extrude(RectangleRounded(l, w, min(r, l / 2.01, w / 2.01)), h)


def place(shape, origin, z=(0, 0, 1), x=(1, 0, 0)):
    """Put a local-frame shape into the world: its +z along z, its +x along x."""
    return Plane(origin=origin, x_dir=x, z_dir=z).location * shape
