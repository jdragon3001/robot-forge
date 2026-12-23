"""Smallest real machine: a servo in a bracket turning an arm. Used to prove that the fit checks catch faults.
build(fault=...) plants one known fault at a time."""
from build123d import Box, Cylinder, Pos, Align
from forge.assembly import Machine, Item, Screw, Joint, Step, Wire, Foot
from forge import partslib as P, rules as R
import math

LO = (Align.CENTER, Align.CENTER, Align.MIN)


def build(fault=None):
    s2 = R.SCREWS["M2"]; clear = R.GAP["snug"] + R.PROCESS_ERR["pocket"]
    ear = P.servo_dims()["ear_t"]; top = P.servo_top()
    br = Pos(-5, 0, -24) * Box(44, 20, 24, align=LO) - Pos(P.servo_screw_points()[0][0] + P.servo_dims()["hole"] / 2, 0, -P.servo_dims()["below"] - clear) * Box(P.servo_dims()["L"] + 2 * clear, P.servo_dims()["W"] + 2 * clear, 40, align=LO)
    br -= Pos(-22, 0, -24) * Box(14, 5, 15, align=LO)                 # the lead leaves low, under the ear screw
    for x, y, z in P.servo_screw_points():
        if fault != "no_pilot": br -= Pos(x, y, -10) * Cylinder(s2["pilot"] / 2, 10, align=LO)
    if fault == "open_pilot": br -= Pos(P.servo_screw_points()[1][0] + 1.5, 0, -10) * Box(2, 4, 10, align=LO)
    if fault == "tight_pocket": br += Pos(-5, 6.0, -15) * Box(8, 1.2, 10, align=LO)
    arm = Pos(0, 0, top + 0.6) * (Pos(12, 0, 0) * Box(44, 12, 7, align=LO) - Pos(0, 0, 0) * P.horn_recess(0.15, "single"))
    arm -= Pos(0, 0, top - 1) * Cylinder(s2["pan"]["head_d"] / 2 + .3, 20, align=LO)
    if fault == "arm_hits": arm += Pos(0, 9, 2) * Box(8, 8, top + 2, align=LO)
    items = [
        Item("bracket", "printed", "base", br, color="#ff7a2f", step=1, insert=[(0, 0, -60)]),
        Item("servo", "bought", "base", P.servo(), mass_g=13.4, color="#22252b", step=1 if fault == "servo_first" else 2, insert=[(0, 0, 60)]),
        Item("horn", "bought", "arm", Pos(0, 0, top + 0.6) * P.horn("single"), mass_g=0.6, color="#f2efe6", step=4, insert=[(0, 0, 40)], touches={"servo": 60}),
        Item("arm", "printed", "arm", arm, color="#ff7a2f", step=5, insert=[(0, 0, 60)]),
    ]
    for k, (x, y, z) in enumerate(P.servo_screw_points()):
        items.append(Screw(f"scr_servo{k}", "screw", "base", Pos(x, y, z) * P.screw("M2x8"), mass_g=.25, color="#c8ccd2", look="metal", step=3, size="M2x8",
                           head=(x, y, z), axis=(0, 0, -1), joins=("servo", "bracket"), insert=[(0, 0, 40)]))
    if fault == "lid_over_screw":
        items.append(Item("lid", "printed", "base", Pos(-5, 0, 40) * Box(44, 20, 2, align=LO), step=2, insert=[(0, 0, 60)]))
    q = math.pi / 2
    return Machine("toy", "Toy", root="base", items=items, joints=[Joint("j", "base", "arm", (0, 0, 0), (0, 0, 1), -q, q, servo="servo")],
                   wires=[Wire("lead", [("base", (-20, 0, -10)), ("arm", (30, 0, 14))], 40 if fault == "short_wire" else 90)],
                   steps=[Step(k, f"step {k}", "") for k in range(1, 6)], meta=dict(held_by={"horn": "servo spline", "arm": "horn", "lid": "test"}))
