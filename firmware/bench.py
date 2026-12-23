"""A plain box walker (hip yaw + knee, plus a neck) used only to test firmware when no finished machine has a walk yet.
Mirrored servos, uneven centres and a turned IMU, so a mix-up of sign, centre, order or axes cannot hide."""
import trimesh
from forge.assembly import Machine, Item, Joint, Foot


def _box(size, at): return trimesh.creation.box(size, trimesh.transformations.translation_matrix(at))


def build():
    items = [Item("hull", "printed", "body", _box((90, 56, 24), (0, 0, 44)), mass_g=250), Item("head", "printed", "head", _box((24, 26, 22), (66, 0, 56)), mass_g=30)]
    joints, feet, pins = [], [], iter((4, 5, 6, 7, 8, 9, 10, 11))
    for n, (leg, x, y) in enumerate((("fl", 1, 1), ("fr", 1, -1), ("rl", -1, 1), ("rr", -1, -1))):
        hip, knee = (33 * x, 30 * y, 40), (33 * x, 57 * y, 40)
        items += [Item(leg + "_up", "printed", leg + "_upper", _box((14, 27, 12), (33 * x, 43 * y, 40)), mass_g=20),
                  Item(leg + "_low", "printed", leg + "_lower", _box((8, 8, 30), (33 * x, 62 * y, 24)), mass_g=9)]
        joints += [Joint(leg + "_hip", "body", leg + "_upper", hip, (0, 0, 1), -.85, .85, "s", sign=1 if y > 0 else -1, centre_deg=90 + 3 * n, pin=f"GPIO{next(pins)}"),
                   Joint(leg + "_knee", leg + "_upper", leg + "_lower", knee, (1, 0, 0), -.8 if y > 0 else -1.2, 1.2 if y > 0 else .8, "s", sign=-1 if n in (0, 3) else 1,
                         centre_deg=(80, 100)[n % 2], pin=f"GPIO{next(pins)}")]
        feet.append(Foot(leg + "_lower", (33 * x, 64 * y, 5), 5))
    joints.append(Joint("neck", "body", "head", (54, 0, 50), (0, 1, 0), -.5, .5, "s", pin="GPIO2"))
    return Machine("bench", "Bench", items=items, joints=joints, feet=feet, stand={}, poses={"stand": {}, "sit": {j.name: (.9 if "l_" in j.name else -.9) for j in joints if "knee" in j.name}, "nod": {"neck": .4}},
                   pins={"sda": "GPIO12", "scl": "GPIO13", "vbat": "GPIO1"}, meta=dict(imu_axes="-y+x+z", root_origin=(0, 0, 44)))
