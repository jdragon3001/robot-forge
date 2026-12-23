"""Made by forge.make from spec.json; change the numbers there. The owl's own shape (round body, swept tufts, brown hood) is added here."""
import json
from pathlib import Path
import numpy as np
from forge.assembly import to_manifold
from forge.families import lamp
from forge.families.lamp import LampSpec, build as _build
from forge.families.solid import CS, cyl, hull, loft, prism, put, supere, tm, union
from forge.families.walker import _hullpts, _yz, size


def owl_body(m, z, s):
    """A hollow round body, one piece with the turning column: it fills the gap under the head and turns with it."""
    z0 = z.p0                                                        # same flat underside as the column, on the print bed
    ring = lambda a, b, h: (supere(a, b, 2.2, 160), z0 + h)
    prof = [(47, 49, 0), (49, 51, 3), (49.4, 51.4, 8), (48.6, 50.6, 13), (46.6, 49, 18), (43.4, 46.8, 23), (39.4, 44, 27.5), (34.5, 40.5, 31.5), (30, 37, 34)]
    fat = lambda e: loft([ring(a + e, b + e, h) for a, b, h in prof])
    out = fat(0)
    inn = loft([ring(45, 47, -1), ring(47, 49, 3), ring(46.5, 48.5, 11), ring(41, 44, 19), ring(27, 31, 27), ring(6, 8, 31)])
    wing = lambda k: hull(cyl((6, -70, z0 + 21), (0, 1, 0), 10 - k, 140), cyl((-26, -70, z0 + 6), (0, 1, 0), 4.5 - k, 140))      # folded wings, raised from the sides
    out += (fat(2.6) ^ wing(0)) + (fat(3.6) ^ wing(1.2))
    chest = []                                                      # rows of small feathers on the chest
    for h, ys in ((16, (-16, 0, 16)), (10, (-24, -8, 8, 24)), (4.5, (-16, 0, 16))):
        for y in ys:
            v = [(y + sg * 4.6, z0 + h + 3.4) for sg in (1, -1)]
            chest += [hull(cyl((20, y, z0 + h), (1, 0, 0), 1.0, 40, seg=16), cyl((20, *q), (1, 0, 0), .7, 40, seg=16)) for q in v]
    out += fat(1.1) ^ union(chest)
    shell = out - inn
    # room for the head at every tilt, for the screwdriver to the pan horn and for the cable
    head = [to_manifold(m.mesh(n)) for n in ("head", "neck")]
    c = np.array([z.nx, 0, z.nz])
    for a in np.linspace(-lamp.DOWN - 1.5, 36.5, 14):
        for h in head: shell -= h.hull().translate(tuple(-c)).scale((1.03, 1.03, 1.03)).rotate((0, -a, 0)).translate(tuple(c))
    shell -= hull(cyl((0, 0, z0 - 1), (0, 0, 1), 4.6, 80), cyl((14, 0, z0 - 1), (0, 0, 1), 4.6, 80))
    shell -= cyl((-lamp.SLOT_R, 0, z0 - 1), (0, 0, 1), lamp.BORE + .9, 80)
    return shell


def tufts(z, ws):
    """Low feather tufts that sweep outward from the brow, where a cat's ears would stand up."""
    o = []
    for sg in (1, -1):
        pts = [(-14, -6), (6, -10), (15, 4.4), (13.4, 5.8), (-14, .6)]
        o.append(put(prism(CS([_hullpts([(-sg * x, y) for x, y in pts])]), 0, 8.0, 0, 2.0), _yz(z.hb, sg * (ws.head_w / 2 - 11), z.hz + ws.head_h / 2 - .5)))
    return union(o)


def build():
    s = LampSpec(**json.loads((Path(__file__).parent / "spec.json").read_text()))
    m = _build(s); ws, z, d = lamp.layout(s); at = {i.name: i for i in m.items}
    body, neck = owl_body(m, z, s), tufts(z, ws)
    at["column"].shape = tm(to_manifold(m.mesh("column")) + body); at["column"].note = "the owl's body: turning column, holds the tilt servo"
    at["neck"].shape = tm(to_manifold(m.mesh("neck")) + neck); at["neck"].color = s.color_column      # a brown hood round the face
    m.__dict__.pop("_mesh", None)
    tip = lamp.tipping(m, z); m.meta["tip_push_n"] = tip
    m.spec["push_to_tip_n"]["value"] = round(tip, 2); m.spec["mass_g"]["value"] = round(m.total_mass()); m.spec["size_mm"]["value"] = size(m)
    return m
