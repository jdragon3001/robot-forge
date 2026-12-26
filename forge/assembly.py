"""The one description of a machine. CAD, fit checks, simulation, firmware, guide and film all read this.

Frames: millimetres, x forward, y left, z up. Every shape is drawn in the WORLD frame at the
design pose (every joint q = 0). A joint moves its child link and everything below it.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path
import itertools, math
import numpy as np, trimesh, yaml

ROOT = Path(__file__).resolve().parent.parent
V3 = tuple  # (x, y, z)


@dataclass
class Item:
    """A physical thing you hold in your hand: printed part, bought part or screw."""
    name: str
    kind: str                     # 'printed' | 'bought' | 'screw'
    link: str                     # rigid body it moves with
    shape: object                 # build123d Shape (or trimesh.Trimesh), world frame, design pose
    part: str | None = None       # parts/<part>.yaml for bought things and screws
    color: str = "#888888"
    material: str = "PLA"
    mass_g: float | None = None   # None: from the part record, or from volume for printed parts
    step: int = 0                 # assembly step in which it goes in
    insert: list = field(default_factory=lambda: [(0, 0, 60)])
    # ^ way in: offsets from home, first = far away; the item travels through them to (0,0,0)
    explode: V3 | None = None     # offset in the exploded picture; None = from insert[0]
    print_up: V3 | None = None    # which design-pose direction points up on the print bed; None = search
    touches: dict = field(default_factory=dict)
    # ^ designed contact: other item name (or 'prefix*') -> allowed overlap in mm3
    look: str = "plastic"         # plastic | metal | pcb | screen | battery | rubber | glass
    visual: list | None = None    # finer picture only: [(shape, colour, look), ...]; physics uses `shape`
    note: str = ""                # one line for the guide and parts list
    flex: bool = False            # bends out of the way (foam, tape, wires): skipped in the sweep


@dataclass
class Screw(Item):
    size: str = "M2x8"
    head: V3 = (0, 0, 0)          # centre of the underside of the head
    axis: V3 = (0, 0, -1)         # way the screw travels as it is driven in
    joins: tuple = ()             # items it holds together, first = under the head, last = threaded
    style: str = "pan"            # 'pan' (Phillips) | 'hex' (socket head)
    drive: str | None = None      # tool, a key of rules.DRIVERS; None = the one for this head
    access_q: dict | None = None  # joint pose needed to reach it (told to the builder); None = search


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    origin: V3
    axis: V3
    lo: float                     # radians from the design pose: hard stop the firmware enforces
    hi: float
    servo: str | None = None      # item name of the actuator
    part: str = "mg90s"
    sign: int = 1                 # +1 when a rising pulse turns the child along +axis
    centre_deg: float = 90.0      # servo angle at q = 0
    pin: str | None = None        # MCU pin or driver channel


@dataclass
class Wire:
    name: str
    path: list                    # [(link, (x, y, z)), ...] in the design pose, connector to connector
    length: float                 # what the builder has: the free length in mm
    d: float = 3.0
    min_slack: float = 5.0
    cores: list = field(default_factory=list)     # the single wires in it: [{color, awg, a: 'item.PIN', b: 'item.PIN'}]
    ends: tuple = ()              # what is on each end: 'built in' | 'servo plug' | 'jumper' | 'XT30 plug' | 'bare end, 11 mm' | 'solder'


@dataclass
class Step:
    n: int
    title: str
    text: str
    view: tuple = (1, -1, 0.7)    # camera direction for the picture
    focus: str | None = None
    q: dict = field(default_factory=dict)
    moves: list = field(default_factory=list)     # one action each, see forge/moves.py


@dataclass
class Foot:
    link: str
    pos: V3                       # centre of the contact sphere
    r: float


@dataclass
class Machine:
    name: str
    title: str
    blurb: str = ""
    spec: dict = field(default_factory=dict)      # numbers asked for, and how each is tested
    root: str = "body"
    items: list = field(default_factory=list)
    joints: list = field(default_factory=list)
    wires: list = field(default_factory=list)
    steps: list = field(default_factory=list)
    feet: list = field(default_factory=list)
    stand: dict = field(default_factory=dict)     # joint -> q when standing
    poses: dict = field(default_factory=dict)     # name -> {joint: q}
    remove: dict = field(default_factory=dict)
    # ^ e.g. {'battery': {'first': ['hatch', 'scr_hatch*'], 'path': [(0, 0, -60)]}}
    nets: list = field(default_factory=list)      # [('buck.OUT+', 'pca.V+', 'red 20AWG'), ...]
    pins: dict = field(default_factory=dict)      # function -> pin
    supply: dict = field(default_factory=dict)    # {'v_bus':, 'i_max':, 'r_source':, 'battery_wh':}
    extra_parts: list = field(default_factory=list)  # bought, not modelled: [(part id, qty, why)]
    gait: dict = field(default_factory=dict)
    meta: dict = field(default_factory=dict)

    # ---- look-ups
    @cached_property
    def by_name(self):
        d = {}
        for i in self.items:
            assert i.name not in d, f"two items called {i.name}"
            d[i.name] = i
        return d

    @property
    def screws(self): return [i for i in self.items if isinstance(i, Screw)]
    @property
    def printed(self): return [i for i in self.items if i.kind == "printed"]
    @cached_property
    def links(self):
        out = [self.root]
        for j in self.joints:
            if j.child not in out: out.append(j.child)
        return out
    @cached_property
    def joint_of(self): return {j.child: j for j in self.joints}

    def chain(self, link):
        """Joints from the root to this link."""
        out = []
        while link != self.root:
            j = self.joint_of[link]; out.append(j); link = j.parent
        return out[::-1]

    # ---- motion
    def fk(self, q=None):
        """link -> 4x4 that carries design-pose world points to where they are at pose q."""
        q = q or {}
        T = {self.root: np.eye(4)}
        for l in self.links[1:]:
            j = self.joint_of[l]
            T[l] = T[j.parent] @ rot_about(j.origin, j.axis, q.get(j.name, 0.0))
        return T

    # ---- geometry and mass
    def mesh(self, item, tol=0.08):
        item = self.by_name[item] if isinstance(item, str) else item
        c = self.__dict__.setdefault("_mesh", {})
        if item.name not in c: c[item.name] = to_mesh(item.shape, tol)
        return c[item.name]

    def mass(self, item):
        """grams"""
        from . import rules
        item = self.by_name[item] if isinstance(item, str) else item
        if item.mass_g is not None: return float(item.mass_g)
        if item.part:
            m = part(item.part).get("mass_g")
            if m is None: raise ValueError(f"{item.part}: no mass in the parts library")
            return float(m)
        return rules.printed_mass_g(self.mesh(item), item.material)

    def total_mass(self): return sum(self.mass(i) for i in self.items) + float(self.meta.get("wire_mass_g", 0))

    def allowed(self, a, b):
        """mm3 of overlap that is on purpose between two items (a press fit, a screw in plastic)."""
        def one(x, y):
            for k, v in x.touches.items():
                if k == y.name or (k.endswith("*") and y.name.startswith(k[:-1])): return v
            return 0.0
        v = max(one(a, b), one(b, a))
        for s, o in ((a, b), (b, a)):
            if isinstance(s, Screw) and s.joins and o.name == s.joins[-1]: v = max(v, thread_bite(s))
        return v


def thread_bite(s):
    """mm3 a screw is meant to cut out of the part it threads into: thread ring over its length, plus 25%.
    Bought parts (servo ears, horns) are threaded the same way. A screw in solid plastic with no pilot fails."""
    from .rules import SCREWS
    M, L = s.size.split("x"); r = SCREWS[M]
    return 1.25 * 0.7854 * (r["d"] ** 2 - (r["pilot"] - 0.35) ** 2) * float(L)


def part(pid):
    p = ROOT / "parts" / f"{pid}.yaml"
    if pid not in _parts: _parts[pid] = yaml.safe_load(p.read_text())
    return _parts[pid]
_parts = {}


def rot_about(origin, axis, a):
    T = trimesh.transformations.rotation_matrix(a, np.asarray(axis, float), np.asarray(origin, float))
    return T


def to_mesh(shape, tol=0.08):
    if isinstance(shape, trimesh.Trimesh): return shape
    v, f = shape.tessellate(tol, 0.25)
    m = trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=5)
    if m.volume < 0: m.invert()
    return m


def to_manifold(mesh):
    import manifold3d as mf
    return mf.Manifold(mf.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))


def load(name) -> Machine:
    """machines/<name>/design.py must define build() -> Machine."""
    import importlib, sys
    if str(ROOT) not in sys.path: sys.path.insert(0, str(ROOT))
    return importlib.import_module(f"machines.{name}.design").build()
