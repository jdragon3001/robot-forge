"""FDM print rules: 0.4 mm nozzle, 256 mm bed, PLA/PETG. Units: mm, g/cm3.

Source tags (all read 2026-12-22):
  [PRUSA] help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135
  [HUBS]  hubs.com/knowledge-base/how-design-parts-fdm-3d-printing (Protolabs Network)
  [HUBSF] hubs.com/knowledge-base/how-assemble-3d-printed-parts-threaded-fasteners
  [PLTAB] Protolabs Network rule table, as quoted by metheus.ai/features/design-guide/3d-print-rules
  [CNCK]  cnckitchen.com/blog/are-our-heat-set-insert-datasheets-wrong (~50 inserts pulled, PLA)
  [GPT]   grandpacad.com/en/blog/3d-printing-tolerances (community numbers, on diameter)
  [GPS]   grandpacad.com/en/blog/screw-hole-size-chart (ISO 273 table + FDM practice)
  [EJOT]  EJOT DELTA PT / EVO PT flyers 08.23 and semblex.com delta-pt (read as search excerpts)
  [ISO7045] us.fastenerqueen.com/products/pan-head-machine-screw (ISO 7045:2011 Table 1)
  [ISO4762] MISUMI table (M2, M2.5) and engineeringhardware.com (M3), search excerpts
  [WIHA]  Wiha PicoFinish catalogue, search excerpt
  [TDS]   Bambu PLA Basic / PETG Basic data sheets, ISO 1183, search excerpt
  [ORCA]  measured or read out of OrcaSlicer 2.5.4, preset '0.20mm Standard @BBL X1C'
  [GUESS] my judgement; the fit gauge in research/print.md settles it on the real printer
"""
from math import pi, sqrt  # noqa: F401  (pi is handy for callers sizing bosses)

# --- printer and process -----------------------------------------------------
NOZZLE = 0.4
BED = {"Bambu X1C": (256.0, 256.0, 250.0),    # [ORCA] printable_area, printable_height
       "generic 256": (256.0, 256.0, 256.0)}
BED_MARGIN = 5.0          # per side, room for the auto brim [GUESS]; X1C also blocks an 18x28 front-left corner [ORCA]
LAYER_HEIGHT = 0.20       # [ORCA] standard preset; half the nozzle. Z dimensions snap to this step
LINE_OUTER = 0.42         # [ORCA] outer_wall_line_width
LINE_INNER = 0.45         # [ORCA] inner_wall_line_width; the same 0.45 as [PRUSA]
WALL_LOOPS = 3            # [GUESS] robot parts: the preset's 2 is thin for screw bosses. Slicer default here
INFILL = 0.15             # [ORCA] preset value
TOP_LAYERS, BOTTOM_LAYERS = 5, 3   # [ORCA]

# --- walls and features ------------------------------------------------------
MIN_WALL = 0.85           # two lines (0.42 + 0.45 = 0.87); [PLTAB] says 0.8, [PRUSA] 0.9 for 2 perimeters
STRUCT_WALL = 1.8         # four lines [PRUSA]; use for anything that carries a servo. Prefer 0.9 / 1.35 / 1.8
MIN_FEATURE = 0.9         # two lines wide; anything one line wide is a hair [PRUSA]
MIN_PIN_D = 3.0           # [PLTAB]; [HUBS] calls pins under 5 weak: fillet the root or use a metal pin
MIN_HOLE_D = 2.0          # [PLTAB] smallest reliable hole; an M2 pilot (1.85) is just under: chase it with a drill
MAX_OVERHANG_DEG = 45.0   # from vertical. [HUBS]; [PRUSA] allows 45-60. 45 needs no luck
BRIDGE_CLEAN = 5.0        # no visible sag up to here [HUBS]
BRIDGE_MAX = 10.0         # [PLTAB] 5-10; beyond it, support or redesign
ELEPHANT_CHAMFER = 0.4    # 45 deg on every bed edge incl. pocket and hole mouths. [HUBS] asks for the chamfer,
                          # size is [GUESS]: two layers. X1C preset already pulls 0.15 back, generic preset 0 [ORCA]
LEAD_IN = 0.5             # chamfer on the mouth of every pocket and bore, so parts self-locate [GUESS]
Z_STRENGTH = 0.4          # [GUESS] share of in-plane strength across layers; sources disagree. Never load bosses in layer tension

# --- fits --------------------------------------------------------------------
# GAP is the wanted real gap PER SIDE once printed. [GPT] on diameter: press -0.05..-0.15,
# snug +0.1..0.2, slide +0.3..0.5, free +0.5..0.8; [PRUSA] >= 0.3 for moving parts. Halved, that is:
GAP = {"press": -0.05,    # permanent; unreliable on FDM [GPT], prefer crush ribs (0.2 high) or a screw
       "snug": 0.10,      # servo in its pocket, lid on its lip: holds by hand, comes apart by hand
       "slide": 0.20,     # goes in with no force and little rattle
       "free": 0.30}      # turning or moving
# PROCESS_ERR is what the printer eats PER SIDE, added in CAD on top of GAP.
PROCESS_ERR = {"pocket": 0.05,  # straight inside walls [GUESS]
               "bore": 0.10,    # round holes shrink 0.1-0.3 on diameter [GPT]; [CNCK] measured 0.25 at 4 mm
               "shaft": 0.05,   # printed pegs come out fat: apply as a REDUCTION of the peg [GUESS]
               "boss": 0.05}
HOLE_SHRINK = 0.20        # on diameter, axis vertical = 2 * PROCESS_ERR["bore"]
HORIZONTAL_HOLE_EXTRA = 0.10  # on diameter when the hole lies on its side (it sags) [GPS]
SHRINKAGE = {"PLA": 0.003, "PETG": 0.004}  # linear [GUESS inside 0.2-1 % of GPT]; matters above ~60 mm


def pocket_size(nominal, fit="snug"):
    """CAD width of a straight-walled pocket for a bought part `nominal` wide (use the caliper maximum)."""
    return nominal + 2 * (GAP[fit] + PROCESS_ERR["pocket"])


def bore_d(shaft_d, fit="slide", horizontal=False):
    """CAD diameter of a printed hole that takes a metal or bought shaft."""
    return shaft_d + 2 * GAP[fit] + HOLE_SHRINK + (HORIZONTAL_HOLE_EXTRA if horizontal else 0)


def shaft_d(hole_d, fit="slide"):
    """CAD diameter of a printed peg that enters a hole which REALLY measures hole_d."""
    return hole_d - 2 * (GAP[fit] + PROCESS_ERR["shaft"])


# --- screws ------------------------------------------------------------------
# Diameters in CAD, hole axis vertical; add HORIZONTAL_HOLE_EXTRA when it lies down.
# clearance = ISO 273 normal (2.4/2.9/3.4 [GPS]) + HOLE_SHRINK. [GPS] models M3 at 3.6-3.8.
# pilot     = d - 0.80 * 1.0825 * pitch + HOLE_SHRINK: 80 % thread engagement, the top of the 75-80 %
#             band of [HUBSF]. As printed that is 0.83-0.86 d, inside [EJOT] 0.80-0.88 d. Machine screws in
#             plastic. Coarse servo-bag self-tappers: caliper the core and test on the gauge.
# insert    = maker's hole (3.2/4.0/4.0 [GPS]) + 0.2. [CNCK]: M3 best at 4.2 in CAD, ~90 % of peak
#             pull-out (peak ~1400 N); smaller inserts +0.2-0.3. Follow the bag you bought.
# insert_l  = CNC Kitchen lengths as sold by Prusa (search excerpt).
# boss_d    = 2.4 d: [EJOT] 2 d, [GPS] 2-2.4 d. [HUBSF] wants wall = d all round (3 d): use boss_d_strong
#             for joints that see leg loads.
# engage    = 2.5 d of real thread in plastic: [EJOT] >= 2 d, [GPS] 2-2.5 d.
# pilot_depth = engage + 1.0 so the screw never bottoms out [GUESS].
SCREWS = {
    "M2":   dict(d=2.0, pitch=0.40, clearance=2.6, pilot=1.85, insert=3.4, insert_l=3.0,
                 boss_d=4.8, boss_d_strong=6.0, insert_boss_d=6.8, engage=5.0, pilot_depth=6.0,
                 pan=dict(head_d=4.0, head_h=1.6, drive="PH0", shaft_d=3.0),   # [ISO7045] [WIHA]
                 hex=dict(head_d=3.8, head_h=2.0, drive="1.5", shaft_d=4.0)),  # [ISO4762]; shaft [GUESS]
    "M2.5": dict(d=2.5, pitch=0.45, clearance=3.1, pilot=2.30, insert=4.2, insert_l=4.0,
                 boss_d=6.0, boss_d_strong=7.5, insert_boss_d=8.4, engage=6.25, pilot_depth=7.25,
                 pan=dict(head_d=5.0, head_h=2.1, drive="PH1", shaft_d=4.0),
                 hex=dict(head_d=4.5, head_h=2.5, drive="2.0", shaft_d=4.0)),
    "M3":   dict(d=3.0, pitch=0.50, clearance=3.6, pilot=2.75, insert=4.2, insert_l=5.7,
                 boss_d=7.2, boss_d_strong=9.0, insert_boss_d=9.2, engage=7.5, pilot_depth=8.5,
                 pan=dict(head_d=5.6, head_h=2.4, drive="PH1", shaft_d=4.0),
                 hex=dict(head_d=5.5, head_h=3.0, drive="2.5", shaft_d=4.0)),
}
MIN_UNDER_HEAD = 2.0      # plastic left under a screw head: ten layers [GUESS]
DRIVER_EXTRA = 1.0        # on diameter, around the driver shaft, so it can lean a little [GUESS]


def head_recess_d(size, head="pan"):
    """CAD diameter of a counterbore the head drops into."""
    return bore_d(SCREWS[size][head]["head_d"], "slide")


def driver_channel_d(size, head="pan"):
    """CAD diameter of the straight channel a screw AND its driver must pass through."""
    s = SCREWS[size][head]
    return max(head_recess_d(size, head), s["shaft_d"] + DRIVER_EXTRA)


# --- mass --------------------------------------------------------------------
DENSITY = {"PLA": 1.24, "PETG": 1.25}   # [TDS]
ORCA_DENSITY = {"PLA": 1.26, "PETG": 1.25}   # [ORCA] Bambu PLA Basic, PETG Basic; used for mass so it matches the slicer


FLOW = {"PLA": 0.98, "PETG": 0.95}      # [ORCA] filament_flow_ratio: less plastic than the drawn volume
MIN_SPARSE_AREA = 15.0                  # [ORCA] smaller infill islands are printed solid
# Fitted to OrcaSlicer on 28 shapes x 4 settings (research/print.md):
C_EDGE = 0.055      # mm lost along the outline: printed lines have round edges
C_BRIDGE = 0.32     # extra plastic in the first solid layer over sparse infill, laid as thick bridges
C_RIM = 0.21        # mm of extra plastic along the edge of the sparse area: the infill anchors
C_SPREAD = 0.95     # share of a 0.45 mm rim round floors and roofs that is solid too
TOL = 0.004         # mm: outline points closer to a straight line than this are dropped before the 2D work
_mass = {}


def _kept(key, mesh, work):
    """The number for this mesh and these settings, from .tmp/mass when it was worked out before. The rules' own text is in the key."""
    import hashlib, inspect
    from pathlib import Path
    h = hashlib.sha256(mesh.vertices.tobytes() + mesh.faces.tobytes() + repr((key[1:], FLOW, ORCA_DENSITY, LAYER_HEIGHT, TOL, C_EDGE, C_BRIDGE, C_RIM, C_SPREAD, MIN_SPARSE_AREA)).encode() + inspect.getsource(_solid_volume).encode()).hexdigest()[:32]
    f = Path(__file__).resolve().parents[1] / ".tmp/mass" / h
    try: return float(f.read_text())
    except (OSError, ValueError): pass
    v = work()
    try: f.parent.mkdir(parents=True, exist_ok=True); t = f.with_suffix(f".{__import__('os').getpid()}"); t.write_text(repr(v)); t.replace(f)
    except OSError: pass
    return v


def printed_mass_g(mesh, material="PLA", walls=WALL_LOOPS, infill=INFILL, up=(0, 0, 1)):
    """Grams of a printed part without support or brim: the slicer's own logic on every layer. The wall band and
    whatever lies under 5 / over 3 layers is solid, the rest is sparse. mesh is a trimesh in mm, printed with `up` up.
    Falls back to a volume and area formula when the mesh is not a clean solid. Accuracy: research/print.md."""
    key = (hash(mesh), material, walls, infill, tuple(up))
    if key not in _mass:
        _mass[key] = _kept(key, mesh, lambda: ORCA_DENSITY[material] * FLOW[material] * (_solid_volume(mesh, walls, infill, up) or 0.0) / 1000)
    return _mass[key]


def _solid_volume(mesh, walls, infill, up):
    """mm3 of plastic drawn."""
    import manifold3d as mf, numpy as np, trimesh
    t = LINE_OUTER + (walls - 1) * LINE_INNER - 0.0215 * (2 * walls - 1)   # rounded lines lie closer than their width
    m = mesh.copy(); m.apply_transform(trimesh.geometry.align_vectors(np.asarray(up, float), (0, 0, 1)))
    m.merge_vertices()
    try: man = mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32))); good = man.status() == mf.Error.NoError and man.volume() > 0
    except Exception: good = False
    if not good:
        V, A = abs(mesh.volume), mesh.area
        if V == 0: return 0.0
        solid = V * (1 - max(0.0, 1 - A * t / V / 2) ** 2)
        return solid + infill * (V - solid)
    z0, z1 = m.bounds[:, 2]; n = max(1, round((z1 - z0) / LAYER_HEIGHT)); h = (z1 - z0) / n
    S = [man.slice(float(z0 + (i + .5) * h)).simplify(TOL) for i in range(n)]; J = mf.JoinType.Miter; none = mf.CrossSection(); prev = none; total = 0.0
    rim = lambda c: sum(float(np.linalg.norm(p - np.roll(p, 1, 0), axis=1).sum()) for p in c.to_polygons())
    for i, s in enumerate(S):
        inner = s.offset(-t, J); core = none if i < BOTTOM_LAYERS or i >= n - TOP_LAYERS else inner
        for k in (*range(i - BOTTOM_LAYERS, i), *range(i + 1, i + TOP_LAYERS + 1)):
            if core.is_empty(): break
            core = core ^ S[k]
        big = [c for c in core.decompose() if c.area() >= MIN_SPARSE_AREA]; core = mf.CrossSection.batch_boolean(big, mf.OpType.Add) if big else none
        a = s.area() - C_EDGE * rim(s) + C_BRIDGE * ((prev ^ inner) - core).area()
        if big:
            spread = ((inner - core).offset(-.05, J).offset(.5, J) ^ core).area()   # solid floors and roofs reach a line further in
            a += -(1 - infill) * (core.area() - C_SPREAD * spread) + C_RIM * rim(core)
        total += a * h; prev = core
    return total


# --- screwdrivers a hobbyist owns: shaft and handle envelope, mm ---------------------------------------------
DRIVERS = {   # precision set: 40-60 mm bare shaft; handles 11-16 mm. [WIHA] PicoFinish sizes, rounded up [GUESS]
    "PH0": dict(shaft_d=3.0, shaft_l=50, handle_d=13, handle_l=40),
    "PH1": dict(shaft_d=4.0, shaft_l=60, handle_d=15, handle_l=40),
    "1.5": dict(shaft_d=4.0, shaft_l=40, handle_d=13, handle_l=40),
    "2.0": dict(shaft_d=4.0, shaft_l=50, handle_d=13, handle_l=40),
    "2.5": dict(shaft_d=4.0, shaft_l=60, handle_d=15, handle_l=40),
}
