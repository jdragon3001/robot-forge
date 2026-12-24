"""Machine A: the Sesame robot by Dorian Todd (Apache-2.0), rebuilt as a forge Machine from its published STEP.

World: x forward, y left, z up, mm; z equals the STEP's y. The STEP is drawn in the firmware's "stand" pose, so q = 0
is stand and servo degrees = centre_deg + degrees(q). Everything measured or assumed is listed in facts.json.
"""
import json, math
import numpy as np, trimesh, manifold3d as mf
from build123d import Box, Cylinder, Cone, Pos, Align
from forge.assembly import Machine, Item, Screw, Joint, Step, Wire, Foot, to_mesh
from forge import partslib as P, rules as R
from .cad import cad, HERE

LO, HI = (Align.CENTER, Align.CENTER, Align.MIN), (Align.CENTER, Align.CENTER, Align.MAX)
CX, CZ = 25.72, 2.38                                    # middle of the four hip shafts in the STEP
A = np.array([[-1, 0, 0, CX], [0, 0, 1, -CZ], [0, 1, 0, 0], [0, 0, 0, 1.0]])   # STEP -> world
MIRROR = np.diag([-1.0, 1, 1, 1])                       # front <-> rear
W = lambda x, y, z: tuple(np.round((A @ [x, y, z, 1])[:3], 3).tolist())
ORDER = ["R1", "R2", "L1", "L2", "R4", "R3", "L3", "L4"]                       # firmware channels 0-7
STAND = dict(R1=135, R2=45, L1=45, L2=135, R4=0, R3=180, L3=0, L4=180)         # movement-sequences.h runStandPose
LIMIT = dict(R1=(90, 180), R2=(0, 100), L1=(0, 90), L2=(90, 180))              # widest angles any firmware pose uses; feet use 0-180.
# Sesame Studio allows 45 degrees more inward; there the femur cuts into frame and cover (FINDINGS.md).
PINS = dict(zip(ORDER, [1, 2, 4, 6, 8, 10, 13, 14]))                           # S2 Mini, sesame-firmware-main.ino:116
# STEP child numbers: hip servo, femur, foot shell, foot servo
CHILD = dict(R1=(1, 15, 16, 14), R2=(2, 4, 5, 6), L1=(0, 11, 12, 13), L2=(3, 7, 8, 9))
FOOT = dict(R1="R3", R2="R4", L1="L3", L2="L4")
AXIS = dict(R4=(-1, 1, 0), R3=(1, 1, 0), L3=(1, -1, 0), L4=(-1, -1, 0))        # rising servo degrees turn the foot along this
SEAT = 1.3        # mm
ORANGE, DARK = "#ff7a1a", "#2b2e34"
_cad = None


# ---------------------------------------------------------------- meshes from the STEP
def solid(n, k):
    """One STEP solid as a sound mesh in the world frame. A few fillets tessellate with cracks: weld, else use the hull."""
    global _cad
    if _cad is None: _cad = cad()
    s = next(s for s in _cad[n]["solids"] if s["k"] == k)
    if "mesh" in s: return s["mesh"].copy()
    good = None
    for d in (None, 5, 4, 3):                           # as read first: the raw split vertices are often the sound version
        m = trimesh.Trimesh(s["v"], s["f"], process=False)
        if d: m.merge_vertices(digits_vertex=d); m.update_faces(m.nondegenerate_faces()); m.remove_unreferenced_vertices()
        M = mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)); M.merge()
        try: M = mf.Manifold(M)
        except mf.ManifoldError: continue
        if M.status() == mf.Error.NoError and abs(M.volume() - s["vol"]) < .02 * s["vol"] + .5: good = tri(M); break
    if good is None: good = trimesh.Trimesh(s["v"], s["f"]).convex_hull; HULLED.append((n, k, round(good.volume / s["vol"], 2)))
    good.apply_transform(A); s["mesh"] = good
    return good.copy()
HULLED = []
FRAMES = {}      # servo item -> its partslib frame, so that a real MG90S can stand in for the CAD's SG90


def man(m): return mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
def tri(M): a = M.to_mesh(); return trimesh.Trimesh(a.vert_properties[:, :3], a.tri_verts, process=False)
def union(ms): return tri(mf.Manifold.batch_boolean([man(m) for m in ms], mf.OpType.Add))
def cut(m, *neg): return tri(mf.Manifold.batch_boolean([man(m)] + [man(to_mesh(n)) for n in neg], mf.OpType.Subtract))
def move(m, T): m = m.copy(); m.apply_transform(T); return m
def shift(m, v): m = m.copy(); m.apply_translation(v); return m


def cyl(n, k, r):
    """Point and direction (world) of the first cylinder of radius r on a solid."""
    solid(n, k)
    _, p, d, *_ = next(c for c in next(s for s in _cad[n]["solids"] if s["k"] == k)["cyl"] if abs(c[0] - r) < .01)
    return (A @ [*p, 1])[:3], A[:3, :3] @ np.array(d)


def print_mass(name, mesh):
    """Published print settings: PLA, 2 walls, 8-10 % infill (hardware/printing/README.md). Cached: slicing takes seconds."""
    f = HERE / "build/print_mass.json"; c = json.loads(f.read_text()) if f.exists() else {}
    if name not in c: c[name] = round(R.printed_mass_g(mesh, "PLA", walls=2, infill=.10), 2); f.write_text(json.dumps(c, indent=1))
    return c[name]


def screw(name, link, head, axis, size, step, joins, style="pan", **kw):
    """head: underside of a pan head, or the top centre of a flat head."""
    M, L = size.split("x"); d = R.SCREWS[M]["d"]; axis = np.asarray(axis, float) / np.linalg.norm(axis)
    if style == "flat":      # 90 degree countersunk, as in the STEP (3.8 mm head for M2)
        h = .45 * d; s = Pos(0, 0, 0) * Cone(d / 2, .95 * d, h, align=HI) + Cylinder(d / 2, float(L), align=HI)
        s -= Box(.6 * d, .2 * d, .8) + Box(.2 * d, .6 * d, .8)
    else: s = P.screw(size)
    x = np.cross(axis, (0, 0, 1)); x = x if np.linalg.norm(x) > .1 else (1, 0, 0)
    return Screw(name, "screw", link, P.place(s, tuple(map(float, head)), z=tuple(map(float, -axis)), x=tuple(map(float, x))), part="screw_" + size.lower().replace(".", ""),
                 color="#c8ccd2", look="metal", step=step, size=size, head=tuple(map(float, head)), axis=tuple(axis.tolist()), joins=joins,
                 insert=[tuple((-axis * 40).tolist())], **kw)


# ---------------------------------------------------------------- the machine
def build():
    I = []; add = I.append; subs = {}; joints = []; feet = []; wires = []
    body = dict(link="body")

    # ---- internal frame, battery, covers
    fr, bc, tc = solid(53, 0), solid(52, 0), solid(56, 1)
    add(Item("frame", "printed", shape=fr, mass_g=print_mass("frame", fr), color=DARK, step=4, note="carries the servos, the boards and the battery (Internal-Frame-v121)", **body))
    bat = solid(55, 0)
    add(Item("battery", "bought", shape=bat, part="battery_14500", color="#1d3b2f", look="battery", step=5, insert=[(0, 0, -60)],
             note="Bambu Lab 14500 7.4 V 800 mAh, XH2.54 plug",
             touches={"frame": 34}, **body))      # clicks past two 0.4 mm lips along the bay on its way in
    add(Item("top_cover", "printed", shape=tc, mass_g=print_mass("top_cover", tc), color=ORANGE, step=3, insert=[(0, 0, 70)], note="the head and back; holds the display and the switch (Top-Cover-Enclosed)", **body))
    add(Item("bottom_cover", "printed", shape=bc, mass_g=print_mass("bottom_cover", bc), color=ORANGE, step=15, insert=[(0, 0, -60)], note="closes the belly (Bottom-Cover-v121)", **body))

    # ---- display and switch, both in the top cover
    n = np.array([.9397, 0, .342])                                             # display normal
    # the STEP holds two displays 2 mm apart; the detailed one pokes 1.7 mm into the cover roof, so it slides down to where the other sits
    ol = [shift(solid(10, k), np.array([.342, 0, -.9397]) * 1.9) for k in range(17)]
    add(Item("oled", "bought", shape=union(ol[:4] + ol[4:7]), part="oled_096_ssd1306", color="#14224a", look="pcb", step=3, insert=[tuple(-n * 8 - [0, 0, 60]), tuple(-n * 8)],
             visual=[(ol[0], "#14224a", "pcb"), (ol[1], "#0b0c10", "glass"), (ol[3], "#0b0c10", "glass"), (ol[4], "#b8772e", "plastic"), (shift(ol[2], n * 2.3), "#7fe9ff", "screen")],
             note="0.96 in SSD1306, I2C, SDA 33, SCL 35", **body))
    sw = [solid(18, k) for k in range(8)]
    add(Item("switch", "bought", shape=union(sw), part="switch", color="#17181c", step=3, insert=[(-30, 0, 30)], note="KCD1 rocker, snaps in from outside", touches={"top_cover": 13},   # its snap barbs, drawn unbent
            
             visual=[(sw[0], "#17181c", "plastic"), (union(sw[1:4]), "#c9a24a", "metal"), (union(sw[4:]), "#b3202a", "plastic")], **body))
    for k, z in enumerate((17.30, -12.58)):                                    # pilots found in the cover, beside the display
        add(screw(f"scr_oled{k}", "body", np.array(W(-7.7, 28.72, z)) - n * 1.0, n, "M2x5", 3, ("oled", "top_cover")))

    # ---- main board (hand-wired S2 Mini build), protoboard with the servo plugs, 5 V converter
    bd = _cad and _cad[17]["solids"]; big = [s["k"] for s in bd if s["vol"] > 2]
    parts = [solid(17, k) for k in big]; pcb = max(big, key=lambda k: next(s["vol"] for s in bd if s["k"] == k))
    add(Item("s2_mini", "bought", shape=union(parts), part="s2_mini", color="#5b2a86", look="pcb", step=8, insert=[(0, 0, 60)], note="Lolin S2 Mini (ESP32-S2)",
             visual=[(solid(17, pcb), "#5b2a86", "pcb"), (union([solid(17, k) for k in big if k != pcb]), "#c8ccd2", "metal")], **body))
    for k, z in enumerate((13.21, -7.19)):
        add(screw(f"scr_s2_{k}", "body", W(33.79, 24.09, z), (0, 0, -1), "M2x5", 9, ("s2_mini", "frame")))
    px, pz, top = 23.6, 2.32 - CZ, 23.2                                        # assumed: protoboard on the frame's two front pilots
    pb = Pos(px - 9.6, pz, top) * Box(22, 29.5, 1.6, align=LO)
    for z in (-10.06, 14.70): pb -= Pos(*W(2.04, 20, z)) * Cylinder(1.15, 20)
    add(Item("protoboard", "bought", part="perfboard_5x7", shape=to_mesh(pb), mass_g=2.6, color="#1f6b3a", look="pcb", step=8, insert=[(0, 0, 60)], note="piece of 5 x 7 cm perfboard, 8 x 3 pins", **body))
    hd = Pos(px - 10.6, pz, top + 1.6) * Box(16, 20.6, 14, align=LO)
    add(Item("servo_plugs", "bought", shape=to_mesh(hd), mass_g=5.0, color="#1b1b1b", step=10, insert=[(0, 0, 60)], note="the plugs on the servos' own leads", **body))
    for k, z in enumerate((14.70, -10.06)):
        add(screw(f"scr_pb{k}", "body", W(2.04, top + 1.6, z), (0, 0, -1), "M2x5", 9, ("protoboard", "frame")))
    bk = Pos(*W(33.5, 29.2, 2.4)) * (Box(17, 22, 1.2, align=LO) + Pos(0, 3, 1.2) * Box(7, 7, 3.2, align=LO))
    add(Item("buck", "bought", part="ubec_5v3a", shape=to_mesh(bk), mass_g=3.5, color="#214f9c", look="pcb", step=10, insert=[(0, 0, 60)], flex=True, note="turns the battery into 5 V; the drawing shows a bare module in shrink wrap", **body))

    # ---- four legs
    for h, (cs, cf, ct, ck) in CHILD.items():
        f = FOOT[h]; hip, ft = f"hip_{h}", f"foot_{f}"; sx = 1 if h[1] == "1" else -1; front = sx > 0
        pivot, _ = cyl(cs, 12, .8); c0 = np.array([pivot[0], pivot[1], 0])
        # hip servo sits in the frame, shaft up
        add(servo(f"servo_{h}", "body", cs, np.zeros(3), 6, [(0, 0, 60)]))
        ears = [c for c in _cad[cs]["solids"][11]["cyl"] if abs(c[0] - 1.1) < .01]
        for k, c in enumerate(ears):
            add(screw(f"scr_{h}_ear{k}", "body", W(c[1][0], 24.47, c[1][2]), (0, 0, -1), "M2x5", 7, (f"servo_{h}", "frame")))
        # femur with its two horns
        fm = solid(cf, 0); add(Item(f"femur_{h}", "printed", hip, fm, mass_g=print_mass(f"femur_{h}", fm), color=ORANGE, step=1, note=f"the hip joint: it holds two horns, one for the hip and one for the foot servo ({h}-v117)"))
        add(Item(f"horn_{h}", "bought", hip, bored_horn(solid(cs, 13), pivot, (0, 0, 1)), mass_g=.45, color="#f2efe6", step=1, insert=[(0, 0, -25)], note="one-sided horn from the servo bag",
                 touches={f"femur_{h}": 4, f"servo_{h}": 12}))      # pressed 0.13 mm into its seat; spline teeth
        # foot servo: the front pair in the STEP sits 0.3 mm off the femur's horn seat and has no horn, so both come from the rear pair
        rear = {"R1": 6, "L1": 9}.get(h, ck); T = MIRROR if front else np.eye(4)
        ref = move(solid(rear, 11), T).bounds.mean(0); fix = ref - solid(ck, 11).bounds.mean(0)
        s = solid(ck, 11).bounds.mean(0) + fix; q = solid(ck, 12).bounds.mean(0) + fix
        shaft = q - s; shaft[2] = 0; shaft /= np.linalg.norm(shaft)            # out of the servo, into the femur's horn
        # the STEP also draws every foot group 1.3 mm deeper than the horn seat in the femur allows (50 mm3 of overlap): seat it
        deep = -SEAT * shaft; fix = fix + deep; q = q + deep; a0 = cyl(ck, 12, .8)[0] + fix
        hn = move(solid(rear, 13), T); hn = trimesh.Trimesh(hn.vertices, hn.faces if not front else hn.faces[:, ::-1])
        if hn.volume < 0: hn.invert()
        hn = shift(hn, deep)
        add(Item(f"horn_{f}", "bought", hip, bored_horn(hn, a0, shaft), mass_g=.45, color="#f2efe6", step=1, insert=[tuple(-shaft * 25)], note="one-sided horn from the servo bag",
                 touches={f"femur_{h}": 6, f"servo_{f}": 12}))      # pressed 0.1 mm into its seat; spline teeth
        # horn screws, from outside, through the femur into the horn arm
        z0 = 39.36; k = 1 / math.sqrt(2) * 11.43                               # 11.43 mm from the shaft in the STEP
        arm = np.array([k * sx, k * np.sign(pivot[1]), 0])
        add(screw(f"scr_{h}_arm", hip, pivot * [1, 1, 0] + arm + [0, 0, z0], (0, 0, -1), "M2x5", 2, (f"femur_{h}", f"horn_{h}"), "flat"))
        add(screw(f"scr_{h}_hub", hip, pivot * [1, 1, 0] + [0, 0, z0], (0, 0, -1), "M2.5x6", 12, (f"femur_{h}", f"horn_{h}", f"servo_{h}"), "flat"))
        far = (fm.vertices - a0) @ shaft; r = np.linalg.norm(np.cross(fm.vertices - a0, shaft), axis=1); face = a0 + shaft * far[r < 6].max()
        arm2 = hn.bounds.mean(0) - a0; arm2 -= shaft * (arm2 @ shaft); arm2 *= 11.43 / np.linalg.norm(arm2)
        add(screw(f"scr_{f}_arm", hip, face + arm2, -shaft, "M2x5", 2, (f"femur_{h}", f"horn_{f}"), "flat"))
        add(screw(f"scr_{f}_hub", hip, face, -shaft, "M2.5x6", 14, (f"femur_{h}", f"horn_{f}", f"servo_{f}"), "flat"))
        # foot shell round its servo
        sh = shift(solid(ct, 0), fix)
        add(Item(f"foot_{f}", "printed", ft, sh, mass_g=print_mass(f"foot_{f}", sh), color=ORANGE, step=1, note=f"the foot; its servo sits inside ({f}-v117)"))
        add(servo(f"servo_{f}", ft, ck, fix, 2, [tuple(shaft * 45)]))
        for k, c in enumerate([c for c in _cad[ck]["solids"][11]["cyl"] if abs(c[0] - 1.1) < .01]):
            p = (A @ [*c[1], 1])[:3] + fix; v = (solid(ck, 11).vertices + fix - p) @ shaft
            ring = np.linalg.norm(np.cross(solid(ck, 11).vertices + fix - p, shaft), axis=1) < 1.3
            add(screw(f"scr_{f}_ear{k}", ft, p + shaft * v[ring].max(), -shaft, "M2x5", 3, (f"servo_{f}", f"foot_{f}")))
        # joints
        lo, hi = LIMIT[h]; c = STAND[h]
        joints.append(Joint(h, "body", hip, tuple(np.round([*pivot[:2], 36], 3).tolist()), (0, 0, 1), math.radians(lo - c), math.radians(hi - c), servo=f"servo_{h}", centre_deg=c, pin=f"GPIO{PINS[h]}"))
        c = STAND[f]; ax = np.array(AXIS[f]) / math.sqrt(2)
        # 5 degrees past the commanded range: the gears' own end stop, as sesame-ml has it. The firmware never commands it.
        joints.append(Joint(f, hip, ft, tuple(np.round(q, 3).tolist()), tuple(ax.tolist()), math.radians(-5 - c), math.radians(185 - c), servo=f"servo_{f}", centre_deg=c, pin=f"GPIO{PINS[f]}"))
        low = sh.vertices[sh.vertices[:, 2] < sh.bounds[0][2] + 2.5]; mid = (low.min(0) + low.max(0)) / 2; r = 4.0
        feet.append(Foot(ft, tuple(np.round([mid[0], mid[1], sh.bounds[0][2] + r], 3).tolist()), r))
        subs[f"hip {h}"] = dict(items=[f"femur_{h}", f"horn_{h}", f"horn_{f}", f"scr_{h}_arm", f"scr_{f}_arm"], step=11, insert=[(0, 0, 50)])
        subs[f"leg {f}"] = dict(items=[f"foot_{f}", f"servo_{f}", f"scr_{f}_ear0", f"scr_{f}_ear1"], step=13, insert=[tuple((-shaft * 50).tolist())])
        lead = solid(ck, 9).bounds.mean(0) + fix; root = np.array([13.0 * sx * .6 + 13, 7 * np.sign(pivot[1]), top + 14])
        wires.append(Wire(f"lead_{f}", [(ft, tuple(lead.round(2).tolist())), (hip, tuple((q + [0, 0, 16]).round(2).tolist())), (hip, tuple((pivot * [1, 1, 0] * .98 + arm * .6 + [0, 0, 32]).round(2).tolist())),
                                        ("body", (float(pivot[0] - 12 * sx), float(pivot[1] - 7 * np.sign(pivot[1])), 24.0)), ("body", tuple(root.round(2).tolist()))], 250, d=3.0))
        lead = solid(cs, 9).bounds.mean(0)
        wires.append(Wire(f"lead_{h}", [("body", tuple(lead.round(2).tolist())), ("body", (float(lead[0]), float(lead[1] - 7 * np.sign(lead[1])), 24.0)), ("body", tuple(root.round(2).tolist()))], 250, d=3.0))

    # ---- cover screws, all from below
    for k, (x, z) in enumerate(((-7.6, 18.31), (-7.6, -13.55), (62.06, 19.17), (62.06, -14.40))):
        add(screw(f"scr_top{k}", "body", W(x, 20.70, z), (0, 0, 1), "M2x5", 14, ("frame", "top_cover")))
    for k, x in enumerate((-3.44, 56.69)):
        add(screw(f"scr_bot{k}", "body", W(x, 5.0, 2.38), (0, 0, 1), "M2x5", 16, ("bottom_cover", "frame")))
    subs["top cover"] = dict(items=["top_cover", "oled", "switch", "scr_oled0", "scr_oled1"], step=13, insert=[(0, 0, 70)])

    # exploded picture: a leg moves out as a group, then its own parts spread from there
    for i in I:
        h = i.link[-2:] if i.link != "body" else None; own = np.asarray(i.insert[0], float)
        if h:
            j = next(j for j in joints if j.child == i.link); side = np.sign([j.origin[0], j.origin[1]])
            base = np.array([*side, 0]) * (28 if i.link.startswith("hip") else 62) + ([0, 0, 22] if i.link.startswith("hip") else [0, 0, 0])
            own = own / np.linalg.norm(own) * (0 if i.kind == "printed" else 14 if i.kind == "bought" else 24); i.explode = tuple((base + own).round(1).tolist())
        elif i.name in ("oled", "scr_oled0", "scr_oled1"): i.explode = (70 if i.name == "oled" else 52, 0, 75)
        elif i.name == "top_cover": i.explode = (0, 0, 95)
        elif i.name == "switch": i.explode = (-40, 0, 125)
        elif i.name == "frame": i.explode = (0, 0, 0)
        elif own[2] > 0: i.explode = (0, 0, {"servo": 28, "scr": 46}.get(i.name.split("_")[0], 34))
        else: i.explode = (0, 0, {"battery": -28, "bottom_cover": -55}.get(i.name, -72 if i.name.startswith("scr_bot") else -14))

    joints.sort(key=lambda j: ORDER.index(j.name))
    m = Machine("sesame", "Sesame", "Dorian Todd's open-source four-legged robot (Apache-2.0), read from its published CAD.", root="body", items=I, joints=joints, feet=feet, wires=wires,
                steps=STEPS, pins={**{n: f"GPIO{p}" for n, p in PINS.items()}, "OLED_SDA": "GPIO33", "OLED_SCL": "GPIO35"},
                supply=dict(v_bus=5.0, i_max=3.0, r_source=.15, battery_wh=5.92, battery="battery_14500"),
                remove={'battery': {'first': ['bottom_cover', 'scr_bot*'], 'path': [(0, 0, -60)]}},
                stand={j.name: 0.0 for j in joints}, extra_parts=EXTRA, gait=GAIT, nets=NETS,
                poses={"stand": {j.name: 0.0 for j in joints}, "rest": {j.name: math.radians(90 - j.centre_deg) for j in joints}})
    m.meta = dict(after=AFTER, drawn_by="Dorian Todd's published CAD", tools=["A fire-safe LiPo bag to charge the battery in. It is not in the price.", "Soldering iron and solder, wire cutters and strippers, a small saw or strong cutters for the perfboard.", "A multimeter, to find plus and minus, look for shorts and measure 5 V.", "Battery rules: this robot does not watch its battery. Stop when it slows down or restarts, switch off and unplug it. Keep it unplugged when you put it away. Charge it only with the charger from the list, never alone, plugged into a computer or a plain 5 V 1 to 2 A USB adapter: its maker warns of fire with fast phone chargers.", "The original design is short of power: with all eight servos pushing hard it needs about 6.5 A, and its converter and battery give 3 A. It walks, but it can restart under load.", "Keep the thin wires of the battery plug as short as you can: they are the weakest part.", "Tape and a pen, to label the servo leads.", "To charge the battery later: switch off, take out the two bottom screws, lift off the bottom cover and pull the battery's plug apart."],
                  root_origin=(0, 0, 15.11), imu_pos=(0, 0, 40), foot_mu=.8, wire_mass_g=9.0, wire_note="harness beyond the servo leads: 22/30 AWG, shrink wrap, zip ties (guess)",
                  subassemblies=subs, source="github.com/dorianborian/sesame-robot, commit fe4a1aa", license="Apache-2.0",
                  held_by={"battery": "bottom cover closes its bay", "switch": "its own snap barbs", "buck": "foam tape and the wire bundle", "servo_plugs": "friction on the pins"},
                  hulled=HULLED, servo_frames=FRAMES)
    return m


def bored(c):
    """Splined shaft with the M2.5 thread a metal-gear MG90S has (tap hole 2.05); the STEP's SG90 shaft has a 1.6 bore."""
    s = solid(c, 12); p, d = cyl(c, 12, .8); a = P.place(Cylinder(1.025, 60), tuple(map(float, p)), z=tuple(map(float, d)), x=perp(d))
    return cut(s, a)


def bored_horn(m, p, d):
    """The bag's horn lets the M2.5 screw through (2.6)."""
    return cut(m, P.place(Cylinder(1.3, 60), tuple(map(float, p)), z=tuple(map(float, d)), x=perp(d)))


def perp(d): return (0, 0, 1) if abs(d[2]) < .5 else (1, 0, 0)


def servo_frame(c, fix=0.0):
    """(origin on the shaft at the underside of the ears, shaft direction, direction body -> shaft end): partslib's servo frame."""
    p, _ = cyl(c, 12, .8); v = solid(c, 11).vertices; z = solid(c, 12).bounds.mean(0) - v.mean(0); mid = solid(c, 0).bounds.mean(0)
    d = cyl(c, 12, .8)[1]; d = d * np.sign(d @ (p - mid) or z @ d); d = d if (solid(c, 12).bounds.mean(0) - mid) @ d > 0 else -d
    o = p + d * ((v - p) @ d).min(); x = o - mid; x = x - d * (x @ d)
    return o + fix, d, x / np.linalg.norm(x)


def servo(name, link, c, fix, step, insert):
    FRAMES[name] = tuple(tuple(map(float, a)) for a in servo_frame(c, fix))
    # the STEP's three stiff lead stubs are picture only: real leads bend. The 0.1 mm side labels stay.
    case = shift(union([solid(c, k) for k in (0, 1, 2, 7, 11)]), fix); sp = shift(bored(c), fix); lead = shift(union([solid(c, k) for k in (8, 9, 10)]), fix)
    return Item(name, "bought", link, union([case, sp]), part="mg90s", color="#22252b", step=step, insert=insert, note="MG90S, 180 degree, metal gears",
                visual=[(case, "#2a2d35", "plastic"), (sp, "#d8b25a", "metal"), (lead, "#c8641e", "rubber")],
                touches={"frame": 22})    # the 0.1 mm labels squeezed in a pocket drawn with no clearance


STEPS = [Step(1, "Sort the leg prints", "Lay out the four hip joints (R1, R2, L1 and L2 in the printing list) and four feet. Press a one-sided servo horn into each of the two seats of every hip joint, short side first."),
         Step(2, "Fix the horns, load the feet", "Drive one M2 x 5 through each horn's second hole. Slide a servo into each foot, shaft at the top, lead through the slot. Write each servo's name (its foot: L3, L4, R3 or R4) on a piece of tape on its lead now: they look the same later."),
         Step(3, "Screw the feet; load the top cover", "Two M2 x 5 hold each foot servo. Now the top cover: solder four thin wires, 15 cm each, to the display and one power wire to each leg of the switch while both still lie on the table. Then snap the switch into the cover, slide in the display and clamp it with two M2 x 5, only until it no longer moves."),
         Step(4, "Lay out the frame", "Turn the frame so that the notch in the middle of one short side points away from you: that is the front (the printed guide marks it with an arrow). Left and right are the robot's own."),
         Step(5, "Battery", "Put the pack into the bay from below, leads up through the slot. Do not plug it in yet. The plug with loose leads from the parts list (the pigtail) goes to the switch and the converter as the Wiring chart shows, and mates with the battery's own plug. Its wire colours are not always the right way round: find battery + and - with a meter first, whatever the colours say. Slide heat shrink on each wire before you solder it.", view=(1, -1, -.7)),
         Step(6, "Four hip servos", "Label the leads L1, L2, R1 and R2 first. Drop the servos in, shafts up and at the outer corners. Do not pinch the leads."),
         Step(7, "Screw the hip servos", "Two M2 x 5 in each. They bite only about 2 mm of plastic: stop when the head touches, and do not turn them in twice."),
         Step(8, "Boards", "S2 Mini with its USB port to the rear, protoboard in front. Before this, solder eight 3-pin headers to the protoboard and the wires of the Wiring chart to both boards."),
         Step(9, "Screw the boards", "Two M2 x 5 in each, gently: stop when the head touches."),
         Step(10, "Plug in and calibrate", "Cut the 3-pin plug off the 5 V converter's output and solder its wires as in the Wiring chart. Stick it down with foam tape beside the boards. No servo plugged in, switch off, the battery's plug pulled apart: connect the USB cable and load firmware/sesame-firmware-main.ino from github.com/dorianborian/sesame-robot with the Arduino IDE, as Load the program says (after the last step). Pull the USB cable out: never have USB and battery connected together. The servos go in later in this step, orange wire to the signal pin, red to 5 V in the middle, brown to ground, in this order: 0 R1, 1 R2, 2 L1, 3 L2, 4 R4, 5 R3, 6 L3, 7 L4. First, with no servo plugged in, check with the meter that 5 V and ground are not joined; then plug in the battery, switch on and measure 5 V, plus and minus in the right places, on the servo pins. Switch off, plug in the servos, switch on again. Join the robot's own Wi-Fi, Sesame-Controller (its published password is 12345678), with your phone and tap Stand. Every shaft must turn there and hold, and nothing may be fixed to a shaft yet."),
         Step(11, "Hip joints on", "With the servos holding Stand, press each hip joint on at 45 degrees."),
         Step(12, "Hip centre screws", "One M2.5 x 6 machine screw into each hip shaft. Before that, with the power off, turn each hip by hand through its range: it must not touch the body. If it does, pull it off and set it one tooth back. The original uses 5 mm screws, which hold by only two or three turns; if a 6 mm one bottoms out before its head touches, use the 5 mm one."),
         Step(13, "Legs on, cover on", "Switch on, tap Stand and press the legs on while the servos hold still. Then switch off, bundle the wires and lower the top cover."),
         Step(14, "Leg centre screws, cover screws", "One M2.5 x 6 per leg. Four M2 x 5 from below hold the top cover.", view=(1, -1, -.7)),
         Step(15, "Bottom cover", "Press the wires into their channels and close the bottom.", view=(1, -1, -.7)),
         Step(16, "Last two screws", "Two M2 x 5 from below.", view=(1, -1, -.7))]

AFTER = [("Load the program", """1. Install Arduino IDE 2. In its preferences add this address for more boards: https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json. In the Boards Manager install "ESP32 by Espressif Systems". In the Library Manager install ESP32Servo, exactly 3.0.9 (newer ones can move the wrong servos), Adafruit SSD1306 and Adafruit GFX Library.
2. From github.com/dorianborian/sesame-robot open firmware/sesame-firmware-main.ino. The file must lie in a folder named sesame-firmware-main, together with all the .h files beside it.
3. In that file only the two "S2 Mini" lines may be active, without // in front: the I2C pins 33 and 35, and servoPins {1, 2, 4, 6, 8, 10, 13, 14}. The same lines for the other boards must have // in front.
4. Under Tools choose: board "LOLIN S2 Mini", USB CDC On Boot "Enabled", Partition Scheme "Default 4MB with spiffs", and the port of your board. Press Upload. If it does not start, hold the button marked 0, press RST once, let go of 0 and upload again.
5. Pull the USB cable out before you connect the battery."""),
         ("First walk", """Do this when the last screw is in. Set the robot on a clear floor, not on a table, and switch it on. The face appears.
Join the Wi-Fi Sesame-Controller with your phone (password 12345678). The control page opens by itself; if not, open 192.168.4.1. Everyone near you can read that password: change AP_PASS near the top of the program if you do not want visitors.
Tap Stand. All four legs must come up evenly. Tap Rest: it must lie down flat. Then hold the up arrow: it walks as long as you hold it. STOP ALL ends any movement.
Charge the battery outside the robot, with its own charger, and stay near it."""),
         ("If it does not work", """Nothing lights up: switch off, take out the battery and measure it. Below about 6 V it is empty. Then look for 5 V on the converter's output.
The face stays dark but the Wi-Fi is there: check the display's four wires. SDA goes to 33, SCL to 35.
One leg moves the wrong way or another leg moves instead: its plug sits on the wrong pins. The order is in step 10.
A leg stands crooked: switch off, undo its centre screw, tap Stand with the joint off and press it on again, one tooth further.
It restarts when it moves: the battery is low, or a joint is stuck. If both are fine, open Settings on the control page and raise "Motor Current Delay" a little.
A servo hums and gets hot: switch off at once. Something blocks that joint."""),
         ]

EXTRA = [("pin_header_36", 1, "eight 3-pin plugs for the servos on the protoboard"), ("usb_c_cable", 1, "flashing"), ("wire_22awg", 1, "power"),
         ("wire_30awg", 1, "signals"), ("heat_shrink", 1, "OLED, switch and battery joints"), ("zip_ties", 1, "wire bundles"), ("xh254_pigtail", 1, "plug for the battery: solder it to the switch and the converter"), ("charger_7v4_xh254", 1, "battery charger")]

NETS = [("battery.+", "switch.1", "22 AWG red"), ("switch.2", "buck.IN+", "22 AWG red"), ("battery.-", "buck.IN-", "22 AWG black"), ("buck.OUT+", "servo_plugs.5V", "22 AWG red"),
        ("buck.OUT-", "servo_plugs.GND", "22 AWG black"), ("buck.OUT+", "s2_mini.VBUS", "22 AWG red"), ("buck.OUT-", "s2_mini.GND", "22 AWG black"), ("s2_mini.3V3", "oled.VCC", "30 AWG"),
        ("s2_mini.GND", "oled.GND", "30 AWG"), ("s2_mini.33", "oled.SDA", "30 AWG"), ("s2_mini.35", "oled.SCL", "30 AWG")] + \
       [(f"s2_mini.{p}", f"servo_plugs.{n}", "30 AWG") for n, p in PINS.items()]

# movement-sequences.h runWalkPose, as [(channel, degrees), ...] groups; the firmware waits 20 ms after each channel and 100 ms after each group
GAIT = dict(kind="keyframes", frame_ms=100, servo_ms=20, order=ORDER, stand_deg=STAND,
            start=[[], [("R3", 143), ("L4", 148)]],
            loop=[[("R1", 170), ("L2", 106), ("L1", 78), ("R2", 18)], [("R3", 171), ("L4", 176), ("L3", 38), ("R4", 42)],
                  [("L1", 10), ("R2", 76), ("R1", 102), ("L2", 164)], [("L3", 10), ("R4", 14), ("R3", 143), ("L4", 148)]])
