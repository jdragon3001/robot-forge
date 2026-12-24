"""Runs inside Blender: builds the studio, puts recorded matrices on the parts, renders frames that are still missing.
blender -b --factory-startup -P film/stage.py -- job.json      (all choices are made outside, in shots.py and stills.py)"""
import json, math, os, re, sys, time
import bpy, numpy as np
from mathutils import Matrix, Quaternion, Vector

JOB = json.load(open(sys.argv[sys.argv.index("--") + 1])); Z = np.load(JOB["npz"]); MACH = json.load(open(JOB["machine"]))
BORN = time.time(); ITEMS = MACH["items"]; R = JOB["R"]; GUIDE = JOB["style"] == "guide"; S = bpy.context.scene
LEAN = JOB["engine"] == "cycles" and sys.platform != "darwin"      # no GPU: leave out what costs much and shows little
srgb = lambda h: [((c / 255) / 12.92 if c / 255 <= 0.04045 else ((c / 255 + 0.055) / 1.055) ** 2.4) for c in (int(h[i:i + 2], 16) for i in (1, 3, 5))]


# ---------------------------------------------------------------- render settings
def settings():
    r = S.render; r.resolution_x, r.resolution_y = JOB["res"]; r.resolution_percentage = 100; r.fps = JOB.get('fps', 30)
    r.image_settings.file_format = "PNG"; r.image_settings.color_mode = "RGBA" if GUIDE else "RGB"; r.image_settings.compression = 15; r.use_overwrite = True
    S.render.film_transparent = GUIDE
    if JOB["engine"] == "cycles":
        r.engine = "CYCLES"; c = S.cycles; p = bpy.context.preferences.addons["cycles"].preferences; mac = sys.platform == "darwin"
        if mac: p.compute_device_type = "METAL"; p.get_devices(); [setattr(d, "use", d.type == "METAL") for d in p.devices]
        c.device = "GPU" if mac else "CPU"; c.samples = JOB["samples"]; c.use_adaptive_sampling = True; c.adaptive_threshold = JOB.get("noise", 0.03); c.use_denoising = True
        c.denoiser = "OPENIMAGEDENOISE"; c.denoising_use_gpu = mac; c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        c.max_bounces = 3 if LEAN else 5; c.diffuse_bounces = 1 if LEAN else 2; c.glossy_bounces = 2 if LEAN else 3; c.transmission_bounces = 2; c.sample_clamp_indirect = 4; c.caustics_reflective = c.caustics_refractive = False
        if LEAN: c.denoising_prefilter = "FAST"; c.denoising_quality = "BALANCED"
        r.use_persistent_data = True
    else:
        r.engine = "BLENDER_EEVEE"; e = S.eevee; e.taa_render_samples = JOB["samples"]; e.use_shadows = True; e.use_raytracing = True; e.ray_tracing_method = "SCREEN"
        o = e.ray_tracing_options; o.resolution_scale = "1"; o.trace_max_roughness = 0.6; o.use_denoise = True; e.use_fast_gi = True; e.fast_gi_distance = R * 0.8
        e.shadow_ray_count = 2; e.shadow_step_count = 8; e.use_bokeh_jittered = True; e.use_overscan = True; e.overscan_size = 5
    r.use_motion_blur = bool(JOB.get("blur")) and not GUIDE; r.motion_blur_shutter = 0.45
    S.display_settings.display_device = "sRGB"
    S.view_settings.view_transform = "Standard" if GUIDE else "AgX"; S.view_settings.look = "None" if GUIDE else "AgX - Medium High Contrast"
    S.view_settings.exposure = JOB.get("exposure", 0)
    w = bpy.data.worlds.get("w") or bpy.data.worlds.new("w"); S.world = w; w.use_nodes = True; bg = w.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (1, 1, 1, 1) if GUIDE else (0.6, 0.75, 1, 1); bg.inputs[1].default_value = 0.75 if GUIDE else 0.0


# ---------------------------------------------------------------- materials
class Nodes:
    def __init__(s, m): m.use_nodes = True; s.t = m.node_tree; s.b = s.t.nodes["Principled BSDF"]
    def new(s, kind, **kw):
        n = s.t.nodes.new(kind); ins = kw.pop("ins", {})
        for k, v in kw.items(): setattr(n, k, v)
        for k, v in ins.items(): s.put(n, k, v)
        return n
    def put(s, n, k, v):
        if isinstance(v, bpy.types.NodeSocket): s.t.links.new(v, n.inputs[k])
        else: n.inputs[k].default_value = v
    def math(s, op, a, b=0.0, c=0.0, clamp=False): return s.new("ShaderNodeMath", operation=op, use_clamp=clamp, ins={0: a, 1: b, 2: c}).outputs[0]


def principled(b, **kw):
    for k, v in kw.items(): b.inputs[k.replace("_", " ")].default_value = v


def material(look, color, axis):
    key = f"{look}{color}{axis}"
    if key in bpy.data.materials: return bpy.data.materials[key]
    m = bpy.data.materials.new(key); n = Nodes(m); b = n.b; c = srgb(color); lum = sum(c) / 3; b.inputs["Base Color"].default_value = (*c, 1)
    pos = n.new("ShaderNodeTexCoord").outputs["Object"]; xyz = n.new("ShaderNodeSeparateXYZ", ins={0: pos}).outputs[axis]
    if GUIDE: principled(b, Roughness=0.75, Specular_IOR_Level=0.25); return m
    if look == "plastic":
        # printed: 0.2 mm layers seen close by, soft uneven bands from afar
        c2 = [max(x, 0.012) for x in c]; b.inputs["Base Color"].default_value = (*c2, 1)
        flat = n.new("ShaderNodeCombineXYZ", ins={0: n.math("MULTIPLY", xyz, 1.0)}).outputs[0]
        band = n.new("ShaderNodeTexNoise", ins={"Vector": flat, "Scale": 1100.0, "Detail": 2.0}).outputs["Fac"]
        grain = n.new("ShaderNodeTexNoise", ins={"Vector": pos, "Scale": 2600.0, "Detail": 2.0}).outputs["Fac"]
        rough = n.math("ADD", 0.36, n.math("ADD", n.math("MULTIPLY", band, 0.16), n.math("MULTIPLY", grain, 0.06)))
        if LEAN: principled(b, Roughness=0.46)
        else: n.put(b, "Roughness", rough)
        wave = n.math("SINE", n.math("MULTIPLY", xyz, 2 * math.pi / 0.0002)); near = n.new("ShaderNodeValue"); near.name = "layers"; near.outputs[0].default_value = 0
        h = n.math("ADD", n.math("MULTIPLY", n.math("MULTIPLY", wave, near.outputs[0]), 0.000006), n.math("MULTIPLY", band, 0.00002))
        bump = n.new("ShaderNodeBump", ins={"Height": h, "Strength": 0.55, "Distance": 1.0}); bump.name = "relief"; n.put(b, "Normal", bump.outputs[0])
        principled(b, Specular_IOR_Level=0.45, Subsurface_Weight=0.06 if lum > 0.05 and not LEAN else 0, Subsurface_Scale=0.0012)
        b.inputs["Subsurface Radius"].default_value = (1, 0.4, 0.25)
    elif look == "metal": principled(b, Metallic=1.0, Roughness=0.24); b.inputs["Base Color"].default_value = (*[0.35 + 0.5 * x for x in c], 1)
    elif look == "pcb": principled(b, Roughness=0.32, Specular_IOR_Level=0.6, Coat_Weight=0.5, Coat_Roughness=0.15)
    elif look in ("screen", "glass", "screenlit"): principled(b, Roughness=0.06, Coat_Weight=1.0, Coat_Roughness=0.03); b.inputs["Base Color"].default_value = (0.004, 0.004, 0.006, 1)
    elif look == "battery":
        principled(b, Roughness=0.28, Coat_Weight=0.6, Coat_Roughness=0.12)      # shrink wrap: glossy, slightly wavy
        w = n.new("ShaderNodeTexNoise", ins={"Vector": pos, "Scale": 90.0, "Detail": 1.0}).outputs["Fac"]
        n.put(b, "Normal", n.new("ShaderNodeBump", ins={"Height": n.math("MULTIPLY", w, 0.0004), "Strength": 0.35, "Distance": 1.0}).outputs[0])
    elif look == "rubber": principled(b, Roughness=0.8, Specular_IOR_Level=0.3)
    return m


def injected(i, look, color):
    """Bought plastic (servo cases, horns) is moulded, not printed: smooth, no layers."""
    m = bpy.data.materials.get(f"mould{color}") or bpy.data.materials.new(f"mould{color}"); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]
    c = [max(x, 0.014) for x in srgb(color)]; b.inputs["Base Color"].default_value = (*c, 1); principled(b, Roughness=0.34, Specular_IOR_Level=0.5); return m


# ---------------------------------------------------------------- parts
def parts():
    bpy.ops.object.select_all(action="SELECT"); bpy.ops.object.delete()
    bpy.ops.import_scene.gltf(filepath=JOB["glb"], merge_vertices=True); by = {i["name"]: k for k, i in enumerate(ITEMS)}; obs = [[] for _ in ITEMS]
    for o in [o for o in S.objects if o.type == "MESH"]:
        name = re.sub(r"\.\d{3}$", "", o.name); k = by.get(name.rsplit("|", 1)[0])
        if k is None: print("unknown node", o.name); continue
        o.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ o.matrix_world); o.parent = None; o.matrix_world = Matrix(); o.rotation_mode = "QUATERNION"; obs[k].append(o)
        mat = o.data.materials[0].name if o.data.materials else ""; g = re.match(r"(\w+):(#[0-9a-fA-F]{6})", mat); look, col = g.groups() if g else (ITEMS[k]["look"], ITEMS[k]["color"])
        ax = int(np.argmin(ITEMS[k]["size"])); o["look"] = look; o["col"] = col
        o.data.materials.clear(); o.data.materials.append(injected(k, look, col) if look == "plastic" and ITEMS[k]["kind"] != "printed" and not GUIDE else material(look, col, ax))
        soften(o, ITEMS[k])
    dg = bpy.context.evaluated_depsgraph_get()                     # rounded edges are worked out once, not again for each frame
    for o in [o for os_ in obs for o in os_ if o.modifiers]: me = bpy.data.meshes.new_from_object(o.evaluated_get(dg), depsgraph=dg); o.modifiers.clear(); o.data = me
    print("triangles", sum(len(o.data.loop_triangles) or len(o.data.polygons) for os_ in obs for o in os_), f"{time.time() - BORN:.0f} s to load", flush=True)
    for o in [o for o in S.objects if o.type == "EMPTY"]: bpy.data.objects.remove(o)
    return obs


def soften(o, item):
    """A hair of a rounded edge catches the light; perfectly sharp edges look like CAD."""
    if GUIDE or item["kind"] == "screw" or max(item["size"]) < 6 or not JOB.get("bevel", True): return
    d = o.modifiers.new("dissolve", "DECIMATE"); d.decimate_type = "DISSOLVE"; d.angle_limit = math.radians(1.0)
    b = o.modifiers.new("bevel", "BEVEL"); b.width = 0.0003 if item["kind"] == "printed" else 0.0002; b.segments = 2; b.limit_method = "ANGLE"; b.angle_limit = math.radians(38); b.use_clamp_overlap = True; b.harden_normals = False
    o.data.shade_smooth(); w = o.modifiers.new("wn", "WEIGHTED_NORMAL"); w.keep_sharp = False; w.weight = 80


def face(obs):
    """Lit pixels just above every screen, one picture per mood; the mood is keyed."""
    out = []
    for f in JOB.get("faces", []):
        c, u, v = Vector(f["c"]), Vector(f["u"]), Vector(f["v"])     # centre and half-width/half-height vectors, metres, design pose
        for mood, path in enumerate(f["images"]):
            me = bpy.data.meshes.new("face"); me.from_pydata([c - u - v, c + u - v, c + u + v, c - u + v], [], [(0, 1, 2, 3)])
            uv = me.uv_layers.new(); [setattr(uv.data[i], "uv", p) for i, p in enumerate([(0, 0), (1, 0), (1, 1), (0, 1)])]
            o = bpy.data.objects.new("face", me); S.collection.objects.link(o); o.rotation_mode = "QUATERNION"
            m = bpy.data.materials.new("oled"); n = Nodes(m); im = n.new("ShaderNodeTexImage", interpolation="Linear"); im.image = bpy.data.images.load(path)
            out_ = n.t.nodes["Material Output"]; em = n.new("ShaderNodeEmission", ins={0: im.outputs[0], 1: 0.9 if GUIDE else 5.0}); tr = n.new("ShaderNodeBsdfTransparent")
            mix = n.new("ShaderNodeMixShader", ins={0: im.outputs[0], 1: tr.outputs[0], 2: em.outputs[0]}); n.t.links.new(mix.outputs[0], out_.inputs[0]); m.surface_render_method = "BLENDED"
            me.materials.append(m); o.visible_shadow = False; out.append((o, f["item"], mood))
    return out


# ---------------------------------------------------------------- studio
def studio(obs):
    hub = bpy.data.objects.new("hub", None); S.collection.objects.link(hub); L = {}
    def area(name, pos, aim, size, watts, col=(1, 1, 1), shape="RECTANGLE", spread=180):
        l = bpy.data.lights.new(name, "AREA"); l.shape = shape; l.size, l.size_y = size[0] * R, size[1] * R; l.energy = watts * R * R; l.color = col; l.spread = math.radians(spread)
        o = bpy.data.objects.new(name, l); S.collection.objects.link(o); o.location = Vector(pos) * R; o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = (Vector(aim) - Vector(pos)).to_track_quat("-Z", "Y"); o.parent = hub; L[name] = (l, watts * R * R); return o
    if GUIDE:
        s = bpy.data.lights.new("sun", "SUN"); s.energy = 2.2; s.angle = 0.5; o = bpy.data.objects.new("sun", s); S.collection.objects.link(o); o.rotation_euler = (0.6, 0.25, 0.3); return hub, L, o
    # Units: the robot's half diagonal. Angles are round the robot, with the camera at 0: every shot turns the whole set to its own camera.
    def lamp(name, az, el, dist, aim, *rest): a, e = math.radians(az), math.radians(el); area(name, (dist * math.cos(e) * math.cos(a), dist * math.cos(e) * math.sin(a), dist * math.sin(e) + aim), (0, 0, aim), *rest)
    lamp("top", 165, 66, 3.1, 0.2, (2.2, 1.0), 105, (1, 0.97, 0.93))          # from behind and above: sheen on every upper face
    lamp("key", -62, 34, 3.0, 0.35, (1.0, 1.0), 74, (1, 0.95, 0.89))          # far to one side, so forms turn from light to dark
    lamp("rimL", 122, 20, 3.0, 0.4, (0.45, 2.6), 190, (0.86, 0.93, 1))
    lamp("rimR", -135, 24, 3.2, 0.4, (0.45, 2.6), 230, (0.86, 0.93, 1))
    lamp("fill", 25, 12, 4.4, 0.4, (3.0, 2.0), 14, (0.8, 0.9, 1))
    bpy.ops.mesh.primitive_plane_add(size=400 * R); fl = bpy.context.object; m = bpy.data.materials.new("floor"); n = Nodes(m)
    pos = n.new("ShaderNodeTexCoord").outputs["Object"]; sm = n.new("ShaderNodeTexNoise", ins={"Vector": pos, "Scale": 2.2 / R, "Detail": 4.0}).outputs["Fac"]
    if LEAN: principled(n.b, Roughness=0.12)
    else: n.put(n.b, "Roughness", n.math("ADD", 0.07, n.math("MULTIPLY", sm, 0.10)))
    principled(n.b, Specular_IOR_Level=0.55); n.b.inputs["Base Color"].default_value = (0.0025, 0.0025, 0.003, 1)
    fl.data.materials.append(m); fl.name = "floor"; no = bpy.data.collections.new("no floor"); no.objects.link(fl)
    for c in no.collection_objects: c.light_linking.link_state = "EXCLUDE"
    dull = bpy.data.collections.new("no floor, no glass"); dull.objects.link(fl)      # the display is read by its own light: no lamp may mirror in it
    for os_ in obs:
        if any(o["look"] in ("screen", "glass") for o in os_):
            for o in os_: dull.objects.link(o)
    for c in dull.collection_objects: c.light_linking.link_state = "EXCLUDE"
    for nm in L: bpy.data.objects[nm].light_linking.receiver_collection = dull if nm in ("key", "fill") else no      # lamps do not mirror in the floor, the robot does
    if True:
        bpy.ops.object.lightprobe_add(type="PLANE", location=(0, 0, 0.0002)); p = bpy.context.object; p.scale = (30 * R,) * 3
    return hub, L, fl


# ---------------------------------------------------------------- motion
def bake(ob, paths, F):
    """paths: {(data_path, index): values[F]} as one linear key per frame, so motion blur sees real speed."""
    ob.animation_data_create(); a = ob.animation_data.action or bpy.data.actions.new("a"); ob.animation_data.action = a
    for (dp, i), v in paths.items():
        v = np.asarray(v, float)
        if np.ptp(v) < 1e-9: v = v[:1]
        c = a.fcurve_ensure_for_datablock(ob, dp, index=i); c.keyframe_points.clear(); c.keyframe_points.add(len(v)); co = np.empty(2 * len(v)); co[::2] = np.arange(1, len(v) + 1); co[1::2] = v
        c.keyframe_points.foreach_set("co", co); c.keyframe_points.foreach_set("interpolation", np.full(len(v), 0 if dp.startswith("hide") else 1, np.int32)); c.update()


def move(ob, M): bake(ob, {**{("location", i): M[:, i] for i in range(3)}, **{("rotation_quaternion", i): M[:, 3 + i] for i in range(4)}}, len(M))


def shot(s, obs, faces, hub, L, floor, cam):
    k = s["name"]; X = Z[f"{k}.items"]; C = Z[f"{k}.cam"]; F = len(X); hide = Z[f"{k}.hide"] if f"{k}.hide" in Z else None
    for i, os_ in enumerate(obs):
        for o in os_: move(o, X[:, i]); bake(o, {("hide_render", 0): hide[:, i].astype(float) if hide is not None else np.zeros(1)}, F)
    mood = Z[f"{k}.mood"]
    for o, i, md in faces: move(o, X[:, i]); bake(o, {("hide_render", 0): (mood != md).astype(float)}, F)
    move(cam, C[:, :7]); bake(cam.data, {("lens", 0): C[:, 7], ("dof.focus_distance", 0): C[:, 8], ("dof.aperture_fstop", 0): C[:, 9]}, F)
    hubp = Z[f"{k}.hub"]; bake(hub, {("location", i): hubp[:, i] for i in range(3)}, F); hub.rotation_euler = (0, 0, s.get("turn", 0))
    for nm, (l, w) in L.items(): bake(l, {("energy", 0): w * Z[f"{k}.light.{nm}"] if f"{k}.light.{nm}" in Z else np.array([w])}, F)
    for m in bpy.data.materials:
        if m.node_tree and "layers" in m.node_tree.nodes: m.node_tree.nodes["layers"].outputs[0].default_value = s.get("layers", 0)
    for m in bpy.data.materials:            # relief costs a processor a lot: only where the camera is close
        if LEAN and m.node_tree and "relief" in m.node_tree.nodes: b = m.node_tree.nodes["Principled BSDF"].inputs["Normal"]; [m.node_tree.links.remove(l) for l in list(b.links)]; s.get("layers", 0) and m.node_tree.links.new(m.node_tree.nodes["relief"].outputs[0], b)
    prop(Z[f"{k}.rod"] if f"{k}.rod" in Z else None, F)
    if s.get("engine"): JOB["engine"], JOB["samples"] = s["engine"], s["samples"]; settings()      # one shot may ask for another engine
    S.render.resolution_percentage = int(100 * s.get("scale", 1)); S.render.use_border = f"{k}.box" in Z; S.render.use_crop_to_border = False
    out = JOB["out"]; tag = s.get("tag", ""); todo = [f for f in range(F) if not good(f"{out}/{k}{tag}_{f:04d}.png")]; todo = [f for f in todo if f in set(range(*s["range"]))] if s.get("range") else todo
    print(f"SHOT {k}: {len(todo)} of {F} frames to do", flush=True)
    for f in todo:
        if time.time() - BORN > 60 * JOB.get("minutes", 1e9): print("STAGE MORE", flush=True); sys.stdout.flush(); os._exit(0)      # let others at the GPU; the next run goes on here
        t0 = time.time(); c0 = os.times(); S.frame_set(f + 1)
        if S.render.use_border: S.render.border_min_x, S.render.border_max_x, S.render.border_min_y, S.render.border_max_y = map(float, Z[f"{k}.box"][f])      # outside is black: no work there
        S.render.filepath = f"{out}/part_{os.getpid()}.png"; bpy.ops.render.render(write_still=True); os.replace(S.render.filepath, f"{out}/{k}{tag}_{f:04d}.png")
        c1 = os.times()
        if f == todo[0] or f % 24 == 0 or len(todo) < 5: print(f"FRAME {k}{tag} {f} {time.time() - t0:.2f} s, processor {c1.user + c1.system - c0.user - c0.system:.1f} s", flush=True)


def good(p): return os.path.exists(p) and os.path.getsize(p) > 0


def prop(M, F, _o=[]):
    """The finger which gives the push: a dark rod with a soft tip, drawn along its own +x."""
    if not _o:
        for name, r, x0, x1, col in (("rod", 0.022, 0.07, 3.0, (0.03, 0.03, 0.032, 1)), ("tip", 0.045, 0.0, 0.10, (0.75, 0.75, 0.72, 1))):
            bpy.ops.mesh.primitive_cylinder_add(radius=r * R, depth=(x1 - x0) * R, vertices=64); o = bpy.context.object; o.data.transform(Matrix.Translation(((x0 + x1) / 2 * R, 0, 0)) @ Matrix.Rotation(math.pi / 2, 4, "Y"))
            m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value = col; principled(b, Roughness=0.4); o.data.materials.append(m)
            b = o.modifiers.new("b", "BEVEL"); b.width = 0.012 * R; b.segments = 4; o.data.shade_smooth(); o.rotation_mode = "QUATERNION"; o.location = (0, 0, 0); _o.append(o)
    for o in _o:
        bake(o, {("hide_render", 0): np.array([float(M is None)])}, F)
        if M is not None: move(o, M)


# ---------------------------------------------------------------- guide pictures
def guide(obs, faces, floor, cam):
    """Each still twice: soft shaded picture, and flat colour codes from which the outlines are drawn."""
    grey = bpy.data.materials.new("grey"); grey.use_nodes = True; b = grey.node_tree.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value = (0.70, 0.71, 0.73, 1); principled(b, Roughness=0.9, Specular_IOR_Level=0.1)
    colour = {o: o.data.materials[0] for os_ in obs for o in os_}
    def pale(o): c = [x for x in colour[o].node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value][:3]; return min(c) > .55 and max(c) - min(c) < .1
    mark = grey.copy(); mark.name = "mark"; mark.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.86, 0.17, 0.05, 1); white = {o for os_ in obs if all(map(pale, os_)) for o in os_}      # a white new part on a grey robot would not be seen
    driver = tool()
    for s in JOB["shots"]:
        if all(good(f"{JOB['out']}/{s['name']}_{x}.png") for x in ("rgb", "id", "nrm")): continue
        k = s["name"]; X, C, st = Z[f"{k}.items"][0], Z[f"{k}.cam"][0], Z[f"{k}.state"]; S.render.resolution_x, S.render.resolution_y = s["res"]
        n = 0
        for i, os_ in enumerate(obs):
            for o in os_:
                n += 1; o.hide_render = bool(st[i] == 0); o.location = X[i, :3]; o.rotation_quaternion = X[i, 3:]
                if o.data.materials[0] != (m := grey if st[i] == 1 else mark if o in white and k[5:].isdigit() else colour[o]): o.data.materials[0] = m
                h = (n * 0.61803) % 1; o.color = (0.15 + 0.85 * h, 0.15 + 0.85 * ((n * 0.7548) % 1), 0.15 + 0.85 * ((n * 0.5698) % 1), 1)
        for o, i, md in faces: o.hide_render = bool(st[i] != 2 or md != 0); o.location = X[i, :3]; o.rotation_quaternion = X[i, 3:]
        for o in driver: o.hide_render = f"{k}.tool" not in Z; o.color = (0.5, 0.1, 0.1, 1)
        if f"{k}.tool" in Z:
            for o in driver: o.location = Z[f"{k}.tool"][:3]; o.rotation_quaternion = Z[f"{k}.tool"][3:]
        cam.location = C[:3]; cam.rotation_quaternion = C[3:7]; cam.data.lens = C[7]; cam.data.dof.use_dof = False
        if time.time() - BORN > 60 * JOB.get("minutes", 1e9): print("STAGE MORE", flush=True); sys.stdout.flush(); os._exit(0)
        if JOB["engine"] == "cycles": flat_passes(k, s.get("rgb", 100))
        else:
            S.render.engine = "BLENDER_EEVEE"; S.render.resolution_percentage = 100; S.render.filepath = f"{JOB['out']}/{k}_rgb.png"; bpy.ops.render.render(write_still=True)
            S.render.engine = "BLENDER_WORKBENCH"; S.render.resolution_percentage = 200; d = S.display.shading; S.display.render_aa = "OFF"; d.show_cavity = d.show_shadows = d.show_object_outline = d.show_specular_highlight = False
            d.light = "FLAT"; d.color_type = "OBJECT"; S.render.filepath = f"{JOB['out']}/{k}_id.png"; bpy.ops.render.render(write_still=True)
            d.light = "MATCAP"; d.studio_light = "check_normal+y.exr"; d.color_type = "SINGLE"; d.single_color = (1, 1, 1); S.render.filepath = f"{JOB['out']}/{k}_nrm.png"; bpy.ops.render.render(write_still=True)
        print("STILL", k, flush=True)


def flat_passes(k, pct):
    """The same three pictures without a graphics card: everything through Cycles."""
    c = S.cycles; vl = S.view_layers[0]; v = S.view_settings; r = S.render; r.resolution_percentage = pct; vl.material_override = None; c.samples = JOB["samples"]; c.use_denoising = True; c.use_adaptive_sampling = True; c.pixel_filter_type = "BLACKMAN_HARRIS"; v.view_transform = "Standard"
    r.filepath = f"{JOB['out']}/{k}_rgb.png"; bpy.ops.render.render(write_still=True); c.samples = 1; c.use_denoising = c.use_adaptive_sampling = False; c.pixel_filter_type = "BOX"; c.filter_width = 0.01; r.resolution_percentage = 2 * pct; v.view_transform = "Raw"
    for name in ("id", "nrm"):
        m = bpy.data.materials.get("pass " + name)
        if not m:
            m = bpy.data.materials.new("pass " + name); n = Nodes(m); em = n.new("ShaderNodeEmission"); n.t.links.new(em.outputs[0], n.t.nodes["Material Output"].inputs[0])
            if name == "id": n.put(em, 0, n.new("ShaderNodeObjectInfo").outputs["Color"])
            else: n.put(em, 0, n.new("ShaderNodeVectorMath", operation="MULTIPLY_ADD", ins={0: n.new("ShaderNodeNewGeometry").outputs["True Normal"], 1: (0.5, 0.5, 0.5), 2: (0.5, 0.5, 0.5)}).outputs[0])
        vl.material_override = m; r.filepath = f"{JOB['out']}/{k}_{name}.png"; bpy.ops.render.render(write_still=True)


def tool():
    """Screwdriver, tip at the origin, pointing down -z."""
    out = []; t = JOB.get("tool") or dict(shaft_d=3, shaft_l=50, handle_d=13, handle_l=40)
    for r1, r2, z0, z1, col, v in ((0.35, t["shaft_d"] / 2, 0, 3.5, (0.45, 0.47, 0.5), 24), (t["shaft_d"] / 2, t["shaft_d"] / 2, 3.5, t["shaft_l"], (0.45, 0.47, 0.5), 32), (t["handle_d"] / 2 * 0.7, t["handle_d"] / 2, t["shaft_l"], t["shaft_l"] + 6, (0.02, 0.09, 0.28), 6), (t["handle_d"] / 2, t["handle_d"] / 2, t["shaft_l"] + 6, t["shaft_l"] + t["handle_l"], (0.02, 0.09, 0.28), 6)):
        bpy.ops.mesh.primitive_cone_add(radius1=r1 / 1000, radius2=r2 / 1000, depth=(z1 - z0) / 1000, vertices=v); o = bpy.context.object; o.data.transform(Matrix.Translation((0, 0, (z0 + z1) / 2000))); o.location = (0, 0, 0); o.rotation_mode = "QUATERNION"
        m = bpy.data.materials.new("tool"); m.use_nodes = True; b = m.node_tree.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value = (*col, 1); principled(b, Roughness=0.5); o.data.materials.append(m); out.append(o)
    return out


def main():
    settings(); obs = parts(); faces = face(obs); hub, L, floor = studio(obs)
    cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); S.collection.objects.link(cam); S.camera = cam; cam.rotation_mode = "QUATERNION"; cd.sensor_width = 36; cd.sensor_fit = "HORIZONTAL"
    cd.clip_start = R * 0.02; cd.clip_end = R * 500; cd.dof.use_dof = True; cd.dof.aperture_blades = 0; os.makedirs(JOB["out"], exist_ok=True)
    if GUIDE: return guide(obs, faces, floor, cam)
    for s in JOB["shots"]: shot(s, obs, faces, hub, L, floor, cam)
    if JOB.get("save"): bpy.ops.wm.save_as_mainfile(filepath=JOB["save"])


main(); print("STAGE DONE", flush=True)
