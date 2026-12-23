"""Photos the rig would take: Blender renders what the phone sees at the poses the CAD gives, with the errors of cheap motors.

  P="uv run --no-sync --with opencv-contrib-python python -m machines.rig.capture"
  $P plan a40 --heights 3 --per 13 --res .4 --mat pattern       writes .tmp/rig/sets/a40/plan.json
  blender -b --factory-startup -P machines/rig/capture.py -- a40 7     renders for 7 minutes, then stops; run again to go on
  $P develop a40                                                 linear pixels -> noise, sRGB, JPEG with EXIF

The phone: 26 mm equivalent main camera, 4032 x 3024, f/1.6, 5.1 mm real focal length, 1.68 um pixels, focus and exposure locked.
Only the part of each picture that holds the plate and the object is rendered; the rebuild tool blackens the rest anyway (rebuild/mask.py)."""
from __future__ import annotations
import json, math, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent; ROOT = HERE.parent.parent; SETS = ROOT / ".tmp/rig/sets"
PHONE = dict(w=4032, h=3024, f_mm=5.1, eq=26, fstop=1.6, full_well=6000, read_e=6, iso=80)
PHONE["sensor_w"] = PHONE["f_mm"] * 34.614 / PHONE["eq"]                     # 4:3 frame with the same diagonal rule as the 35 mm number
ROI = dict(plate_r=85.0, obj_r=62.0, obj_h=122.0)                            # mm round the plate centre: all that may be seen


def outline(cam, plate, f_px, w, h, roi=ROI, grow=0.0):
    """Pixels of points on the plate rim and on the largest object. cam, plate: 4x4 in mm, camera looks along -z with y up."""
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False); c = np.c_[np.cos(a), np.sin(a)]
    P = np.vstack([np.c_[c * (r + grow), np.full(48, z)] for r, z in ((roi["plate_r"], 0), (roi["obj_r"], 0), (roi["obj_r"], roi["obj_h"] + grow))])
    q = (np.linalg.inv(cam) @ plate @ np.c_[P, np.ones(len(P))].T)[:3]
    return np.c_[w / 2 - f_px * q[0] / q[2], h / 2 + f_px * q[1] / q[2]]


def rot(axis, deg):
    import trimesh
    return trimesh.transformations.rotation_matrix(math.radians(deg), axis)


def plan(name, heights, per, res, mat, seed=1, errors=True, spp=4, spec=None):
    from forge.assembly import load
    from forge.families.turntable import camera_poses, ERR, build, RigSpec
    m = build(RigSpec(**spec)) if spec else load("rig"); d = SETS / name; d.mkdir(parents=True, exist_ok=True); rng = np.random.default_rng(seed); shots = []; E = ERR if errors else {k: 0 for k in ERR}
    mount = rot((1, 0, 0), rng.normal(0, E["mount_deg"])) @ rot((0, 1, 0), rng.normal(0, E["mount_deg"])) @ rot((0, 0, 1), rng.normal(0, E["mount_deg"]))   # phone put in a bit crooked, once
    mount[:3, 3] = rng.normal(0, E["mount_mm"], 3)
    for k, (q, cam, plate) in enumerate(camera_poses(m, heights, per, lambda: (rng.normal(0, E["turn_deg"]), rng.normal(0, E["arm_deg"])))):
        shake = rot((1, 0, 0), rng.normal(0, E["shake_deg"])) @ rot((0, 1, 0), rng.normal(0, E["shake_deg"]))
        shots.append(dict(name=f"{k:03d}", q=q, cam=(cam @ mount @ shake).tolist(), plate=plate.tolist()))
    link = {l: [i for i in m.items if i.link == l] for l in m.links}; np.savez_compressed(d / "rig.npz", **{f"{l}|{i.name}|{i.color}|{i.look}|{p}": getattr(m.mesh(i), a) for l, it in link.items() if l != "plate" for i in it for p, a in (("v", "vertices"), ("f", "faces"))})
    T = [{l: x.tolist() for l, x in m.fk(s["q"]).items()} for s in shots]
    (d / "plan.json").write_text(json.dumps(dict(name=name, spec=spec or {}, heights=heights, per=per, res=res, mat=mat, seed=seed, errors=E, spp=spp, shots=shots, links=T, focus_mm=m.meta["camera"]["focus_mm"])))
    print(name, len(shots), "photos planned")


def render(name, minutes):
    import bpy
    from mathutils import Matrix
    d = SETS / name; p = json.loads((d / "plan.json").read_text()); (d / "raw").mkdir(exist_ok=True); t0 = time.time(); MM = 1e-3
    todo = [k for k, s in enumerate(p["shots"]) if not (d / "raw" / (s["name"] + ".json")).exists()]
    if not todo: print("all rendered"); return
    bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; W, H = round(PHONE["w"] * p["res"]), round(PHONE["h"] * p["res"])
    def mesh(n, v, f, mats):
        me = bpy.data.meshes.new(n); me.from_pydata((np.asarray(v) * MM).tolist(), [], [tuple(map(int, t)) for t in f]); o = bpy.data.objects.new(n, me); sc.collection.objects.link(o); me.materials.append(mats); return o
    def material(n, color, rough=.6, metal=0.0):
        x = bpy.data.materials.new(n); x.use_nodes = True; b = x.node_tree.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value = (*color, 1); b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal; return x, b
    # the object: glazed clay, mottled, on the plate frame
    import struct
    raw = (HERE / "proof/owl_true.ply").read_bytes(); k = raw.index(b"end_header\n") + 11; head = raw[:k].decode(); nv, nf = (int(head.split(f"element {e} ")[1].split()[0]) for e in ("vertex", "face"))
    vs = head.count("property float") * 4 + head.count("property double") * 8; dt = np.float64 if "property double" in head else np.float32
    V = np.frombuffer(raw, np.uint8, nv * vs, k).reshape(nv, vs)[:, :3 * dt().nbytes].copy().view(dt); F = np.frombuffer(raw, np.uint8, nf * 13, k + nv * vs).reshape(nf, 13)[:, 1:].copy().view(np.int32)
    m, b = material("clay", (.5, .3, .2), .55); nt = m.node_tree; tc = nt.nodes.new("ShaderNodeTexCoord")
    def nz(scale, detail): n = nt.nodes.new("ShaderNodeTexNoise"); n.inputs["Scale"].default_value = scale; n.inputs["Detail"].default_value = detail; nt.links.new(tc.outputs["Object"], n.inputs["Vector"]); return n
    n1, n2 = nz(70, 6), nz(700, 4); r1, r2 = nt.nodes.new("ShaderNodeValToRGB"), nt.nodes.new("ShaderNodeValToRGB"); mix = nt.nodes.new("ShaderNodeMixRGB"); mix.blend_type = "MULTIPLY"; mix.inputs[0].default_value = .8
    r1.color_ramp.elements[0].position, r1.color_ramp.elements[1].position = .35, .68; r1.color_ramp.elements[0].color, r1.color_ramp.elements[1].color = (.16, .075, .04, 1), (.62, .42, .27, 1)
    r2.color_ramp.elements[0].position, r2.color_ramp.elements[1].position = .36, .56; r2.color_ramp.elements[0].color, r2.color_ramp.elements[1].color = (.35, .3, .28, 1), (1, 1, 1, 1)
    for a, c in ((n1.outputs["Fac"], r1.inputs[0]), (n2.outputs["Fac"], r2.inputs[0]), (r1.outputs[0], mix.inputs[1]), (r2.outputs[0], mix.inputs[2]), (mix.outputs[0], b.inputs["Base Color"])): nt.links.new(a, c)
    turn = [mesh("owl", V, F, m)]; turn[0].data.shade_smooth()
    # the printed mat, a paper disc 0.1 mm under the object's foot, on the plate
    a = np.linspace(0, 2 * np.pi, 128, endpoint=False); R = 84.0; mm_, bb = material("mat", (1, 1, 1), .8); t = mm_.node_tree.nodes.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(str(HERE / f"proof/mat_{p['mat']}.png")); mm_.node_tree.links.new(t.outputs[0], bb.inputs["Base Color"])
    disc = mesh("mat", np.r_[[[0, 0, 0]], np.c_[R * np.cos(a), R * np.sin(a), 0 * a]], [(0, i + 1, (i + 1) % 128 + 1) for i in range(128)], mm_); uv = disc.data.uv_layers.new()
    for l in disc.data.loops: c = disc.data.vertices[l.vertex_index].co; uv.data[l.index].uv = (c.x / MM / R / 2 + .5, c.y / MM / R / 2 + .5)
    turn.append(disc); pm, _ = material("plate", (.03, .03, .035), .7); turn.append(mesh("plate", np.r_[np.c_[86 * np.cos(a), 86 * np.sin(a), 0 * a - .15], [[0, 0, -.15]], np.c_[86 * np.cos(a), 86 * np.sin(a), 0 * a - 5]], [(128, i, (i + 1) % 128) for i in range(128)] + [(i, 129 + i, 129 + (i + 1) % 128, (i + 1) % 128) for i in range(128)], pm))
    # the rig itself
    z = np.load(d / "rig.npz"); links = {}
    for key in z.files:
        l, n, col, look, w = key.split("|")
        if w == "v":
            rgb = [(int(col[i:i + 2], 16) / 255) ** 2.2 for i in (1, 3, 5)]; mt, _ = material(n, rgb, .85 if n.startswith("cove") else .5, 1.0 if look == "metal" else 0.0); links.setdefault(l, []).append(mesh(n, z[key], z[key[:-1] + "f"], mt))
    # a desk in a normal room: table, dim room light, two desk lamps with cloth shades
    tb, _ = material("table", (.35, .27, .2), .5); mesh("table", [(-900, -900, -1), (900, -900, -1), (900, 900, -1), (-900, 900, -1)], [(0, 1, 2, 3)], tb)
    w = bpy.data.worlds.new("room"); sc.world = w; w.use_nodes = True; w.node_tree.nodes["Background"].inputs[0].default_value = (.9, .95, 1, 1); w.node_tree.nodes["Background"].inputs[1].default_value = .35
    for at, watt in (((330, 420, 520), 6.0), ((420, -430, 430), 4.0)):
        L = bpy.data.lights.new("lamp", "AREA"); L.shape = "DISK"; L.size = .22; L.energy = watt; L.color = (1, .9, .78); o = bpy.data.objects.new("lamp", L); sc.collection.objects.link(o)
        q = (Matrix.Translation(np.array((0, 0, 110)) * MM).translation - Matrix.Translation(np.array(at) * MM).translation).to_track_quat("-Z", "Y"); o.matrix_world = Matrix.Translation(np.array(at) * MM) @ q.to_matrix().to_4x4()
    C = bpy.data.cameras.new("phone"); cam = bpy.data.objects.new("phone", C); sc.collection.objects.link(cam); sc.camera = cam
    C.sensor_width = PHONE["sensor_w"]; C.lens = PHONE["f_mm"]; C.clip_start = .005; C.dof.use_dof = True; C.dof.focus_distance = p["focus_mm"] * MM; C.dof.aperture_fstop = PHONE["fstop"]
    sc.render.engine = "CYCLES"; pr = bpy.context.preferences.addons["cycles"].preferences; mac = sys.platform == "darwin"
    if mac: pr.compute_device_type = "METAL"; pr.get_devices(); [setattr(x, "use", x.type == "METAL") for x in pr.devices]
    sc.cycles.device = "GPU" if mac else "CPU"; sc.cycles.samples = p["spp"]; sc.cycles.use_adaptive_sampling = False; sc.cycles.max_bounces = 2;
    sc.cycles.use_denoising = True; sc.cycles.denoiser = "OPENIMAGEDENOISE"; sc.cycles.denoising_prefilter = "FAST"; sc.cycles.denoising_quality = "BALANCED"; sc.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"        # removes the renderer's own grain (the pigment is in the albedo it gets to see); develop() adds a phone's
    sc.render.use_persistent_data = True
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100; sc.view_settings.view_transform = "Raw"; sc.render.use_border = sc.render.use_crop_to_border = True
    sc.render.image_settings.file_format = "OPEN_EXR"; sc.render.image_settings.color_mode = "RGB"; sc.render.image_settings.color_depth = "16"; f_px = PHONE["f_mm"] / PHONE["sensor_w"] * W
    def pose(T): T = np.array(T); T[:3, 3] *= MM; return Matrix(T.tolist())
    n = 0; print(f"scene ready after {time.time() - t0:.0f} s", flush=True)
    for k in todo:
        t1, c1 = time.time(), time.process_time()
        s = p["shots"][k]; busy = d / "raw" / (s["name"] + ".busy")
        if (d / "raw" / (s["name"] + ".json")).exists() or (busy.exists() and time.time() - busy.stat().st_mtime < 900): continue      # another turn has it
        busy.touch(); q = outline(np.array(s["cam"]), np.array(s["plate"]), f_px, W, H, grow=10); x0, y0 = np.clip(np.floor(q.min(0)).astype(int), 0, (W - 1, H - 1)); x1, y1 = np.clip(np.ceil(q.max(0)).astype(int), 1, (W, H))
        r = sc.render; r.border_min_x, r.border_max_x, r.border_min_y, r.border_max_y = (x0 + .25) / W, (x1 + .25) / W, (H - y1 + .25) / H, (H - y0 + .25) / H       # a quarter pixel in: Blender cuts to whole pixels
        for o in turn: o.matrix_world = pose(s["plate"])
        for l, os_ in links.items():
            for o in os_: o.matrix_world = pose(p["links"][k][l])
        cam.matrix_world = pose(s["cam"]); r.filepath = str(d / "raw" / (s["name"] + ".exr")); bpy.ops.render.render(write_still=True); exr_to_npy(d / "raw" / (s["name"] + ".exr")); (d / "raw" / (s["name"] + ".json")).write_text(json.dumps([int(v) for v in (x0, y0, x1, y1)])); n += 1; print(f"photo {s['name']}: {time.time() - t1:.0f} s, {time.process_time() - c1:.0f} s of processor", flush=True)
        if (time.time() - t0) / 60 > minutes: break
    print(f"{n} photos in {time.time() - t0:.0f} s, {len(todo) - n} left")


def exr_to_npy(f):
    """Linear light as half floats: OpenCV's wheels no longer read EXR."""
    import OpenImageIO as o
    a = o.ImageBuf(str(f)).get_pixels(o.HALF); np.save(f.with_suffix(".npy"), a[..., :3]); f.unlink()


def develop(name):
    """Exposure, shot and read noise, sRGB, JPEG with the EXIF a phone writes."""
    from PIL import Image
    d = SETS / name; p = json.loads((d / "plan.json").read_text()); (d / "photos").mkdir(exist_ok=True); W, H = round(PHONE["w"] * p["res"]), round(PHONE["h"] * p["res"]); rng = np.random.default_rng(p["seed"] + 100)
    names = [s["name"] for s in p["shots"] if (d / "raw" / (s["name"] + ".json")).exists()]; rd = lambda n: np.load(d / "raw" / f"{n}.npy").astype(np.float32)
    gain = .72 / np.percentile(rd(names[len(names) // 2]), 97)                     # exposure locked on one middle photo, as the guide says
    for n in names:
        x0, y0, x1, y1 = json.loads((d / "raw" / f"{n}.json").read_text()); a = np.clip(rd(n) * gain, 0, 1); assert a.shape[:2] == (y1 - y0, x1 - x0), (n, a.shape)
        e = a * PHONE["full_well"]; a = np.clip((e + rng.normal(size=a.shape) * np.sqrt(e + PHONE["read_e"] ** 2)) / PHONE["full_well"], 0, 1)
        s = np.where(a <= .0031308, 12.92 * a, 1.055 * a ** (1 / 2.4) - .055); full = np.zeros((H, W, 3), np.uint8); full[y0:y0 + a.shape[0], x0:x0 + a.shape[1]] = np.round(s * 255)
        ex = Image.Exif(); ex[0x010F] = "robot-forge"; ex[0x0110] = "simulated phone"; ex[0x0112] = 1; i = ex.get_ifd(0x8769)
        i[0x829D] = PHONE["fstop"]; i[0x8827] = PHONE["iso"]; i[0x920A] = PHONE["f_mm"]; i[0xA405] = PHONE["eq"]; i[0xA002], i[0xA003] = W, H
        Image.fromarray(full).save(d / "photos" / f"{n}.jpg", quality=95, subsampling=0, exif=ex)
    print(len(names), "photos developed", (W, H))


if __name__ == "__main__":
    try: import bpy  # noqa: F401
    except ImportError:
        import argparse
        a = argparse.ArgumentParser(); a.add_argument("do", choices=["plan", "develop"]); a.add_argument("name"); a.add_argument("--heights", type=int, default=3); a.add_argument("--per", type=int, default=36)
        a.add_argument("--res", type=float, default=1.0); a.add_argument("--mat", default="pattern"); a.add_argument("--seed", type=int, default=1); a.add_argument("--spp", type=int, default=4); a.add_argument("--spec", type=json.loads, default=None, help="RigSpec values other than the machine's own, as JSON"); o = a.parse_args()
        plan(o.name, o.heights, o.per, o.res, o.mat, o.seed, spp=o.spp, spec=o.spec) if o.do == "plan" else develop(o.name)
    else: a = sys.argv[sys.argv.index("--") + 1:]; render(a[0], float(a[1]) if len(a) > 1 else 7)
