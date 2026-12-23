"""Pictures of a recorded walk, to judge it by eye. .venv/bin/python checks/walk_strip.py <robot.xml> <walk.npz> <robot.json|meta.json> <out.png> [t0 t1]
Without arguments: every machine that has a walk, into out/checks/strip-<machine>.png."""
import json
import os
import subprocess
import sys
from pathlib import Path

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

if len(sys.argv) < 5:
    root, bad = Path(__file__).resolve().parents[1], 0
    (root / "out/checks").mkdir(parents=True, exist_ok=True)
    for b in sorted(root.glob("machines/*/build")):
        if (b / "walk.npz").exists() and (b / "robot.xml").exists():
            bad |= subprocess.run([sys.executable, __file__, b / "robot.xml", b / "walk.npz", b / "robot.json", root / f"out/checks/strip-{b.parent.name}.png"]).returncode
    sys.exit(bad)
xml, npz, meta, out = sys.argv[1:5]
t0, t1 = map(float, sys.argv[5:7]) if len(sys.argv) > 6 else (3.0, 4.0)
meta, w = json.loads(Path(meta).read_text()), np.load(npz)
text = Path(xml).read_text().replace("<worldbody>", """<asset><texture name="chk" type="2d" builtin="checker" rgb1=".75 .75 .75" rgb2=".55 .55 .55" width="64" height="64"/>
<material name="chk" texture="chk" texrepeat="20 20" texuniform="true"/></asset><visual><global offwidth="1280" offheight="960"/></visual><worldbody><light pos="0 0 2" dir=".2 .3 -1"/>""", 1)
tmp = Path(xml).with_name(".strip.xml")
tmp.write_text(text)
try:
    m = mujoco.MjModel.from_xml_path(str(tmp))
finally:
    tmp.unlink()
m.geom_matid[[i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE]] = m.nmat - 1
d, r = mujoco.MjData(m), mujoco.Renderer(m, 360, 480)
opt = mujoco.MjvOption()
opt.geomgroup[:] = 1
free = int(np.flatnonzero(m.jnt_type == 0)[0])
a, J = m.jnt_qposadr[free], [m.joint(j).qposadr[0] for j in meta.get("all_joints", meta["joints"])]
d.qpos[a:a + 7] = *w["root_pos"][0], *w["root_quat"][0]
mujoco.mj_forward(m, d)
mid = float(d.subtree_com[m.jnt_bodyid[free]][2])
size = 6 * mid
rows = []
for az, el in ((90, -8), (150, -25)):
    row = []
    for t in np.linspace(t0, t1, 6):
        k = int(np.searchsorted(w["t"], t))
        d.qpos[a:a + 3], d.qpos[a + 3:a + 7], d.qpos[J] = w["root_pos"][k], w["root_quat"][k], w["q"][k]
        mujoco.mj_forward(m, d)
        c = mujoco.MjvCamera()
        c.lookat[:], c.distance, c.azimuth, c.elevation = [w["root_pos"][k][0], w["root_pos"][k][1], mid], max(size, 0.35), az, el
        r.update_scene(d, c, opt)
        row.append(r.render().copy())
    rows.append(np.hstack(row))
Image.fromarray(np.vstack(rows)).resize((1920, 480)).save(out)
