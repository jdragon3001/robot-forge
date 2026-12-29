"""Published STEP -> build/cad.pkl: every solid as a mesh in the world frame of the STEP (mm, y up), with its cylinders.
Reading the 31 MB STEP takes 1-3 minutes, so it happens once; the file it leaves (36 MB) is not in git. `uv run python -m machines.sesame.cad` redoes it."""
import pickle, subprocess, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[1]
STEP = ROOT / "vendor/sesame-robot/hardware/cad/Sesame-ESP32-v122.step"
OUT = HERE / "build/cad.pkl"


def extract():
    import trimesh
    from build123d import import_step, GeomType
    if not STEP.exists(): subprocess.run(["bash", ROOT / "forge/vendor.sh"], check=True)
    t = time.time(); s = import_step(STEP); out = []
    print("read", round(time.time() - t), "s", flush=True)
    for n, c in enumerate(s.children):
        rec = dict(n=n, label=c.label, solids=[])
        for k, q in enumerate(c.solids()):
            v, f = q.tessellate(0.03, 0.2)
            m = trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(f), process=True); m.merge_vertices(digits_vertex=5)
            if m.volume < 0: m.invert()
            cyl = []
            for a in q.faces().filter_by(GeomType.CYLINDER):
                x = a.axis_of_rotation; b = a.bounding_box()
                cyl.append((a.radius, tuple(x.position), tuple(x.direction), a.area, tuple(b.min), tuple(b.max)))
            col = None
            try: col = tuple(q.color) if q.color else None
            except Exception: pass
            rec["solids"].append(dict(k=k, label=q.label, v=m.vertices, f=m.faces, vol=q.volume, watertight=m.is_watertight, color=col, cyl=cyl))
        out.append(rec); print(n, c.label[:50], len(rec["solids"]), flush=True)
    OUT.parent.mkdir(exist_ok=True); OUT.write_bytes(pickle.dumps(out))
    return out


def cad(): return pickle.loads(OUT.read_bytes()) if OUT.exists() else extract()


if __name__ == "__main__": extract()
