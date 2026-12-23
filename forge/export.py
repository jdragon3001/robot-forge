"""Machine -> build/machine.glb + build/machine.json: all that the app, the films and the guide need."""
from __future__ import annotations
import dataclasses, json, sys
from pathlib import Path
import numpy as np, trimesh
from .assembly import Machine, Screw, load, to_mesh, part, ROOT

LOOK = {"plastic": (0.0, 0.55), "metal": (1.0, 0.3), "pcb": (0.0, 0.45), "screen": (0.0, 0.08), "screenlit": (0.0, 0.08),
        "battery": (0.0, 0.35), "rubber": (0.0, 0.9), "glass": (0.0, 0.05)}


def explode_vec(m: Machine, i):
    if i.explode is not None: return [float(x) for x in i.explode]
    v = np.asarray(i.insert[0], float); n = np.linalg.norm(v)
    if n < 1e-6: return [0.0, 0.0, 0.0]
    far = {"screw": 1.5}.get(i.kind, 1.0) * (35 + 6 * i.step)
    return (v / n * far).round(2).tolist()


def glb(m: Machine, path, tol=0.05):
    sc = trimesh.Scene()
    for i in m.items:
        for k, (shape, color, look) in enumerate(i.visual or [(i.shape, i.color, i.look)]):
            mesh = to_mesh(shape, tol).copy(); mesh.apply_scale(0.001)
            mesh = smooth(mesh)
            rgb = trimesh.visual.color.hex_to_rgba(color); met, rough = LOOK[look]
            lin = [int(255 * ((c / 255) ** 2.2)) for c in rgb[:3]] + [255]
            mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
                name=f"{look}:{color}", baseColorFactor=lin, metallicFactor=met, roughnessFactor=rough))
            sc.add_geometry(mesh, node_name=f"{i.name}|{k}", geom_name=f"{i.name}|{k}")
    Path(path).write_bytes(sc.export(file_type="glb"))


def smooth(mesh, angle=0.5):
    """Split at sharp edges so flat faces look flat and round faces look round."""
    return trimesh.graph.smooth_shade(mesh, angle=angle)


def data(m: Machine):
    joints = [dataclasses.asdict(j) for j in m.joints]
    items = []
    for i in m.items:
        d = dict(name=i.name, kind=i.kind, link=i.link, part=i.part, color=i.color, look=i.look, material=i.material if i.kind == "printed" else None,
                 mass_g=round(m.mass(i), 2), step=i.step, insert=[list(map(float, p)) for p in i.insert], explode=explode_vec(m, i),
                 note=i.note, centre=[round(float(x), 2) for x in m.mesh(i).bounds.mean(0)], size=[round(float(x), 1) for x in m.mesh(i).extents])
        if isinstance(i, Screw): d.update(size_code=i.size, head=list(map(float, i.head)), axis=list(map(float, i.axis)), joins=list(i.joins), style=i.style)
        items.append(d)
    return dict(name=m.name, title=m.title, blurb=m.blurb, spec=m.spec, units="mm; glb in metres; z up, x forward", root=m.root,
                links=m.links, items=items, joints=joints, feet=[dataclasses.asdict(f) for f in m.feet],
                wires=[dataclasses.asdict(w) for w in m.wires], steps=[dataclasses.asdict(s) for s in m.steps],
                stand=m.stand, poses=m.poses, gait=m.gait, nets=m.nets, pins=m.pins, supply=m.supply, remove=m.remove,
                extra_parts=m.extra_parts, mass_g=round(m.total_mass(), 1), meta=m.meta)


def write(m: Machine, out=None):
    out = Path(out or ROOT / "machines" / m.name / "build"); out.mkdir(parents=True, exist_ok=True)
    glb(m, out / "machine.glb"); (out / "machine.json").write_text(json.dumps(data(m), indent=1, default=float))
    return out


if __name__ == "__main__": print(write(load(sys.argv[1])))
