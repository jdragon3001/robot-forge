"""Moods for a 128 x 64 OLED, drawn as real pixels, and where the screen sits on a machine."""
from pathlib import Path
import numpy as np, trimesh
from PIL import Image, ImageDraw
from .rig import unit

MOODS = ["open", "blink", "happy", "wide"]


def draw(mood):
    im = Image.new("L", (128, 64)); d = ImageDraw.Draw(im)
    for x in (32, 96):
        if mood == "open": d.rounded_rectangle((x - 14, 6, x + 14, 44), 12, 255); d.ellipse((x + 2, 11, x + 9, 19), 0)
        if mood == "wide": d.rounded_rectangle((x - 17, 2, x + 17, 46), 15, 255); d.ellipse((x + 3, 9, x + 11, 18), 0)
        if mood == "blink": d.rounded_rectangle((x - 16, 26, x + 16, 31), 2, 255)
        if mood == "happy": d.arc((x - 18, 10, x + 18, 50), 180, 360, 255, 7)
    if mood == "wide": d.ellipse((58, 46, 70, 60), outline=255, width=3)
    elif mood != "blink": d.arc((51, 36, 77, 58), 15, 165, 255, 4)
    else: d.line((56, 50, 72, 50), 255, 3)
    a = np.asarray(im) > 127; big = np.kron(a, np.ones((12, 12))); g = np.ones((12, 12)); g[-2:] = 0.25; g[:, -2:] = 0.25      # pixel grid
    big *= np.tile(g, a.shape); c = np.stack([big * 0.80, big * 0.95, big], -1); return Image.fromarray((c * 255).astype(np.uint8))


def write(folder):
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=True); out = []
    for m in MOODS: p = folder / f"face_{m}.png"; draw(m).save(p); out.append(str(p))
    return out


def find(rig):
    """[(item index, centre, half-width vector, half-height vector)] in metres, design pose. Uses the largest flat piece with the look 'screen'."""
    sc = trimesh.load(rig.dir / "machine.glb"); best = {}
    for g in sc.graph.nodes_geometry:
        T, geo = sc.graph[g]; m = sc.geometry[geo]; k = rig.idx.get(g.rsplit("|", 1)[0]); mat = getattr(getattr(m.visual, "material", None), "name", "") or ""
        if k is None or not mat.startswith("screen"): continue
        m = m.copy(); m.apply_transform(T); f = m.facets
        if len(f): a = int(np.argmax(m.facets_area)); n = m.facets_normal[a]; v = m.vertices[np.unique(m.faces[f[a]])]; area = m.facets_area[a]
        else: a = int(np.argmax(m.area_faces)); n = m.face_normals[a]; v = m.vertices; area = m.area_faces[a]
        out = m.bounds.mean(0) - rig.c[[i for i in range(rig.n) if rig.link[i] == rig.root]].mean(0)
        if n @ (out + np.array([0.01, 0, 0.002])) < 0: n = -n; v = v - v @ n[:, None] * n + n * (m.vertices @ n).max()     # the side that looks out
        if k not in best or area > best[k][0]: best[k] = (area, n, v)
    res = []; said = rig.d.get("meta", {}).get("screen") or {}
    if said.get("item") in rig.idx and (k := rig.idx[said["item"]]) in best: best = {k: best[k]}                             # the machine says which piece glows, and where
    else: said = {}
    for k, (_, n, v) in best.items():
        up = np.array([0, 0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0, 0]); up = unit(up - up @ n * n); r = np.cross(up, n)
        x, y = v @ r, v @ up; w, h = np.ptp(x) * 0.9 / 2, np.ptp(y) * 0.9 / 2; w = min(w, 2 * h); h = w / 2
        if said: w, h = (a / 2000 for a in said["active"]); c = np.asarray(said["centre"], float) / 1000; res.append((k, c + n * ((v @ n).max() + 0.00012 - c @ n), r * w, up * h)); continue
        c = r * (x.max() + x.min()) / 2 + up * (y.max() + y.min()) / 2 + n * ((v @ n).max() + 0.00012); res.append((k, c, r * w, up * h))
    return res
