"""Printed parts to print-ready plates: `uv run python -m forge.plates <machine> [--price USD_PER_KG] [--force]`

Writes machines/<machine>/build/print/: <item>.stl (as it lies on the bed), plate_<n>_<colour>.3mf + G-code, print.json.
Exit code 1 when a part is not a sound solid, does not fit the bed, or OrcaSlicer fails; print.json says why.
Slicing takes many cores: start it through ../../plans/tools/heavy."""
from __future__ import annotations
import hashlib, itertools, json, re, sys
from pathlib import Path
import numpy as np, trimesh
from . import rules as R, slicer
from .assembly import ROOT, load
from .printcheck import best_orientation, fits_bed, laid, min_wall, overhang_report, sound_solid

PRICE_USD_KG = 20.0   # [GUESS] ordinary PLA/PETG spool; Orca's Bambu PETG preset says 13.99
TWIN_TOL = 0.15       # mm: surfaces closer than this are the same shape (meshes are cut to 0.08)


def twin(a, b):
    """'identical', 'mirrored' or None: is b the same shape as a, turned any way?"""
    if abs(a.volume - b.volume) > 0.01 * abs(a.volume) or abs(a.area - b.area) > 0.01 * a.area: return None
    ca, cb = a.center_mass, b.center_mass
    turns = [np.eye(3)[list(p)] * np.array(s)[:, None] for p in itertools.permutations(range(3)) for s in itertools.product((1, -1), repeat=3)]
    pa, pb = a.principal_inertia_vectors, b.principal_inertia_vectors          # rows are axes; for parts that sit at an angle
    turns += [pb.T @ np.diag(s) @ pa for s in itertools.product((1, -1), repeat=3)]
    va = a.vertices[np.linspace(0, len(a.vertices) - 1, min(150, len(a.vertices))).astype(int)] - ca
    eb = np.array([b.vertices.min(0) - cb, b.vertices.max(0) - cb])
    for want, name in ((1, "identical"), (-1, "mirrored")):
        for T in turns:
            if np.linalg.det(T) * want < 0: continue
            w = (a.vertices - ca) @ T.T
            if np.abs(np.array([w.min(0), w.max(0)]) - eb).max() > 2 * TWIN_TOL: continue
            if trimesh.proximity.closest_point(b, va @ T.T + cb)[1].max() < TWIN_TOL: return name
    return None


def look(mesh, up=None, material="PLA"):
    """Everything known about one part before slicing: (mesh on the bed, record)."""
    s = sound_solid(mesh)
    if not s["volume"]: return mesh, dict(sound=False, fits=False, problems=s["why"])
    if up is None: up, _ = best_orientation(mesh)
    m = laid(mesh, up); f = fits_bed(m)
    if f["turn_deg"]: m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(f["turn_deg"]), (0, 0, 1))); m = laid(m)
    o = overhang_report(m); w = min_wall(m)
    return m, dict(sound=s["ok"], fits=f["ok"], problems=s["why"] + f["why"], voids=s["voids"], size_mm=f["size"], up=[round(float(x), 4) for x in up],
                   overhang_share=o["share"], bed_mm2=o["bed_area"], min_wall_mm=w["mm"], thin_wall=not w["ok"], thin_at=None if w["ok"] else w["at"],
                   grams_estimate=round(R.printed_mass_g(m, material), 2))


def slug(s): return re.sub(r"[^A-Za-z0-9]+", "", s).lower() or "plain"


def write(m, out=None, price=PRICE_USD_KG, force=False, printer="Bambu X1C"):
    out = Path(out or ROOT / "machines" / m.name / "build/print"); out.mkdir(parents=True, exist_ok=True); js = out / "print.json"
    laid_m, parts = {}, {}; key = hashlib.sha256(f"4 {price} {printer} {R.WALL_LOOPS} {R.INFILL}".encode())
    for i in m.printed:
        mesh = m.mesh(i); key.update(repr((i.name, i.color, i.material, i.print_up)).encode()); key.update(mesh.vertices.round(4).tobytes()); key.update(mesh.faces.tobytes())
    key = key.hexdigest()
    if js.exists() and not force:
        old = json.loads(js.read_text())
        if old.get("ok") and old.get("key") == key and all((out / f).exists() for f in old["files"]): return old
    for f in [*out.glob("*.stl"), *out.glob("plate_*")]: f.unlink()
    for i in m.printed:
        laid_m[i.name], r = look(m.mesh(i), i.print_up, i.material); parts[i.name] = dict(color=i.color, material=i.material, **r)
        laid_m[i.name].export(out / f"{i.name}.stl")
    names = list(parts)
    for k, n in enumerate(names):   # name each shape after the first part that has it
        for q in names[:k]:
            if "same_as" in parts[q] or "mirror_of" in parts[q]: continue
            t = twin(m.mesh(q), m.mesh(n))
            if t: parts[n]["same_as" if t == "identical" else "mirror_of"] = q; break
    groups = {}
    for n in names:
        if parts[n]["sound"] and parts[n]["fits"]: groups.setdefault((parts[n]["color"], parts[n]["material"]), []).append(n)
    plates, problems = [], [f"{n}: {w}" for n in names for w in parts[n]["problems"]]
    todo, alone = [(c, m_, ns, False) for (c, m_), ns in groups.items()], {}      # alone: grams without support, as Orca's "part minus support" is too low
    while todo:
        col, mat, ns, sup = todo.pop(0); k = len(plates) + 1; dst = out / f"plate_{k}_{slug(col)}.3mf"
        cut = lambda ns: slicer.slice_plate([out / f"{n}.stl" for n in ns], dst, printer=printer, material=mat, supports=sup)
        r = cut(ns); first = r["warnings"]; alone.update({n.removesuffix(".stl"): g for n, g in r["part_grams"]} if not sup else {})
        need = [] if sup else [n for n in ns if any(f"object {n}.stl has" in w for w in first)]
        if need:                                     # these get a plate of their own, so that the others stay free of support
            todo.insert(0, (col, mat, need, True)); ns = [n for n in ns if n not in need]
            if not ns:
                for f in r["gcode"]: Path(f).unlink()
                dst.unlink(missing_ok=True); continue
            r = cut(ns); first = r["warnings"]
        got = {n.removesuffix(".stl"): g for n, g in r["part_grams"]}; by = {n: alone.get(n, g) for n, g in got.items()}
        for n in ns: parts[n].update(needs_support=sup, plate=k, grams=by.get(n), hours=round(r["hours"] * by[n] / sum(by.values()), 3) if n in by else None)
        lost = [n for n in ns if n not in by]
        if r["returncode"] != 0 or lost: problems.append(f"plate {k}: OrcaSlicer failed ({'; '.join(r['warnings']) or 'no message'}); not sliced: {', '.join(lost) or 'none'}")
        plates.append(dict(n=k, color=col, material=mat, parts=ns, beds=r["plates"], grams=r["grams"], hours=r["hours"], supports=sup, file=dst.name if r["path"] else None,
                           gcode=[Path(g).name for g in r["gcode"]], warnings=list(dict.fromkeys(first))))
    if not names: problems.append("the machine has no printed parts")
    g = sum(p["grams"] for p in plates)
    res = dict(ok=not problems, machine=m.name, key=key, printer=printer, walls=R.WALL_LOOPS, infill=R.INFILL, layer_mm=R.LAYER_HEIGHT, problems=problems, parts=parts, plates=plates,
               totals=dict(parts=len(names), beds=sum(p["beds"] for p in plates), grams=round(g, 1), parts_grams=round(sum(p.get("grams") or 0 for p in parts.values()), 1),
                           hours=round(sum(p["hours"] for p in plates), 2), price_usd_per_kg=price, filament_usd=round(g * price / 1000, 2)),
               note="grams of a plate count brim, purge and support; hours of one part are its share by weight",
               files=[f"{n}.stl" for n in names] + [f for p in plates for f in [p["file"], *p["gcode"]] if f])
    js.write_text(json.dumps(res, indent=1)); return res


if __name__ == "__main__":
    a = sys.argv[1:]; price = PRICE_USD_KG
    if "--price" in a: k = a.index("--price"); price = float(a[k + 1]); del a[k:k + 2]
    pos = [x for x in a if not x.startswith("--")]
    if len(pos) != 1: sys.exit(__doc__)
    r = write(load(pos[0]), price=price, force="--force" in a); t = r["totals"]
    for n, p in r["parts"].items():
        tw = f"  = {p['same_as']}" if "same_as" in p else f"  mirror of {p['mirror_of']}" if "mirror_of" in p else ""
        print(f"{n:22s} {p.get('grams') or 0:7.2f} g  overhang {100 * p.get('overhang_share', 0):4.1f}%  wall {p.get('min_wall_mm')}{'  THIN' if p.get('thin_wall') else ''}{'  support' if p.get('needs_support') else ''}{tw}")
    print(f"{t['parts']} parts, {t['beds']} beds, {t['grams']} g, {t['hours']} h, ${t['filament_usd']} at ${t['price_usd_per_kg']}/kg")
    for x in r["problems"]: print("PROBLEM", x)
    sys.exit(not r["ok"])
