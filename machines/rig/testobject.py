"""The known test object (a 100 mm clay owl, made by script, no source model) and the printed mats that turn with it.
`uv run --offline --no-sync --with opencv-contrib-python python -m machines.rig.testobject`  -> .tmp/rig/{owl.npy, mat_*.png}, then Blender turns the
grid into proof/owl_true.ply. The rendered mesh and the ruler are the same file, so there is no hidden smoothing."""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent; ROOT = HERE.parent.parent; TMP = ROOT / ".tmp/rig"
STEP = .4                                  # mm between grid points
MAT_R, PXMM = 84.0, 20                     # mat radius in mm; pixels per mm of the printed sheet
MARK, RING, NM = 12.0, 73.0, 16            # marker side, ring radius, count


def noise(shape, cell, seed):
    """Smooth random field in -1..1 with bumps about `cell` mm wide."""
    from scipy.ndimage import map_coordinates
    n = [int(s * STEP / cell) + 4 for s in shape]; g = np.random.default_rng(seed).uniform(-1, 1, n)
    ax = [np.arange(s) * STEP / cell + 1 for s in shape]; return map_coordinates(g, np.meshgrid(*ax, indexing="ij"), order=3, output=np.float32)


def owl():
    lo, hi = np.array([-42., -46., -2.]), np.array([44., 46., 104.])
    X, Y, Z = np.meshgrid(*[np.arange(a, b, STEP, dtype=np.float32) for a, b in zip(lo, hi)], indexing="ij")
    ell = lambda c, r: (np.sqrt(sum(((q - a) / b) ** 2 for q, a, b in zip((X, Y, Z), c, r))) - 1) * min(r)
    def cap(a, b, r0, r1):
        a, b = np.array(a, float), np.array(b, float); d = b - a; t = np.clip(((X - a[0]) * d[0] + (Y - a[1]) * d[1] + (Z - a[2]) * d[2]) / (d @ d), 0, 1)
        return np.sqrt((X - a[0] - t * d[0]) ** 2 + (Y - a[1] - t * d[1]) ** 2 + (Z - a[2] - t * d[2]) ** 2) - (r0 + (r1 - r0) * t)
    def su(a, b, k): h = np.clip(.5 + .5 * (b - a) / k, 0, 1); return b + (a - b) * h - k * h * (1 - h)
    s = su(ell((-2, 0, 36), (29, 31, 40)), ell((2, 0, 74), (25, 28, 20)), 9)
    row = np.floor(Z / 7); feather = np.abs(np.sin((np.arctan2(Y, X) * 7 + (row % 2) * np.pi / 2))) * ((Z % 7) / 7)     # rows of overlapping feathers
    s = s - 1.0 * feather * np.clip((62 - Z) / 6, 0, 1)
    for y in (-1, 1):
        s = su(s, ell((-6, y * 28, 38), (21, 9, 29)) - .7 * np.abs(np.sin((X * .5 + Z) * .45)), 2.5)     # wings, ribbed
        s = su(s, cap((0, y * 15, 84), (-3, y * 21, 97), 6, 2.2), 4)                     # ear tufts
        disc = np.sqrt((Y - y * 11.5) ** 2 + (Z - 76) ** 2); ring = np.sqrt((disc - 9) ** 2 + (X - 23.5) ** 2) - 2.2
        s = su(s, ring, 1.5); s = np.minimum(s, ell((22, y * 11.5, 76), (5.5, 5.5, 5.5)))
        for k in (-1, 0, 1): s = su(s, cap((18, y * 12 + k * 3, 4), (31, y * 13 + k * 6, 2.8), 4, 2.6), 1.5)   # toes
    s = su(s, cap((25, 0, 74), (33, 0, 66), 4.2, 1.2), 1.2); s = su(s, cap((-22, 0, 16), (-37, 0, 5), 9, 5), 5)
    s = s + .45 * noise(s.shape, 9, 1) + .22 * noise(s.shape, 3, 2) + .10 * noise(s.shape, 1.2, 3)      # hand-worked clay
    s = np.maximum(s, .0 - Z)                                                               # flat foot at z = 0
    top = Z[(s < 0)].max(); np.save(TMP / "owl.npy", s.astype(np.float32)); (TMP / "owl.json").write_text(json.dumps(dict(lo=lo.tolist(), step=STEP)))
    print("owl grid", s.shape, "height", top)


def markers():
    """[(id, centre xy mm, 4 corners xy mm in ArUco order: top-left, top-right, bottom-right, bottom-left)] in the plate frame, y up on the sheet."""
    out = []
    for i in range(NM):
        a = 2 * np.pi * i / NM; c = RING * np.array([np.cos(a), np.sin(a)]); u = np.array([-np.sin(a), np.cos(a)]); r = np.array([np.cos(a), np.sin(a)])
        h = MARK / 2; out.append((i, c, np.array([c - u * h + r * h, c + u * h + r * h, c + u * h - r * h, c - u * h - r * h])[[1, 0, 3, 2]]))
    return out     # printed face up: seen from above the corner order runs clockwise, as ArUco wants


def mat(kind):
    import cv2
    n = int(2 * MAT_R * PXMM); rng = np.random.default_rng(7); img = np.full((n, n), 235 if kind == "pattern" else 12, np.uint8)
    px = lambda p: np.stack([(p[..., 0] + MAT_R) * PXMM, (MAT_R - p[..., 1]) * PXMM], -1)
    if kind == "pattern":                                                                  # speckles of many sizes, no repeat
        for r, k in ((5, 260), (2.6, 900), (1.3, 3000), (.7, 7000)):
            for x, y in rng.uniform(-MAT_R, MAT_R, (k, 2)):
                q = np.array([(x + r * rng.uniform(.5, 1) * np.cos(t), y + r * rng.uniform(.5, 1) * np.sin(t)) for t in np.sort(rng.uniform(0, 2 * np.pi, 7))])
                cv2.fillPoly(img, [px(q).astype(np.int32)], int(rng.choice([25, 70, 120, 180, 240])), cv2.LINE_AA)
    D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i, c, q in markers():
        big = c + (q - c) * (MARK + 4) / MARK; cv2.fillPoly(img, [np.round(px(big)).astype(np.int32)], 240, cv2.LINE_AA)
        s = int(MARK * PXMM); m = cv2.aruco.generateImageMarker(D, i, s)
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [s, 0], [s, s], [0, s]]), px(q).astype(np.float32))
        w = cv2.warpPerspective(m, H, (n, n), flags=cv2.INTER_AREA, borderValue=0); a = cv2.warpPerspective(np.full_like(m, 255), H, (n, n)); img = np.where(a > 127, w, img)
    cv2.imwrite(str(HERE / f"proof/mat_{kind}.png"), img)
    if kind == "pattern": sheet(img)
    d = cv2.aruco.ArucoDetector(D).detectMarkers(cv2.resize(img, (n // 3, n // 3), interpolation=cv2.INTER_AREA))
    got = {int(k): c[0] * 3 for k, c in zip(d[1].ravel(), d[0])}; err = max(np.abs(got[i] - px(q)).max() for i, _, q in markers()) / PXMM
    print(kind, len(got), "markers read back, corner error mm", round(float(err), 3)); assert len(got) == NM and err < .3


def sheet(img):
    """The page a buyer prints at 100%: the round mat, a cutting line and a 100 mm line to check the printer with. Fits A4 and US letter."""
    from PIL import Image, ImageDraw
    W, H = 200 * PXMM, 250 * PXMM; pg = Image.new("L", (W, H), 255); n = img.shape[0]; x0, y0 = (W - n) // 2, 12 * PXMM; m = Image.new("L", (n, n), 0); ImageDraw.Draw(m).ellipse((0, 0, n - 1, n - 1), fill=255); pg.paste(Image.fromarray(img), (x0, y0), m)
    d = ImageDraw.Draw(pg); d.ellipse((x0, y0, x0 + n, y0 + n), outline=0, width=4); y = y0 + n + 25 * PXMM; a = W // 2 - 50 * PXMM
    d.line((a, y, a + 100 * PXMM, y), fill=0, width=6); [d.line((a + k * 10 * PXMM, y - (60 if k % 10 else 120), a + k * 10 * PXMM, y), fill=0, width=6) for k in range(11)]
    d.text((a, y + 40), "This line must be 100 mm long. Print at 100%, not \"fit to page\".", fill=0, font_size=90); pg.save(HERE / "mat_to_print.pdf", resolution=PXMM * 25.4)


def in_blender():
    import bpy, openvdb
    s = np.load(TMP / "owl.npy"); o = json.loads((TMP / "owl.json").read_text()); g = openvdb.FloatGrid(background=5.0); g.copyFromArray(np.clip(s, -5, 5))
    v, t, q = g.convertToPolygons(isovalue=0.0, adaptivity=0.0); v = v * o["step"] + np.array(o["lo"])
    f = np.vstack([t, q[:, [0, 1, 2]], q[:, [0, 2, 3]]]) if len(t) else np.vstack([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
    np.savez(TMP / "owl_mesh.npz", v=v, f=f); print("mesh", v.shape, f.shape, v.min(0), v.max(0))


def finish():
    import trimesh
    d = np.load(TMP / "owl_mesh.npz"); m = trimesh.Trimesh(d["v"], d["f"]); m = max(m.split(only_watertight=False), key=lambda p: len(p.faces))
    if m.volume < 0: m.invert()
    m.apply_translation((0, 0, -m.bounds[0][2])); m.apply_scale(100 / m.extents[2]); m.export(HERE / "proof/owl_true.ply")
    print("true mesh", len(m.vertices), "watertight", m.is_watertight, "size mm", m.extents.round(2), "cm3", round(m.volume / 1000, 1))


if __name__ == "__main__":
    try: import bpy  # noqa: F401
    except ImportError:
        import subprocess
        owl(); mat("pattern"); mat("black"); from forge.tools import need; subprocess.run([need("blender"), "-b", "--factory-startup", "-P", __file__], check=True); finish()
    else: in_blender()
