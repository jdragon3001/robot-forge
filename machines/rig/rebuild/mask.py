"""Step 1 of a rebuild, for real photos too: find the printed markers, work out where each photo was taken from, and blacken
everything that is not the turning plate or the space above it. A still background would tell the solver that nothing turned.
`uv run --no-sync --with opencv-contrib-python python -m machines.rig.rebuild.mask <photos> <out>`"""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np
from ..capture import outline
from ..testobject import markers


def focal_px(im):
    """Pixels, from the 35 mm number the phone writes (diagonal rule)."""
    eq = float(im.getexif().get_ifd(0x8769)[0xA405]); return eq / 43.267 * float(np.hypot(*im.size))


def run(photos, out):
    import cv2
    from PIL import Image, ImageDraw
    out = Path(out); (out / "masked").mkdir(parents=True, exist_ok=True); [f.unlink() for f in (out / "masked").glob("*")]
    pr = cv2.aruco.DetectorParameters(); pr.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX; pr.cornerRefinementWinSize = 4
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), pr); known = {i: q for i, _, q in markers()}; found = {}; lost = []; flip = np.diag([1., -1, -1, 1])
    for f in sorted(Path(photos).glob("*.jpg")):
        im = Image.open(f); g = np.asarray(im.convert("L")); W, H = im.size; fp = focal_px(im); K = np.array([[fp, 0, (W - 1) / 2], [0, fp, (H - 1) / 2], [0, 0, 1.]])     # pixel centres count from 0
        c, ids, _ = det.detectMarkers(g); hit = {int(k): q[0].tolist() for k, q in zip([] if ids is None else ids.ravel(), c) if int(k) in known}
        if len(hit) < 4: lost.append(f.name); continue
        obj = np.array([np.r_[p, 0] for k in hit for p in known[k]]); px = np.array([p for q in hit.values() for p in q])
        for _ in range(3):                                          # all corners at once: a flat sheet from few points can flip over
            r, t = (x[0] for x in cv2.solvePnPGeneric(obj, px, K, None, flags=cv2.SOLVEPNP_IPPE)[1:3]); r, t = cv2.solvePnPRefineLM(obj, px, K, None, r, t); e = np.linalg.norm(cv2.projectPoints(obj, r, t, K, None)[0][:, 0] - px, axis=1); good = e < max(3 * np.median(e), .5)
            if good.all() or good.sum() < 12: break
            obj, px = obj[good], px[good]
        if np.median(e) > 6 * W / 4032 + 2 or len(px) < 12: lost.append(f.name); continue
        M = np.eye(4); M[:3, :3] = cv2.Rodrigues(r)[0]; M[:3, 3] = t[:, 0]; cam = np.linalg.inv(flip @ M)          # OpenCV looks along +z, ours along -z
        q = outline(cam, np.eye(4), fp, W, H, grow=1.5); hull = cv2.convexHull(q.astype(np.float32))[:, 0]
        m = Image.new("L", im.size, 0); ImageDraw.Draw(m).polygon([tuple(p) for p in hull], fill=255); Image.composite(im, Image.new("RGB", im.size), m).save(out / "masked" / f.name, quality=96, subsampling=0, exif=im.getexif())
        found[f.name] = dict(size=[W, H], f_px=fp, corners=hit, cam=cam.tolist())
    (out / "markers.json").write_text(json.dumps(found)); print(len(found), "photos masked,", len(lost), "without enough markers", lost[:8], "| markers per photo", np.mean([len(v["corners"]) for v in found.values()]).round(1))


if __name__ == "__main__": run(sys.argv[1], sys.argv[2])
