"""Captions: Geist (SIL Open Font Licence), few words, one accent colour."""
from functools import lru_cache
from pathlib import Path
import collections, colorsys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from .rig import ease

FONT = Path(__file__).parent / "fonts"
# style: x, y (of the line top), size, bold, widest line (px, 1920 wide)
STYLE = dict(title=(118, 96, 96, 1, 1700), sub=(122, 214, 38, 0, 1500), price=(112, 232, 150, 1, 900), sub3=(122, 424, 34, 0, 470),
             quote=(122, 236, 42, 0, 640), note=(122, 940, 30, 0, 1500),
             card=(116, 372, 176, 1, 1100), card2=(124, 580, 52, 1, 1100), card3=(124, 668, 36, 0, 1100))


def accent(d):
    """The robot's own colour, made light enough to read on black."""
    rgb = lambda c: [int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]; w = collections.Counter()
    for i in d["items"]:
        if i["kind"] == "printed": w[i["color"]] += (max(rgb(i["color"])) - min(rgb(i["color"]))) * (i["mass_g"] or 1)      # the liveliest colour that there is most of
    c = d.get("meta", {}).get("accent") or (max(w, key=w.get) if w else "#ff6b35"); h, l, s = colorsys.rgb_to_hls(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    return tuple(int(255 * x) for x in colorsys.hls_to_rgb(h, min(max(l, 0.60), 0.75), max(s, 0.55)))


@lru_cache(256)
def line(segs, style, k, acc):
    """-> (RGBA array, x, y). segs: ((text, ''|'a'|'g'), ...)"""
    x, y, size, bold, wide = STYLE[style]; full = "".join(s[0] for s in segs); f = None
    for z in range(size, 12, -2):
        f = ImageFont.truetype(str(FONT / ("Geist-Bold.ttf" if bold else "Geist-Regular.ttf")), round(z * k))
        if style in ("sub3", "quote") or f.getlength(full) <= wide * k: break
    rows = [[]]; w = 0; gap = -0.025 * size * k if bold else 0
    col = {"": (245, 245, 247), "a": acc, "g": (160, 163, 170)}
    for text, c in segs:
        for word in [p + " " for p in text.split(" ")] if style in ("sub3", "quote") else [text]:
            n = f.getlength(word)
            if style in ("sub3", "quote") and w + n > wide * k and rows[-1]: rows.append([]); w = 0
            rows[-1].append((word, c)); w += n
    lh = int(size * k * 1.3); im = Image.new("RGBA", (int(wide * k) + 60, lh * len(rows) + 20), (0, 0, 0, 0)); d = ImageDraw.Draw(im)
    for r, row in enumerate(rows):
        px = 0.0
        for word, c in row:
            for ch in word: d.text((px, r * lh), ch, font=f, fill=(*col[c], 255)); px += f.getlength(ch) + gap      # letter by letter: tight tracking
    return np.asarray(im).astype(np.float32) / 255, round(x * k), round(y * k)


def put(img, words, t, k, acc):
    """Draw every caption alive at time t on a float picture [H,W,3] in 0..1."""
    for a, b, segs, style in words:
        if not a <= t <= b: continue
        if isinstance(segs, dict): v = segs["to"] * float(1 - (1 - np.clip((t - segs["t0"]) / (segs["t1"] - segs["t0"]), 0, 1)) ** 3); segs = [[f"${v:.2f}", "a"]]
        o = float(ease((t - a) / 0.45) * (1 - ease((t - b + 0.25) / 0.25))); g, x, y = line(tuple(map(tuple, segs)), style, k, acc); y += round(16 * k * (1 - float(ease((t - a) / 0.6)))); h, w = min(g.shape[0], img.shape[0] - y), min(g.shape[1], img.shape[1] - x)
        al = g[:h, :w, 3:] * o; img[y:y + h, x:x + w] = img[y:y + h, x:x + w] * (1 - al) + g[:h, :w, :3] * al
    return img
