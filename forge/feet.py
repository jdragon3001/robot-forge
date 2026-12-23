"""The foot as it is really built, for judging a walk: the printed foot end (hard plastic) and the rubber pad, in place of robot.xml's contact ball.

The ball touches with rubber at every knee angle. The real pad is a small flat disc: when the knee bends far enough, the plastic edge of the foot is lower than the pad."""
from __future__ import annotations
import sys
import numpy as np, trimesh

RUBBER, PLASTIC = .8, .3      # friction on a smooth floor; plastic: see research/walking.md, "The real foot"
BAND = 12.0                   # mm of the foot, from the bottom up, that can reach the floor


def real(m, strip=False, plastic=PLASTIC):
    """meta['contacts'] for forge.train: [link, corners in the link's frame in m, friction share of rubber]. strip: rubber glued round the foot's touching edge."""
    out = []; at = {j.child: np.asarray(j.origin, float) for j in m.joints}
    for f in m.feet:
        mine = [i for i in m.items if i.link == f.link and i.kind != "screw"]; low = min(m.mesh(i).bounds[0][2] for i in mine); pads = 0
        for i in mine:
            v = np.asarray(m.mesh(i).vertices); v = v[v[:, 2] < low + BAND]
            if len(v) < 4 or np.ptp(v, 0).min() < .2: continue
            h = trimesh.convex.convex_hull(v).vertices; rubber = i.look == "rubber"; pads += rubber
            out.append([f.link, ((h - at[f.link]) / 1000).round(6).tolist(), 1. if rubber or strip else plastic / RUBBER])
        if not pads and not strip: print(f"note: {f.link} has no rubber part, so it stands on bare plastic", file=sys.stderr)
    return out


if __name__ == "__main__":      # how far the plastic edge hangs below the pad as the knee bends
    from .assembly import load
    m = load(sys.argv[1]); c = real(m)
    for f in m.feet[:4]:
        j = next(j for j in m.joints if j.child == f.link); ax = np.asarray(j.axis, float); row = []
        for a in (0, 10, 15, 19, 24, 30, 40, 46, 60):
            R = trimesh.transformations.rotation_matrix(np.radians(a), ax)[:3, :3]; z = {k: min((np.array(p) @ R.T)[:, 2].min() for l, p, s in c if l == f.link and (s == 1) == k) * 1000 for k in (True, False)}; row.append(f"{a}:{z[True] - z[False]:+.1f}")
        print(f.link, "plastic below pad, mm, at knee deg", *row, "| corners", [len(p) for l, p, s in c if l == f.link])
