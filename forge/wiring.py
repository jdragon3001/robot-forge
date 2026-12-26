"""Wires as real things: every cable gets a path through the free space of the machine, a loop of slack at each joint it
crosses, and a proof over the full range of motion that it is neither pulled tight nor pinched. Then the electrical check.

`uv run python -m forge.wiring <machine>`

A cable is routed link by link. Inside a link the path is the cheapest way through free space on a grid (Dijkstra; solid cells
cost so much that a blocked way still comes back, with the blocked length reported). Where it crosses a joint it is held at an
anchor on each side, and between the anchors hangs a loop of fixed length. The app draws the very same curve (app/src/wires.js)."""
from __future__ import annotations
import itertools, json, math, sys
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from .assembly import ROOT, Machine, Screw, load, part, to_manifold

CELL = 1.5            # mm of the routing grid
TIGHT = .92           # a loop is pulled when the straight line between its anchors uses more than this share of it
COLORS = dict(red="#d8342b", black="#23252b", orange="#ef8a2b", yellow="#f2c530", blue="#3579d8", green="#3aa655", purple="#8b57c9", white="#f1efe8", brown="#7c5135", grey="#8d929b")
# outer diameter with silicone or PVC jacket, mm; amps a loose wire of this length carries without getting warm (chassis wiring, derated)
AWG = {16: (3.0, 15.0), 18: (2.3, 10.0), 20: (1.8, 7.0), 22: (1.7, 5.0), 24: (1.5, 3.0), 26: (1.3, 2.0), 28: (1.2, 1.2), 30: (.8, .7)}


# ---------------------------------------------------------------- free space
class Space:
    """Distance from every point to the nearest solid of one link, mm; negative inside."""
    def __init__(self, solids, lo, hi, cell=CELL):
        self.lo, self.cell = np.asarray(lo, float), cell
        self.n = np.ceil((np.asarray(hi) - self.lo) / cell).astype(int) + 1
        occ = np.zeros(self.n, bool)
        for s in solids:
            b = s.bounding_box(); k0 = max(0, int((b[2] - self.lo[2]) / cell)); k1 = min(self.n[2] - 1, int((b[5] - self.lo[2]) / cell) + 1)
            for k in range(k0, k1 + 1):
                im = np.zeros((self.n[1], self.n[0]), bool)
                for poly in s.slice(self.lo[2] + k * cell).to_polygons():
                    if len(poly) < 3: continue
                    one = Image.new("1", (int(self.n[0]), int(self.n[1]))); ImageDraw.Draw(one).polygon([tuple(p) for p in (np.asarray(poly) - self.lo[:2]) / cell], fill=1); im ^= np.asarray(one)
                occ[:, :, k] |= im.T
        self.d = (ndimage.distance_transform_edt(~occ) - ndimage.distance_transform_edt(occ)) * cell if occ.any() else np.full(self.n, 1e3)

    def at(self, P):
        P = np.asarray(P, float); return ndimage.map_coordinates(self.d, ((P.reshape(-1, 3) - self.lo) / self.cell).T, order=1, mode="constant", cval=1e3).reshape(P.shape[:-1])


def spaces(m: Machine):
    keep = [i for i in m.items if not isinstance(i, Screw) and not i.flex and i.name not in set(m.meta.get("wire_passes", ()))]
    P = np.vstack([m.mesh(i).bounds for i in m.items]); lo, hi = P.min(0) - 12, P.max(0) + 12
    return {l: Space([to_manifold(m.mesh(i)) for i in keep if i.link == l], lo, hi) for l in m.links}


def swept(m: Machine, S, link):
    """The free space of one link, less the room that the parts moving against it sweep through."""
    sp = S[link]; k = 2; g = np.stack(np.meshgrid(*[np.arange(0, n, k) for n in sp.n], indexing="ij"), -1); P = g * sp.cell + sp.lo; near = np.full(g.shape[:3], 1e3)
    for l in m.links:
        js = [j for j in m.chain(l) if j not in m.chain(link)] + [j for j in m.chain(link) if j not in m.chain(l)]
        if l == link or not js: continue
        for q in poses(m, js, 9):
            f = m.fk(q); T = np.linalg.inv(f[l]) @ f[link]; near = np.minimum(near, S[l].at(P @ T[:3, :3].T + T[:3, 3]))
    full = ndimage.map_coordinates(near, np.stack(np.meshgrid(*[np.arange(n) / k for n in sp.n], indexing="ij")), order=1, mode="nearest"); out = object.__new__(Space); out.lo, out.cell, out.n, out.d = sp.lo, sp.cell, sp.n, np.minimum(sp.d, full); return out


def shortest(sp: Space, a, b, r):
    """Points from a to b through free space, staying r + 1 mm from solids where it can."""
    shape = sp.n; idx = lambda p: tuple(np.clip(np.round((np.asarray(p) - sp.lo) / sp.cell).astype(int), 0, shape - 1))
    pad = np.array([14, 14, 14]); A, B = np.array(idx(a)), np.array(idx(b)); lo = np.maximum(np.minimum(A, B) - pad, 0); hi = np.minimum(np.maximum(A, B) + pad + 1, shape)
    D = sp.d[tuple(slice(x, y) for x, y in zip(lo, hi))]; cost = np.where(D < r * .6, 40.0, 1 + 3 * np.clip((r + 1.0 - D) / (r + 1.0), 0, 1)); n = np.array(D.shape)
    ids = np.arange(D.size).reshape(D.shape); R, C, V = [], [], []
    for s in itertools.product((-1, 0, 1), repeat=3):
        if s <= (0, 0, 0) or not any(s): continue
        u = tuple(slice(max(0, -x), k - max(0, x)) for x, k in zip(s, n)); v = tuple(slice(max(0, x), k - max(0, -x)) for x, k in zip(s, n))
        R.append(ids[u].ravel()); C.append(ids[v].ravel()); V.append(((cost[u] + cost[v]) / 2 * np.linalg.norm(s)).ravel())
    G = coo_matrix((np.concatenate(V), (np.concatenate(R), np.concatenate(C))), shape=(D.size, D.size)).tocsr()
    i0, i1 = np.ravel_multi_index(tuple(A - lo), D.shape), np.ravel_multi_index(tuple(B - lo), D.shape)
    _, prev = dijkstra(G, directed=False, indices=i0, return_predecessors=True); path = [i1]
    while path[-1] != i0 and prev[path[-1]] >= 0: path.append(prev[path[-1]])
    P = (np.array(np.unravel_index(path[::-1], D.shape)).T + lo) * sp.cell + sp.lo
    P[0], P[-1] = a, b; return relax(sp, P, r)


def relax(sp, P, r):
    """Pull the stairs of the grid into a smooth line, without going nearer to solids than the wire is thick."""
    P = resample(P, 3.0); base = np.minimum(sp.at(P), r)
    for _ in range(60):
        Q = P.copy(); Q[1:-1] += .5 * ((P[:-2] + P[2:]) / 2 - P[1:-1]); ok = sp.at(Q) >= base - .05; ok[[0, -1]] = False; P[ok] = Q[ok]
    return P


def resample(P, step):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    if s[-1] < 1e-6: return P[[0, -1]]
    t = np.linspace(0, s[-1], max(2, int(s[-1] / step) + 1)); return np.stack([np.interp(t, s, c) for c in P.T], 1)


def length(P): return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


# ---------------------------------------------------------------- the loop at a joint
T_ = np.linspace(0, 1, 17); H = np.stack([2 * T_**3 - 3 * T_**2 + 1, T_**3 - 2 * T_**2 + T_, -2 * T_**3 + 3 * T_**2, T_**3 - T_**2], 1)
def loop(a, ta, b, tb, L):
    """Smooth curve of length L from a (leaving along ta) to b (arriving against tb, the direction that points away from b)."""
    f = lambda h: H @ np.stack([a, h * np.asarray(ta), b, -h * np.asarray(tb)]); lo, hi = 0.0, 6.0 * L
    if length(f(0)) >= L: return f(0)
    for _ in range(26):
        mid = (lo + hi) / 2
        if length(f(mid)) < L: lo = mid
        else: hi = mid
    return f(lo)


DIRS = np.array([d for d in itertools.product((-1, 0, 1), repeat=3) if any(d)], float); DIRS /= np.linalg.norm(DIRS, axis=1)[:, None]
def poses(m, joints, n=7): return [dict(zip([j.name for j in joints], v)) for v in itertools.product(*[np.linspace(j.lo, j.hi, n if len(joints) < 2 else 5) for j in joints])]


def joint_loop(m, S, la, a, lb, b, r):
    """Best place, direction and length for the loop between link la near a and link lb near b; searches again while it is pinched."""
    best = None
    for seed in range(1, 9):
        x = _joint_loop(m, S, la, a, lb, b, r, 900, seed)
        if best is None or min(x["clear_mm"], .3) > min(best["clear_mm"], .3): best = x
        if best["clear_mm"] >= 0: break
    return best


def _joint_loop(m, S, la, a, lb, b, r, tries, seed):
    rng = np.random.default_rng(seed); js = [j for j in m.chain(lb) if j not in m.chain(la)] + [j for j in m.chain(la) if j not in m.chain(lb)]
    Q = poses(m, js); F = [m.fk(q) for q in Q]; REL = [np.linalg.inv(f[la]) @ f[lb] for f in F]
    move = lambda T, p: p @ T[:3, :3].T + T[:3, 3]; back = [np.linalg.inv(T) for T in REL]
    def score(A, ta, B, tb, L):
        worst, pull = 1e3, 0.0
        for T, K in zip(REL, back):
            b2 = move(T, B); c = np.linalg.norm(b2 - A); pull = max(pull, c / L); P = loop(A, ta, b2, T[:3, :3] @ tb, L)[1:-1]
            worst = min(worst, S[la].at(P).min(), S[lb].at(move(K, P)).min())
            if worst < -4: break
        return worst - r, pull
    def near(sp, p, k):                            # free places near the wanted anchor
        c = p + rng.normal(0, 3.2, (k * 8, 3)); c[0] = p; d = sp.at(c); c = c[(d > r) | (np.arange(len(c)) == 0)]; return c[:k]
    As, Bs = near(S[la], np.asarray(a, float), 40), near(S[lb], np.asarray(b, float), 40); best = None
    for t in range(tries):
        if best is None or t < tries * .6: A, B, ta, tb, k = As[rng.integers(len(As))], Bs[rng.integers(len(Bs))], DIRS[rng.integers(26)], DIRS[rng.integers(26)], rng.uniform(1.12, 1.7)
        else:
            A, ta, B, tb, k = best[1]; A = A + rng.normal(0, 1, 3); B = B + rng.normal(0, 1, 3); ta = ta + rng.normal(0, .25, 3); tb = tb + rng.normal(0, .25, 3); ta /= np.linalg.norm(ta); tb /= np.linalg.norm(tb); k = np.clip(k + rng.normal(0, .06), 1.1, 2)
            if S[la].at(A) < r * .8 or S[lb].at(B) < r * .8: continue
        L = k * max(np.linalg.norm(move(T, B) - A) for T in REL); gap, pull = score(A, ta, B, tb, L)
        v = min(gap, 1.0) - .012 * L - .05 * (np.linalg.norm(A - a) + np.linalg.norm(B - b)) / 5
        if best is None or v > best[0]: best = (v, (A, ta, B, tb, k), L, gap, pull)
    _, (A, ta, B, tb, k), L, gap, pull = best
    return dict(kind="loop", a=dict(link=la, p=A, t=ta), b=dict(link=lb, p=B, t=tb), length=round(L, 1), clear_mm=round(float(gap), 2), pull=round(float(pull), 3), poses=len(Q))


# ---------------------------------------------------------------- all cables of a machine
def route(m: Machine, S=None):
    """One record per cable: runs inside links and loops across joints, in design-pose coordinates."""
    S = S or spaces(m); links = sorted({l for w in m.wires for l, _ in w.path})
    def each(f, xs):                                          # every core of the Linux computers; one after the other on a Mac, where a child cannot take over the solids
        global _JOB
        if sys.platform != "linux": return [f(x) for x in xs]
        import multiprocessing as mp, os; _JOB = f
        with mp.get_context("fork").Pool(min(len(xs), max(1, (os.cpu_count() or 2) - 4))) as p: return p.map(_work, xs, 1)
    room = dict(zip(links, each(lambda l: swept(m, S, l), links))); return each(lambda w: _cable(m, S, room, w), m.wires)


def _work(x): return _JOB(x)


def _cable(m, S, room, w):
    segs, r = [], w.d / 2; runs = [(l, [np.asarray(p, float) for _, p in g]) for l, g in itertools.groupby(w.path, key=lambda x: x[0])]; loops = []
    for (la, pa), (lb, pb) in zip(runs, runs[1:]): loops.append(joint_loop(m, S, la, pa[-1], lb, pb[0], r))
    for k, (l, pts) in enumerate(runs):
        pts = list(pts)
        if k: pts[0] = np.asarray(loops[k - 1]["b"]["p"])
        if k < len(loops): pts[-1] = np.asarray(loops[k]["a"]["p"]) if len(pts) > 1 or not k else pts[-1]
        if len(pts) == 1 and k < len(loops): pts.append(np.asarray(loops[k]["a"]["p"]))
        P = [shortest(room[l], a, b, r) for a, b in zip(pts, pts[1:]) if np.linalg.norm(a - b) > .5]
        if P:
            P = np.vstack([P[0]] + [x[1:] for x in P[1:]]); d = room[l].at(P); step = length(P) / max(1, len(P) - 1); s0 = np.arange(len(P)) * step; inner = (s0 > 9) & (s0[-1] - s0 > 9)      # the ends sit in a plug
            segs.append(dict(kind="run", link=l, pts=P, length=round(length(P), 1), blocked_mm=round(float(((d < -.8) & inner).sum() * step), 1)))
        if k < len(loops): segs.append(loops[k])
    need = sum(s["length"] for s in segs)
    return dict(name=w.name, d=w.d, segs=segs, need_mm=round(need, 1), has_mm=w.length, spare_mm=round(w.length - need, 1), cores=[dict(c) for c in w.cores], ends=list(w.ends))


def faults(routes):
    bad = []
    for w in routes:
        if w["spare_mm"] < 0: bad.append(dict(cable=w["name"], problem="too short", needs_mm=w["need_mm"], has_mm=w["has_mm"]))
        for s in w["segs"]:
            if s["kind"] == "run" and s["blocked_mm"] > 0: bad.append(dict(cable=w["name"], problem="runs through a solid part", mm=s["blocked_mm"], link=s["link"]))
            if s["kind"] == "loop" and s["pull"] > TIGHT: bad.append(dict(cable=w["name"], problem="pulled tight", share=s["pull"]))
            if s["kind"] == "loop" and s["clear_mm"] < -.3: bad.append(dict(cable=w["name"], problem="pinched at the joint", overlap_mm=-s["clear_mm"], between=[s["a"]["link"], s["b"]["link"]]))
    return bad


def write(m: Machine, out=None):
    """build/wiring.json: every route, what is wrong with it, the electrical check and the wire list."""
    from . import electric, moves
    R = route(m); bad = faults(R); e = electric.check(m)
    r = dict(ok=not bad and e["ok"], cables=R, faults=bad, electric=e, table=moves.table(m), poses=sum(s.get("poses", 0) for w in R for s in w["segs"]))
    out = out or ROOT / "machines" / m.name / "build"; out.mkdir(parents=True, exist_ok=True)
    num = lambda x: [num(y) for y in x] if isinstance(x, (list, tuple, np.ndarray)) else round(float(x), 2) if isinstance(x, (float, np.floating)) else int(x) if isinstance(x, np.integer) else {k: num(v) for k, v in x.items()} if isinstance(x, dict) else x
    (out / "wiring.json").write_text(json.dumps(num(r))); return r


if __name__ == "__main__":
    import time
    if "--write" in sys.argv: r = write(load(sys.argv[1])); print(sys.argv[1], r["ok"], json.dumps(r["faults"], default=float), json.dumps(r["electric"], indent=1)); sys.exit(not r["ok"])
    t = time.time(); m = load(sys.argv[1]); R = route(m)
    for w in R: print(f'{w["name"]:16} needs {w["need_mm"]:6.1f} has {w["has_mm"]:5} |', *[f'{s["link"]} {s["length"]:.0f}mm blocked {s["blocked_mm"]}' if s["kind"] == "run" else f'loop {s["length"]:.0f}mm clear {s["clear_mm"]} pull {s["pull"]}' for s in w["segs"]], sep="  ")
    print(json.dumps(faults(R), indent=1)); print(f"{time.time() - t:.0f} s")
