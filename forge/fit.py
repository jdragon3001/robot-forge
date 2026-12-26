"""Assembly proof: does anything collide, can every screw be reached, does it hold, does it go together in order?

Every test uses the true meshes and exact overlap volumes, not bounding boxes.
`uv run python -m forge.fit <machine> [--inflate item=mm]`
"""
from __future__ import annotations
import itertools, json, math, sys
import numpy as np, trimesh, manifold3d as mf
from .assembly import Machine, Screw, to_manifold, rot_about, load

EPS_VOL = 0.6     # mm3: below this an overlap is tessellation noise, not contact


class Fit:
    def __init__(self, m: Machine, inflate=None):
        self.m = m
        # parts built up on the bench: meta['subassemblies'] = {name: {items, step it joins the machine, insert}}
        self.sub = {n: (k, s["step"]) for k, s in m.meta.get("subassemblies", {}).items() for n in s["items"]}
        self.solid, self.box = {}, {}
        for i in m.items:
            mesh = m.mesh(i)
            s = to_manifold(mesh)
            if s.is_empty() or s.status() != mf.Error.NoError:
                raise ValueError(f"{i.name}: not a sound solid ({s.status()})")
            if inflate and i.name in inflate:
                r = inflate[i.name]
                s = s.minkowski_sum(mf.Manifold.sphere(r, 8))
            self.solid[i.name] = s
            b = s.bounding_box(); self.box[i.name] = (np.array(b[:3]), np.array(b[3:]))

    def met(self, a, b, step):
        """Are two items in the same assembly before `step`? A leg on the bench cannot block a screw in the body."""
        (sa, na), (sb, nb) = self.sub.get(a.name, (None, -1)), self.sub.get(b.name, (None, -1))
        return sa == sb or (na < step and nb < step)

    # ---- primitives
    @staticmethod
    def move(s, T): return s if T is None else s.transform(np.asarray(T)[:3, :4])

    @staticmethod
    def _hit_box(a, Ta, b, Tb):
        def aabb(bx, T):
            if T is None: return bx
            lo, hi = bx; c, h = (lo + hi) / 2, (hi - lo) / 2
            c2 = T[:3, :3] @ c + T[:3, 3]; h2 = np.abs(T[:3, :3]) @ h
            return c2 - h2, c2 + h2
        (al, ah), (bl, bh) = aabb(a, Ta), aabb(b, Tb)
        return bool(np.all(al < bh) and np.all(bl < ah))

    def overlap(self, a, b, Ta=None, Tb=None):
        if not self._hit_box(self.box[a], Ta, self.box[b], Tb): return 0.0
        return (self.move(self.solid[a], Ta) ^ self.move(self.solid[b], Tb)).volume()

    # ---- 1. nothing collides, in any pose
    def static(self):
        """Pairs inside one link never move relative to each other: test once."""
        out = []
        for a, b in itertools.combinations(self.m.items, 2):
            if a.link != b.link: continue
            v = self.overlap(a.name, b.name)
            if v > max(EPS_VOL, self.m.allowed(a, b)): out.append(dict(a=a.name, b=b.name, mm3=round(v, 2), q={}))
        return out

    def sweep(self, steps=9, samples=400, seed=0):
        """Every pair of links, through the full range of only the joints that lie between them."""
        m, out, rng, tested = self.m, [], np.random.default_rng(seed), 0
        by_link = {l: [i for i in m.items if i.link == l and not i.flex] for l in m.links}
        for la, lb in itertools.combinations(m.links, 2):
            ca, cb = m.chain(la), m.chain(lb)
            js = [j for j in ca if j not in cb] + [j for j in cb if j not in ca]
            grids = [np.linspace(j.lo, j.hi, steps) for j in js]
            if steps ** len(js) <= max(samples, steps ** 2):
                poses = list(itertools.product(*grids))
            else:  # corners of the box are where legs meet, then fill the inside
                poses = list(itertools.product(*[(j.lo, (j.lo + j.hi) / 2, j.hi) for j in js]))
                poses += [tuple(rng.uniform(j.lo, j.hi) for j in js) for _ in range(samples)]
            worst = {}
            for p in poses:
                q = {j.name: float(v) for j, v in zip(js, p)}
                T = m.fk(q); rel = np.linalg.inv(T[la]) @ T[lb]; tested += 1
                for a in by_link[la]:
                    for b in by_link[lb]:
                        v = self.overlap(a.name, b.name, None, rel)
                        if v > max(EPS_VOL, m.allowed(a, b)) and v > worst.get((a.name, b.name), (0,))[0]:
                            worst[a.name, b.name] = (v, q)
            out += [dict(a=k[0], b=k[1], mm3=round(v, 2), q={x: round(y, 3) for x, y in q.items()}) for k, (v, q) in worst.items()]
        self.poses_tested = tested
        return out

    # ---- 2. a screwdriver reaches each screw
    def driver(self, s: Screw, inset=0.3):
        from .rules import DRIVERS
        d = DRIVERS[tool_of(s)]  # shaft_d, shaft_l, handle_d, handle_l
        a = np.asarray(s.axis, float); a /= np.linalg.norm(a)
        hh = head_height(s)
        z = mf.Manifold.cylinder(d["shaft_l"], d["shaft_d"] / 2, quality=20) + \
            mf.Manifold.cylinder(d["handle_l"], d["handle_d"] / 2, quality=24).translate((0, 0, d["shaft_l"]))
        T = trimesh.geometry.align_vectors([0, 0, 1], -a); T = np.array(T)
        T[:3, 3] = np.asarray(s.head) - a * (hh + inset)
        return z.transform(T[:3, :4])

    def screw_access(self, poses=7):
        """Each screw, at the step it goes in, against everything already in place."""
        out = []
        for s in self.m.screws:
            present = [i for i in self.m.items if i.step <= s.step and i is not s and not i.flex
                       and self.met(i, s, s.step + 1)
                       and not (isinstance(i, Screw) and i.step == s.step and tuple(i.axis) != tuple(s.axis))]
            tool = self.driver(s); b = tool.bounding_box(); tb = (np.array(b[:3]), np.array(b[3:]))
            linked = sorted({i.link for i in present if i.link != s.link})
            js = [j for j in self.m.joints if j.child in {l for i in linked + [s.link] for l in self._up(i)}]
            tries = [s.access_q] if s.access_q is not None else self._access_poses(js, poses)
            best = None
            for q in tries:
                T = self.m.fk(q); inv = np.linalg.inv(T[s.link]); hits = {}
                for i in present:
                    rel = inv @ T[i.link]
                    if not self._hit_box(tb, None, self.box[i.name], rel): continue
                    v = (tool ^ self.move(self.solid[i.name], rel)).volume()
                    if v > EPS_VOL: hits[i.name] = round(v, 1)
                if best is None or sum(hits.values()) < sum(best[1].values()): best = (q, hits)
                if not hits: break
            if best[1]: out.append(dict(screw=s.name, step=s.step, blocked_by=best[1], q=best[0]))
            else: s.meta_q = best[0]
        return out

    def _up(self, l): return [l] if l == self.m.root else [l] + self._up(self.m.joint_of[l].parent)

    def _access_poses(self, js, n):
        yield {}
        yield dict(self.m.stand)
        for j in js:
            for v in np.linspace(j.lo, j.hi, n): yield {j.name: float(v)}
        for a, b in itertools.combinations(js, 2):
            for va in (a.lo, a.hi):
                for vb in (b.lo, b.hi): yield {a.name: va, b.name: vb}

    # ---- 3. parts go in, in order
    def slide(self, name, path, against, n=14, q=None):
        """Move an item along its way in; return what it hits before it is home."""
        T = self.m.fk(q or {}); pts = [np.asarray(p, float) for p in path] + [np.zeros(3)]
        me = self.m.by_name[name]; Tme = T[me.link]; hits = {}
        for p0, p1 in zip(pts, pts[1:]):
            for t in np.linspace(0, 1, n):
                off = p0 + (p1 - p0) * t
                S = np.eye(4); S[:3, 3] = off; A = Tme @ S
                for o in against:
                    v = self.overlap(name, o.name, A, T[o.link])
                    home = self.m.allowed(me, o)
                    if v > max(EPS_VOL, home): hits[o.name] = max(hits.get(o.name, 0), round(v, 1))
        return hits

    def order(self):
        out = []
        for i in self.m.items:
            if i.flex: continue
            before = [o for o in self.m.items if o.step < i.step and not o.flex and self.met(o, i, i.step)]
            q = next((s.q for s in self.m.steps if s.n == i.step), {})
            hits = self.slide(i.name, i.insert, before, q=q)
            if hits: out.append(dict(item=i.name, step=i.step, hits=hits))
        for k, s in self.m.meta.get("subassemblies", {}).items():     # then each finished subassembly, as one block
            n = s["step"]; q = next((x.q for x in self.m.steps if x.n == n), {})
            there = [o for o in self.m.items if o.step < n and not o.flex and o.name not in s["items"] and self.sub.get(o.name, (0, -1))[1] < n]
            hits = {}
            for i in s["items"]: hits.update({f"{i} / {o}": v for o, v in self.slide(i, s["insert"], there, q=q).items()})
            if hits: out.append(dict(item=k, step=n, hits=hits))
        return out

    def removable(self):
        out = []
        for name, how in self.m.remove.items():
            gone = lambda n: any(n == f or (f.endswith("*") and n.startswith(f[:-1])) for f in how["first"])
            left = [i for i in self.m.items if i.name != name and not gone(i.name) and not i.flex]
            hits = self.slide(name, how["path"][::-1], left, q=self.m.stand)
            if hits: out.append(dict(item=name, hits=hits))
        return out

    # ---- 4. wires keep slack at every pose
    def wires(self, n=5):
        out = []
        for w in self.m.wires:
            js = {j.name: j for l, _ in w.path for j in self.m.chain(l)}.values()
            worst = 0
            for p in itertools.product(*[np.linspace(j.lo, j.hi, n) for j in js]):
                q = {j.name: v for j, v in zip(js, p)}; T = self.m.fk(q)
                pts = [(T[l] @ np.r_[x, 1])[:3] for l, x in w.path]
                worst = max(worst, sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))
            if worst + w.min_slack > w.length: out.append(dict(wire=w.name, needs=round(worst + w.min_slack, 1), has=w.length))
        return out

    def held(self):
        """Every printed or bought item is fixed by a screw, or says what else holds it (meta 'held_by')."""
        s = {n for x in self.m.screws for n in x.joins}; other = self.m.meta.get("held_by", {})
        return [i.name for i in self.m.items if not isinstance(i, Screw) and i.name not in s and i.name not in other]

    def bite(self, s):
        """mm of thread that runs in a closed ring of plastic of the part the screw threads into: eight points round it, every 0.25 mm."""
        g = self.m.mesh(s.joins[-1]); a = np.asarray(s.axis, float); a /= np.linalg.norm(a); M, L = s.size.split("x")
        u = np.cross(a, (0, 0, 1) if abs(a[2]) < .9 else (1, 0, 0)); u /= np.linalg.norm(u); w = np.cross(a, u)
        t = np.arange(.25, float(L), .25); h = np.radians(np.arange(0, 360, 45)); r = float(M[1:]) / 2 + .15
        P = np.asarray(s.head, float) + t[:, None, None] * a + r * (np.cos(h)[:, None] * u + np.sin(h)[:, None] * w)
        return .25 * int(g.contains(P.reshape(-1, 3)).reshape(len(t), len(h)).all(1).sum())

    def grip(self):
        """Screws that cut their own thread in a printed part and have too little closed plastic round them: a servo pulls at its ear
        screws, so those need the full length of the print rules (2.5 d); covers, boards, bars and a slow stepper need half of it."""
        from .rules import SCREWS
        out, servos = [], {j.servo for j in self.m.joints if j.servo and "stepper" not in (self.m.by_name[j.servo].part or "")}
        for s in self.m.screws:
            if not s.joins or self.m.by_name[s.joins[-1]].kind != "printed": continue
            need, has = SCREWS[s.size.split("x")[0]]["engage"] * (1 if servos & set(s.joins) else .5), self.bite(s)
            if has < need: out.append(dict(screw=s.name, part=s.joins[-1], holds_mm=has, needs_mm=need))
        return out

    def all(self, quick=False):
        r = dict(static=self.static(), sweep=self.sweep(5 if quick else 9, 60 if quick else 400),
                 screw_access=self.screw_access(), order=self.order(), removable=self.removable(),
                 wires=self.wires(), not_held=self.held(), grip=self.grip())
        r["ok"] = not any(r.values()); r["poses_tested"] = self.poses_tested; r["items"] = len(self.m.items)
        r["screws"] = len(self.m.screws)
        return r


def tool_of(s):
    from .rules import SCREWS
    return s.drive or SCREWS[s.size.split("x")[0]][s.style]["drive"]


def head_height(s):
    from .rules import SCREWS
    return SCREWS[s.size.split("x")[0]][s.style]["head_h"]


if __name__ == "__main__":
    a = sys.argv[1:]; inf = {}
    for x in a[1:]:
        if "=" in x: k, v = x.split("="); inf[k] = float(v)
    r = Fit(load(a[0]), inf).all(quick="--quick" in a)
    if "--brief" in a:
        for k, v in r.items(): print(k, v if not isinstance(v, list) else len(v), *([str(x)[:230] for x in v[:30]] if isinstance(v, list) else []), sep="\n   ")
    else: print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["ok"] else 1)
