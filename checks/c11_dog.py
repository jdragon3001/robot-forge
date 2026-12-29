"""C11: the dog's own program (built for this computer) drives the simulated dog: it stands up from lying flat, turns on the spot, and
at every angle stops before it walks off the desk, forwards and backwards. Then the same with the edge sensors switched off: it must fall.

    uv run python checks/c11_dog.py [machine] [--angles 0,30,60]"""
import sys; sys.path.insert(0, "."); sys.stdout.reconfigure(line_buffering=True)
import numpy as np
from forge import firmware as fw, hil, train
from forge.assembly import ROOT, load

REACH = .20            # m: the farthest place the edge sensor may be set to see; the guide sets it so that the desk is seen and the floor is not
G = np.array([0, 0, 9.81])


def rot(q): W, X, Y, Z = q; return np.array([[1 - 2 * (Y * Y + Z * Z), 2 * (X * Y - W * Z), 2 * (X * Z + W * Y)], [2 * (X * Y + W * Z), 1 - 2 * (X * X + Z * Z), 2 * (Y * Z - W * X)], [2 * (X * Z - W * Y), 2 * (Y * Z + W * X), 1 - 2 * (X * X + Y * Y)]])


class World:
    """The dog on a desk whose edge is a straight line, `far` metres from the dog's middle, its normal turned by `deg` from the nose."""
    def __init__(self, m, exe, far=None, deg=0., seed=1, blind=False):
        c = fw.controller(m); xml = open(c.xml).read(); self.m, self.J, self.blind = m, m.joints, blind; self.n, self.far = np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg))]), far
        if far is not None:
            a = xml.index('<geom name="floor"'); b = xml.index("/>", a) + 2; mu = xml[a:b].split('friction="')[1].split('"')[0]; p = self.n * (far - 3)
            xml = xml[:a] + f'<geom name="floor" type="box" size="3 6 .3" pos="{p[0]} {p[1]} -.3" euler="0 0 {np.radians(deg) if "radian" in xml[:600] else deg}" contype="4" conaffinity="2" condim="4" friction="{mu}"/><geom name="ground" type="plane" size="20 20 .1" pos="0 0 -.7" contype="4" conaffinity="2"/>' + xml[b:]
            f = ROOT / ".tmp" / "desk.xml"; f.parent.mkdir(exist_ok=True); f.write_text(xml); c.xml = f
        self.env = e = train.WalkEnvBatch(c.xml, c.meta, 1, 0, randomize=0, gait=c.gait, gait_type=c.gait_type, v_ref=c.v_ref); self.idx = [[j.name for j in self.J].index(n) for n in c.meta["joints"]]; self.v = c.v_ref
        self.R = np.array(fw.imu_matrix(m.meta["imu_axes"]), float); self.rng = np.random.default_rng(seed); self.acc, self.gyro = G, np.zeros(3); self.link = hil.Link([str(exe)]); self.q = np.array([m.stand.get(j.name, 0.) for j in self.J]); self.path = []; self.margin = 9.; self.saw = False
        o = np.array(m.meta.get("root_origin", (0, 0, 0)), float); self.eyes = [(np.array(p) - o, np.array(d)) for p, d in (m.meta["edge_eyes"][k] for k in ("fl", "fr", "rl", "rr"))]; self.feet = [e.m.geom(n).id for n in c.meta["feet"]] if hasattr(e, "m") else None
    def ok(self, s): return self.link.ask(s, lambda l: l.startswith(("ok", "ERR", "trim", "saved")))
    def edges(self, p, B):
        if self.far is None or self.blind: return 0
        out = 0
        for k, (o, d) in enumerate(self.eyes):
            a, r = p + B @ o / 1000, B @ d
            if r[2] > -1e-3: out |= 1 << k; continue
            t = -a[2] / r[2]; h = a + t * r
            if t > REACH or h[:2] @ self.n > self.far: out |= 1 << k
        return out
    def run(self, seconds, go=None):
        e = self.env
        for k in range(round(seconds / .02)):
            if go and k % 10 == 0: self.ok(f"go {go[0]:.4f} {go[1]:.4f} 0.5")
            p, B = e.qp[0, e.rq:e.rq + 3].copy(), rot(e.qp[0, e.rq + 3:e.rq + 7]); ed = self.edges(p, B); self.saw |= bool(ed)
            mode, us = self.link.tick(self.R.T @ (self.acc + self.rng.normal(size=3) * .15), self.R.T @ (self.gyro + self.rng.normal(size=3) * .02), 8., ed)
            q = np.array([fw.pulse_to_q(self.m, j, u) for j, u in zip(self.J, us)]); self.q = np.where(us == 0, self.q, q); v0 = e.qv[0, e.rv:e.rv + 3].copy(); e.apply(np.clip(self.q[self.idx], *e.lim.T)[None])
            B = rot(e.qp[0, e.rq + 3:e.rq + 7]); self.acc = B.T @ ((e.qv[0, e.rv:e.rv + 3] - v0) / .02 + G); self.gyro = e.qv[0, e.rv + 3:e.rv + 6].copy(); p = e.qp[0, e.rq:e.rq + 3]; self.path.append((*p, np.degrees(np.arctan2(B[1, 0], B[0, 0])), B[2, 2], *self.q))
            if self.far is not None:
                T = self.m.fk({j.name: v for j, v in zip(self.J, self.q)}); o = np.array(self.m.meta.get("root_origin", (0, 0, 0)), float)
                for f in self.m.feet: w = p + B @ ((T[f.link][:3, :3] @ np.array(f.pos, float) + T[f.link][:3, 3] - o) / 1000); self.margin = min(self.margin, self.far - w[:2] @ self.n)
            if B[2, 2] < .5 or p[2] < -.05: self.mode = mode; return False
        self.mode = mode; return True
    def close(self): self.link.close(); self.env.close()


def main():
    a = [x for x in sys.argv[1:] if not x.startswith("--")]; m = load(a[0] if a else "spot"); d = ROOT / ".tmp" / "firmware" / m.name; bad = []
    deg = [float(x) for x in next((x.split("=")[1] for x in sys.argv if x.startswith("--angles=")), "0,15,30,45,60,75").split(",")]
    sk = fw.generate(m, d, "esp32s3", fw.controller(m)); sk = sk[0] if isinstance(sk, tuple) else sk; hil.native(sk, d / "native").close(); exe = d / "native"
    def need(ok, what): print("  ok  " if ok else "  FAIL", what); bad.append(what) if not ok else None
    w = World(m, exe); w.run(4); z = w.path[-1][2]; w.ok("pose lie_down"); w.run(4); low = w.path[-1][2]; w.ok("pose stand"); up = w.run(4); need(up and abs(w.path[-1][2] - z) < .006 and low < z - .03, f"lies down flat ({1000 * low:.0f} mm high) and stands up again ({1000 * w.path[-1][2]:.0f} mm)")
    p0 = np.array(w.path[-1]); w.run(6, (0, .8)); p1 = np.array(w.path[-1]); t = np.ptp(np.unwrap(np.radians([x[3] for x in w.path[-300:]]))); need(np.degrees(t) > 150 and np.hypot(*(p1 - p0)[:2]) < .06, f"turns on the spot: {np.degrees(t):.0f} degrees in 6 s, {1000 * np.hypot(*(p1 - p0)[:2]):.0f} mm away from where it began")
    for name in [p for p in m.poses if p not in ("stand", "lie_down")]: w.ok(f"pose {name}"); need(w.run(3) and w.path[-1][4] > .8, f"holds {name}")
    w.close()
    for back in (False, True):
        for x in deg:
            w = World(m, exe, far=.30, deg=x + (180 if back else 0)); w.run(3); v = -.7 * w.v if back else w.v; up = w.run(14, (v, 0)); w.close()
            need(up and w.margin > 0 and (w.saw or w.margin > .1), f"{'backwards' if back else 'forwards'} at the edge, {x:.0f} degrees from square: {'stays on the desk' if up else 'FELL'}, nearest foot {1000 * w.margin:.0f} mm from the edge")
    w = World(m, exe, far=.30, blind=True); w.run(3); need(not w.run(14, (w.v, 0)), "with the sensors off it falls, so this test can fail"); w.close()
    print("C11 FAIL: " + "; ".join(bad) if bad else "C11 ok"); return bool(bad)


if __name__ == "__main__": sys.exit(main())
