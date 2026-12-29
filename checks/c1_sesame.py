"""C1: our Sesame, built from the published CAD, stands 10 s and walks with its own firmware sequence on modelled MG90S servos.
Also: mass against an independent sum, comparison with sesame-ml's MJCF, and the two recordings for the film.
`uv run python checks/c1_sesame.py [--no-write]`"""
import json, math, subprocess, sys, time; sys.path.insert(0, ".")
import numpy as np, mujoco
from pathlib import Path
from forge import mjcf
from forge.assembly import load
from forge.servo import MG90S, ServoBank
T0 = time.time(); B = Path("machines/sesame/build"); FACTS = json.loads(Path("machines/sesame/facts.json").read_text())
M = load("sesame"); G = M.gait; bad = []


def say(ok, text): bad.append(text) if not ok else None; print(("ok   " if ok else "FAIL ") + text, flush=True)


def firmware(g, t_end, walk=True, t_walk=0.5):
    """[(time, channel, degrees)]: every setServoAngle call of runWalkPose with its blocking waits (motorCurrentDelay, frameDelay)."""
    out, t, groups = [(0.0, n, d) for n, d in g["stand_deg"].items()], t_walk, list(g["start"]); k = 0
    while walk and t < t_end:
        if not groups: groups = list(g["loop"])
        for n, d in groups.pop(0): out.append((t, n, d)); t += g["servo_ms"] / 1000
        t += g["frame_ms"] / 1000
    return out


class Sim:
    """Our robot: MuJoCo body, ServoBank torque."""
    def __init__(s, params=None, mu=None, span=1.0):
        s.span = span                                      # real degrees per written degree, around stand (where the horns are fitted)
        if mu: M.meta["foot_mu"] = mu
        xml, s.meta = mjcf.build(M); s.m = mujoco.MjModel.from_xml_string(xml); s.d = mujoco.MjData(s.m); s.names = s.meta["joints"]
        s.qa = np.array([s.m.joint(n).qposadr[0] for n in s.names]); s.da = np.array([s.m.joint(n).dofadr[0] for n in s.names])
        s.centre = np.radians([j.centre_deg - 90 for j in M.joints])                 # servo mid-travel -> design pose
        s.bank = ServoBank(params or [MG90S] * 8, s.m.opt.timestep, v_source=M.supply["v_bus"], r_source=M.supply["r_source"])
        s.d.qpos[2] = s.meta["root_height"] + .0005; s.bank.reset(s.centre.copy())

    def run(s, events, t_end, push=None, fps=60):
        cmd = {n: M.gait["stand_deg"][n] for n in s.names}; ev = sorted(events, key=lambda e: e[0]); i = 0; rec = []; peak = 0; amps = 0; fr = 0
        root = s.m.body("body").id; s.sf = []
        for k in range(int(round(t_end / s.m.opt.timestep))):
            t = k * s.m.opt.timestep
            while i < len(ev) and ev[i][0] <= t + 1e-9: cmd[ev[i][1]] = ev[i][2]; i += 1
            st = M.gait["stand_deg"]; tgt = np.radians([st[n] + s.span * (cmd[n] - st[n]) - 90 for n in s.names])
            s.d.ctrl[:] = s.bank.torque(tgt, s.d.qpos[s.qa] + s.centre, s.d.qvel[s.da])
            s.m.dof_frictionloss[s.da] = s.bank.frictionloss
            s.d.xfrc_applied[root, :3] = push[2] if push and push[0] <= t < push[0] + push[1] else 0
            if t >= fr / fps - 1e-9: rec.append((t, s.d.qpos[:3].copy(), s.d.qpos[3:7].copy(), s.d.qpos[s.qa].copy())); fr += 1
            mujoco.mj_step(s.m, s.d); s.sf.append(s.bank.stall_fraction); amps = max(amps, s.bank.current.sum())
        s.amps = amps; s.sf = np.array(s.sf); s.t, s.p, s.r, s.q = (np.array(x) for x in zip(*rec))
        s.tilt = np.degrees(np.arccos(np.clip(1 - 2 * (s.r[:, 1] ** 2 + s.r[:, 2] ** 2), -1, 1)))
        s.yaw = np.degrees(np.unwrap(np.arctan2(2 * (s.r[:, 0] * s.r[:, 3] + s.r[:, 1] * s.r[:, 2]), 1 - 2 * (s.r[:, 2] ** 2 + s.r[:, 3] ** 2))))
        return s

    def save(s, f): np.savez(f, t=s.t, root_pos=s.p, root_quat=s.r, q=s.q, joints=np.array(s.names))


def reference(t_end, walk):
    """sesame-ml's own model with its own position actuators, same firmware timing."""
    A = Path("vendor/sesame-ml/src/sesame_ml/assets"); subprocess.run(["bash", "forge/vendor.sh"], check=True); S = Path("vendor/sesame-robot/hardware/printing/stl")
    a = {f.name: f.read_bytes() for d in (A / "meshes", S, S / "top-covers") for f in d.glob("*.stl")}
    m = mujoco.MjModel.from_xml_string((A / "mjcf/sesame.xml").read_text(), a); d = mujoco.MjData(m); m.opt.timestep = .002
    n = "R1 R2 L1 L2 R4 R3 L3 L4".split(); cmd = dict(G["stand_deg"]); ev = firmware(G, t_end, walk); i = 0
    for b in range(m.nbody):
        if m.body(b).name.startswith("obstacle"): m.geom_contype[m.body_geomadr[b]] = m.geom_conaffinity[m.body_geomadr[b]] = 0
    for k in range(int(t_end / .002)):
        while i < len(ev) and ev[i][0] <= k * .002 + 1e-9: cmd[ev[i][1]] = ev[i][2]; i += 1
        d.ctrl[:] = np.radians([cmd[x] for x in n]); mujoco.mj_step(m, d)
        if k == 250: x0 = d.body("base").xpos.copy()
    base = m.body("base").id; links = {m.body(b).name: m.body_mass[b] * 1000 for b in range(m.nbody) if m.body_rootid[b] == base}
    return dict(mass=sum(links.values()), links=links, z=d.body("base").xpos[2] * 1000, dx=(d.body("base").xpos - x0)[0], up=d.body("base").xmat[8])


# ---- mass
mine = M.total_mass(); ind = FACTS["mass_independent"]; tot = sum(v["g"] * v["qty"] for v in ind["items"].values())
say(abs(mine - tot) / tot < .05, f"mass {mine:.1f} g against {tot:.1f} g summed independently ({ind['how']}): {100 * (mine - tot) / tot:+.1f} %")
# ---- stand
s = Sim().run(firmware(G, 10, False), 10); drop = (s.p[60, 2] - s.p[-1, 2]) * 1000
say(s.tilt.max() < 5 and abs(drop) < 1 and np.linalg.norm(s.p[-1, :2] - s.p[60, :2]) < .003,
    f"stands 10 s: tilt at most {s.tilt.max():.2f} deg, sinks {drop:.2f} mm, base at {s.p[-1, 2] * 1000:.1f} mm, worst servo {100 * s.sf[2500:].max():.0f} % of stall (the feet stand almost under the knee shafts, so gear friction alone holds it)")
stand_z = s.p[-1, 2] * 1000
# ---- walk
T = 8.0; w = Sim().run(firmware(G, T), T); dx = w.p[-1] - w.p[30]; v = dx[0] / (T - .5)
say(dx[0] >= .3 and w.tilt.max() < 25, f"walks {dx[0]:.3f} m forward in {T - .5} s ({v * 1000:.0f} mm/s), {dx[1] * 1000:+.0f} mm sideways, turns {w.yaw[-1] - w.yaw[30]:+.0f} deg, tilt at most {w.tilt.max():.1f} deg")
rms = np.sqrt((w.sf[500:] ** 2).mean(0)); print(f"     servo effort rms {', '.join(f'{n} {100 * x:.0f}%' for n, x in zip(w.names, rms))}; peak draw {w.amps:.1f} A (published need: 3 A at 5 V)")
if "--no-write" not in sys.argv:
    k = w.t < 6.0 + 1e-9; w.t, w.p, w.r, w.q = w.t[k], w.p[k], w.r[k], w.q[k]; w.save(B / "walk.npz")
# ---- weak real servos and slippery floor
rng = np.random.default_rng(3); out = []
for mu in (.4, .8):
    for _ in range(2 if mu == .4 else 3):
        x = Sim([MG90S.sample(rng) for _ in range(8)], mu).run(firmware(G, 5), 5); out.append((mu, (x.p[-1] - x.p[30])[0] / 4.5 * 1000, x.tilt.max()))
print("     five robots with random real-world servos: " + ", ".join(f"mu {a}: {b:.0f} mm/s tilt {c:.0f}" for a, b, c in out)); M.meta["foot_mu"] = .8
say(all(c < 30 for *_, c in out), "none of them falls")
x = Sim(span=.884).run(firmware(G, T), T)
print(f"     if ESP32Servo really caps the pulse at 2500 us (moves 12 % smaller): {1000 * (x.p[-1] - x.p[30])[0] / (T - .5):.0f} mm/s, tilt at most {x.tilt.max():.1f} deg")
# ---- shove
h = Sim().run(firmware(G, 6, False), 6, push=(2.0, .12, (0, 1.5, 0)))
print(f"     shove 1.5 N sideways for 0.12 s: tilt {h.tilt.max():.1f} deg, moved {1000 * np.linalg.norm(h.p[-1, :2] - h.p[60, :2]):.0f} mm, upright at the end: {h.tilt[-1] < 5}")
if "--no-write" not in sys.argv: h.save(B / "shove.npz")
# ---- sesame-ml
rs, rw = reference(4, False), reference(T, True); lm = {k: round(x * 1000, 1) for k, x in w.meta["link_mass"].items()}
print(f"     sesame-ml: total {rs['mass']:.0f} g (its docs call it an estimate), body {rs['links']['base']:.0f}, hip {rs['links']['r1_link']:.0f}, foot {rs['links']['r3_link']:.0f}; stands at {rs['z']:.1f} mm; walks {1000 * rw['dx'] / (T - .5):.0f} mm/s, upright {rw['up'] > .9}")
print(f"     ours:      total {mine:.0f} g, body {lm['body']}, hip {lm['hip_R1']}, foot {lm['foot_R3']}; stands at {stand_z:.1f} mm; walks {v * 1000:.0f} mm/s")
say(abs(stand_z - rs["z"]) < 3, f"stand height within 3 mm of sesame-ml ({stand_z - rs['z']:+.1f} mm)")
print(f"{'PASS' if not bad else 'FAILED: ' + '; '.join(bad)}  ({time.time() - T0:.0f} s)"); sys.exit(bool(bad))
