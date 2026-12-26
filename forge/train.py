"""Teach a small position-servo quadruped to walk, on a Mac's processor.

    uv run python -m forge.train <machine> [--minutes N] [--ppo]      reads and writes machines/<machine>/build
    (a folder holding robot.xml and robot.json works too)
  or, for any MuJoCo model:
    uv run python forge/train.py tune  <model.xml> <meta.json> --out out/robot [--gaits trot,walk,crawl]
    uv run python forge/train.py ppo   <model.xml> <meta.json> --gait out/robot/gait.json --out out/robot
    uv run python forge/train.py eval  <model.xml> <meta.json> --policy out/robot/policy.json

meta: joints (names, in firmware order), neutral [rad], limits [[lo, hi]], feet (geom names),
stand_height [m]. Optional: base (body name), stall_torque [N m], no_load_speed [rad/s], v_nom [V],
stall_current [A], armature [kg m2], target_speed [m/s], assets (mesh folder). +x is forward, +y left.
Legs, and which joint swings and which lifts, are worked out from the model.

How it is made fast: each worker process owns some robots and runs whole episodes (tune, eval) or whole
32-step stretches with its own copy of the network (ppo), so the processes meet a few times a second and
not 500 times. Inside a worker mujoco.rollout moves all its robots one physics step per call, which lets
the servo model be plain numpy. Only numpy and mujoco are needed. Workers are spawned, so a script that
imports this must keep its own work under `if __name__ == "__main__":`.
"""
from __future__ import annotations

import os
for _v in ("VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"): os.environ.setdefault(_v, "1")   # one core per worker
import argparse, copy, hashlib, json, math, multiprocessing as mp, pickle, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from mujoco import rollout as mjroll

WORKERS = int(os.environ.get("FORGE_WORKERS", max(2, min(8, (os.cpu_count() or 6) // 3))))   # shared computers: a third of the threads (4 on the M2 Max, 7 on the laptop)
CTRL_DT = 0.02          # 50 Hz, one hobby-servo PWM frame
RESIDUAL = 0.30         # rad, the most the network may add to the gait
YAW_HOLD = 2.0          # 1/s, heading error -> requested turn rate, from the integrated gyro
OBS = "gravity(3) gyro*0.2(3) last_action(J) sin,cos phase(2) vx/v_ref wz*0.5".split()

# ---------------------------------------------------------------- gait
LEGS = ("FL", "FR", "RL", "RR")
PHASES = {"trot": (0, .5, .5, 0), "walk": (0, .5, .75, .25), "crawl": (0, .5, .75, .25),
          "bound": (0, 0, .5, .5)}
#          name          low   high  start  (rad unless said)
GAIT_SPACE = [("freq", .6, 3.5, 1.6),        # Hz
              ("duty", .5, .85, .6),
              ("sweep_f", .05, .75, .35), ("sweep_r", .05, .75, .35),
              ("lift_f", .1, 1.1, .5), ("lift_r", .1, 1.1, .5),
              ("swing_off_f", -.5, .5, 0), ("swing_off_r", -.5, .5, 0),
              ("lift_off_f", -.15, .6, .1), ("lift_off_r", -.15, .6, .1),
              ("lift_lead", -.15, .15, 0),   # cycles the lift runs ahead of the sweep
              ("press", -.3, .3, 0)]         # extra leg extension in mid stance
GP = [g[0] for g in GAIT_SPACE]
G_LO, G_HI, G_0 = (np.array([g[i] for g in GAIT_SPACE], float) for i in (1, 2, 3))
G_LO_BY = {"crawl": {"duty": .76}, "walk": {"duty": .6}}


def gait_targets(p, offs, phase, gain, legs, neutral):
    """p (n,12), offs (n,4), phase (n,), gain (n,4) -> joint targets (n,J). Mirrored in export_c."""
    c = {k: p[:, i:i + 1] for i, k in enumerate(GP)}
    fr = lambda k: np.concatenate([c[k + "_f"]] * 2 + [c[k + "_r"]] * 2, 1)
    duty = c["duty"]
    a = np.mod(phase[:, None] + offs, 1.0)
    st = a < duty
    sweep = np.where(st, 1 - 2 * a / duty, -np.cos(np.pi * (a - duty) / (1 - duty)))
    b = np.mod(a + c["lift_lead"], 1.0)
    sb = b < duty
    act = np.minimum(1.0, 4 * np.abs(gain).max(1, keepdims=True))     # feet stay down when told to stop
    lift = np.where(sb, -c["press"] * np.sin(np.pi * b / duty),
                    fr("lift") * np.sin(np.pi * (b - duty) / (1 - duty)))
    q = np.repeat(neutral[None], len(p), 0)
    q[:, legs["swing"]] += legs["swing_sign"] * (fr("sweep") * gain * sweep + fr("swing_off"))
    q[:, legs["lift"]] += legs["lift_sign"] * (lift * act + fr("lift_off"))
    return q


# ---------------------------------------------------------------- legs with three joints: the foot follows a path, the joints follow from it
#          name        low    high  start  (m unless said)
FOOT_SPACE = [("freq", 1.4, 3.6, 2.4),       # Hz
              ("duty", .5, .75, .58),
              ("lift", .010, .034, .020), ("height", -.016, .012, .002),        # how high a foot goes; how much longer than drawn the leg stands
              ("x_f", -.02, .02, 0), ("x_r", -.02, .02, 0), ("width", -.030, .010, -.012),
              ("reach", .6, 1.8, 1.1),       # stride asked for, as a share of what the speed needs
              ("pitch", -.01, .01, 0), ("sway", -.012, .012, 0), ("lead", -.12, .12, 0), ("press", -.004, .004, 0)]
STRIDE = .030                                # m, half a step at most
def space(meta):
    """Names, lowest, highest and first value of the numbers that make up this machine's gait."""
    s = FOOT_SPACE if meta.get("ik") else GAIT_SPACE; return [g[0] for g in s], *(np.array([g[i] for g in s], float) for i in (1, 2, 3))


def leg_ik(k, x, Y, H):
    """Foot at x forward of the hip, Y outward and H below the roll axis -> roll, thigh, knee, as joint angles from the design pose."""
    h = np.sqrt(np.maximum(Y * Y + H * H - k["d"] ** 2, 1e-6)); roll = np.arctan2(Y, H) - np.arctan2(k["d"], h)
    c = np.clip((x * x + h * h - k["l1"] ** 2 - k["l2"] ** 2) / (2 * k["l1"] * k["l2"]), -1, .9998); K = np.arccos(c)
    return roll, np.arctan2(x, h) - np.arctan2(k["l2"] * np.sin(K), k["l1"] + k["l2"] * c) + k["a"], K - k["a"] - k["b"]


def foot_targets(p, offs, phase, cmd, legs, neutral):
    """p (n,12), offs (n,4), phase (n,), cmd (n,2) m/s and rad/s -> joint targets (n,J). Mirrored in export_c and app/src/walk.js."""
    c = {g[0]: p[:, i:i + 1] for i, g in enumerate(FOOT_SPACE)}; k = legs["ik"]; fx, sy = np.array([1., 1, -1, -1]), np.array([1., -1, 1, -1]); duty = c["duty"]
    vx, vy = cmd[:, :1] - cmd[:, 1:] * sy * (k["hip_y"] + k["d"]), cmd[:, 1:] * fx * k["hip_x"]; act = np.minimum(1., np.sqrt(vx ** 2 + vy ** 2).max(1, keepdims=True) / .03)
    a = np.mod(phase[:, None] + offs, 1.); s = np.where(a < duty, 1 - 2 * a / duty, -np.cos(np.pi * (a - duty) / (1 - duty))); half = c["reach"] * duty / c["freq"] / 2
    b = np.mod(a + c["lead"], 1.); up = np.where(b < duty, -c["press"] * np.sin(np.pi * b / duty), c["lift"] * np.sin(np.pi * (b - duty) / (1 - duty))) * act
    x = np.where(fx > 0, c["x_f"], c["x_r"]) + s * np.clip(vx * half, -STRIDE, STRIDE)
    Y = k["d"] + c["width"] + sy * (s * np.clip(vy * half, -STRIDE, STRIDE) + act * c["sway"] * np.sin(2 * np.pi * phase)[:, None])
    H = k["l1"] * math.cos(k["a"]) + k["l2"] * math.cos(k["b"]) + c["height"] + fx * c["pitch"] - up
    q = np.repeat(neutral[None], len(p), 0)
    for j, v in zip(("roll", "swing", "lift"), leg_ik(k, x, Y, H)): q[:, legs[j]] += v
    return q


# ---------------------------------------------------------------- servo
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import servo as servo_mod
except ImportError:
    servo_mod = None


class StubServo:
    """Stiff position loop with a straight torque-speed line. Used if forge/servo.py is absent or meta.servo is "stub"."""
    def __init__(self, n, meta, rng, dt, k):
        self.J, self.k = len(meta["joints"]), k; self.stall = meta.get("stall_torque", .18); self.w0 = meta.get("no_load_speed", 10.5)
        self.vn, self.kp, self.i0 = meta.get("v_nom", 5.0), meta.get("kp", 5.0), meta.get("stall_current", .7); self.s = np.ones((n, self.J)); self.rng = rng
        self.armature, self.damping, self.friction = (np.full((n, self.J), v) for v in (meta.get("armature", 3e-4), .001, .01))

    def reset(self, ids, q, pick): self.s[ids] = 1 + self.k * (.7 + .4 * np.random.default_rng(pick).random((len(ids), self.J)) - 1)

    def torque(self, target, q, qd, v_bus):
        r = (np.asarray(v_bus) / self.vn).reshape(-1, 1); up, dn = np.clip(r - qd / self.w0, 0, r), np.clip(r + qd / self.w0, 0, r)
        t = np.clip(self.kp * (target - q), -self.stall * dn, self.stall * up) * self.s
        self.loss = 0 * t; self.stall_fraction = np.abs(t) / self.stall; self.current = self.stall_fraction * self.i0; return t


class BankServo:
    """forge/servo.py's ServoBank for many robots at once, each robot on its own supply.

    ServoBank sums the current of all its servos, so one bank is one robot. This runs the same equations with
    arrays (robots, joints); `python forge/train.py servo-parity` proves both give the same torque. Each robot
    is one of 256 drawn from ServoParams.sample(): 30% are built from counterfeits, whole robot at a time."""
    F = ("k R0 i_gain t_stall friction load_friction bearing_friction travel kp deadband zero_offset travel_gain r_wind_case r_case_air "
         "c_wind c_case idle half_play touch_at v_start delay_steps drive_steps").split()

    def __init__(self, n, meta, rng, dt, k, params=None):
        self.J = J = len(meta["joints"]); full = getattr(servo_mod, meta.get("servo", "MG90S")); nom = servo_mod.replace(full, stall_torque=full.stall_torque * meta.get("strength", 1.)); lib = params
        self.dt, self.r, self.k_rand = dt, meta.get("r_source", .15), k
        if lib is None:
            lib = [nom] * J
            for _ in range(255 if k else 0): c = float(rng.random() < .3); lib += [nom.sample(rng, clone_prob=c) for _ in range(J)]
        if meta.get("strength", 1.) < 1:      # a planted weak motor may be too weak for its own friction, and motor() then turns negative: leave it 20% over
            lib = [servo_mod.replace(p, stall_torque=max(p.stall_torque, 1.25 * (p.friction + p.damping * p.no_load_speed) - p.friction)) for p in lib]
        bank = servo_mod.ServoBank(lib, dt); self.frame = bank.frame_steps
        self.lib = {f: np.asarray(getattr(bank, f)).reshape(-1, J) for f in self.F}
        self.lib["armature"], self.lib["damping"] = (np.array([getattr(p, f) for p in lib]).reshape(-1, J) for f in ("armature", "damping"))
        self.lib["rated"] = np.full_like(self.lib["k"], servo_mod.ServoBank([full], dt).t_stall[0])          # load is judged against the datasheet stall, not the weak unit's own
        for f, a in self.lib.items(): setattr(self, f, np.repeat(a[:1], n, 0))
        self.centre = np.array(meta.get("servo_centre", np.mean(meta["limits"], 1)), float)
        z = lambda: np.zeros((n, J)); self.setpoint, self.pending, self.duty, self.play, self.heat = z(), z(), z(), z(), z()
        self.temperature, self.case_temperature, self.R = z() + 25, z() + 25, self.R0.copy(); self.s = np.zeros(n, int); self.latched = np.zeros(n, int); self.phase = np.zeros(n, int); self.frictionloss = z()

    def reset(self, ids, q, pick):
        """pick: one integer per robot, choosing its servos. Same pick, same servos."""
        L = len(self.lib["k"]); row = np.where((pick >> 8) % 1000 < 1000 * self.k_rand, pick % L, 0)
        for f, a in self.lib.items(): getattr(self, f)[ids] = a[row]
        self.setpoint[ids] = self.pending[ids] = q - self.centre
        for a in (self.duty, self.play, self.heat): a[ids] = 0
        self.temperature[ids] = self.case_temperature[ids] = 25; self.R[ids] = self.R0[ids]
        self.s[ids] = 0; self.latched[ids] = -10**6; self.phase[ids] = (pick >> 18) % self.frame if self.k_rand else 0
        self.frictionloss[ids] = self.friction[ids] + self.bearing_friction[ids]

    def torque(self, target, q, qd, v_bus):
        q = q - self.centre; s = self.s; new = (s + self.phase) % self.frame == 0
        if new.any():
            cmd = np.clip(target - self.centre, -self.travel, self.travel) * self.travel_gain + self.zero_offset
            self.pending = np.where(new[:, None], cmd, self.pending); self.latched = np.where(new, s, self.latched)
        self.setpoint = np.where(self.delay_steps == (s - self.latched)[:, None], self.pending, self.setpoint)
        e = self.setpoint - q; e = e - np.minimum(np.maximum(e, -self.deadband), self.deadband)
        d = self.duty = np.where(s[:, None] % self.drive_steps == 0, np.minimum(np.maximum(self.kp * e, -1.), 1.), self.duty); self.s = s + 1
        emf = self.k * qd; g = d * self.i_gain / self.R; vs = np.asarray(v_bus, float).reshape(-1, 1)
        v = (vs + self.r * ((g * emf).sum(1, keepdims=True) - self.idle.sum(1, keepdims=True))) / (1 + self.r * (g * d).sum(1, keepdims=True))
        self.v = v = np.minimum(np.maximum(v, 0), vs); va = d * v; im = (va - emf) / self.R; tm = self.k * im
        free = va - np.minimum(np.maximum(va, -self.v_start), self.v_start); h = self.half_play
        self.play = np.minimum(np.maximum(self.play + (free / self.k - qd) * self.dt, -h), h); side = np.trunc(self.play / self.touch_at)
        f = self.friction + self.load_friction * np.abs(tm); t = tm * side; lo, hi = np.maximum(t - f, 0), np.maximum(t + f, 0)
        self.frictionloss = np.abs(side) * (hi - lo) * .5 + self.bearing_friction
        self.heat += im * im; hot = self.s % 10 == 0
        if hot.any():
            H = 10 * self.dt; m = hot[:, None]; w = self.heat / 10 * self.R * self.i_gain
            a = (self.temperature - self.case_temperature) / self.r_wind_case; b = (self.case_temperature - 25) / self.r_case_air
            self.temperature += m * H * (w - a) / self.c_wind; self.case_temperature += m * H * (a - b) / self.c_case
            self.heat = np.where(m, 0, self.heat); self.R = self.R0 * (1 + servo_mod.ALPHA_CU * (self.temperature - servo_mod.T_REF))
        self.loss = im * im * self.R * self.i_gain
        self.stall_fraction = np.abs(tm) / self.rated; self.current = np.maximum(d * im * self.i_gain, 0) + self.idle
        return side * (hi + lo) * .5


def servo_parity(steps=600):
    """Largest torque difference between BankServo and forge/servo.py, for one random robot."""
    rng = np.random.default_rng(3); ps = [servo_mod.MG90S.sample(rng) for _ in range(8)]; meta = dict(joints=list(range(8)), limits=[[0, 3.2]] * 8, servo_centre=[0] * 8)
    A, B = servo_mod.ServoBank(ps, .002), BankServo(1, meta, rng, .002, 1., params=ps); B.reset(np.array([0]), np.zeros((1, 8)), np.array([0])); q, qd, worst = np.zeros(8), np.zeros(8), 0.
    for i in range(steps):
        tg = .6 * np.sin(i // 10 * .2 + np.arange(8)); a, b = A.torque(tg, q, qd, 4.9), B.torque(tg[None], q[None], qd[None], np.array([4.9]))[0]
        worst = max(worst, np.abs(a - b).max(), np.abs(A.frictionloss - B.frictionloss).max()); qd = qd + (a - .004 * qd) / 5e-4 * .002; q = q + qd * .002
    return worst


def default_servo(n, meta, rng, dt, k):
    return (StubServo if servo_mod is None or meta.get("servo") == "stub" else BankServo)(n, meta, rng, dt, k)


# ---------------------------------------------------------------- environment
DR = dict(friction=(.4, 1.1), mass=(.85, 1.15), payload=(-.05, .15), com=.005, 
          delay=(0., .02), tilt_deg=4., push_dv=.12, push_every=(1.5, 4.), v_bus=(4.7, 5.2), horn=.035, imu_tilt=.03, gyro_noise=.05, grav_noise=.02, gyro_bias=.02)


def _walk_model(path, meta):
    """The robot and the floor only: no props, no meshes, no actuators; touch and foot-speed sensors added."""
    path = Path(path); assets = {}
    folder = Path(meta["assets"]) if meta.get("assets") else path.parent
    if meta.get("assets"):
        assets = {f.name: f.read_bytes() for f in folder.iterdir() if f.suffix.lower() in (".stl", ".obj")}
    spec = mujoco.MjSpec.from_string(path.read_text(), assets=assets) if assets else mujoco.MjSpec.from_file(str(path))
    base = spec.body(meta["base"]) if meta.get("base") else next(b for b in spec.worldbody.bodies if any(
        j.type == mujoco.mjtJoint.mjJNT_FREE for j in b.joints))
    for b in list(spec.worldbody.bodies):
        if b.name != base.name: spec.delete(b)
    for a in list(spec.actuators): spec.delete(a)
    for s in list(spec.sensors): spec.delete(s)
    for k in list(spec.keys): spec.delete(k)
    m0 = spec.compile()
    # visual geoms cost nothing in contact but slow the copies and kinematics; drop them once mass is fixed
    for b in spec.bodies:
        if b.name in ("world", ""): continue
        i = m0.body(b.name).id
        b.mass, b.ipos, b.iquat, b.inertia = m0.body_mass[i], m0.body_ipos[i], m0.body_iquat[i], m0.body_inertia[i]
        b.fullinertia = [np.nan] + [0] * 5; b.explicitinertial = True
        for g in list(b.geoms):
            if g.contype == 0 and g.conaffinity == 0 and m0.geom(g.name).id >= 0 if g.name else g.contype == 0:
                spec.delete(g)
    S = mujoco.mjtSensor; O = mujoco.mjtObj
    foot_bodies = set()
    for f in meta["feet"]:
        g = spec.geom(f); foot_bodies.add(g.parent.name); gid = m0.geom(f).id
        g.parent.add_site(name=f + "_t", pos=m0.geom_pos[gid], size=[.5] * 3)      # any contact of the foot link: a CAD hull can reach the floor beside the foot sphere
        spec.add_sensor(name=f + "_touch", type=S.mjSENS_TOUCH, objtype=O.mjOBJ_SITE, objname=f + "_t")
        spec.add_sensor(name=f + "_vel", type=S.mjSENS_FRAMELINVEL, objtype=O.mjOBJ_SITE, objname=f + "_t")
        spec.add_sensor(name=f + "_pos", type=S.mjSENS_FRAMEPOS, objtype=O.mjOBJ_SITE, objname=f + "_t")
    for b in spec.bodies:
        if b.name and b.name != "world" and b.name not in foot_bodies:
            b.add_site(name=b.name + "_t", size=[.5] * 3)
            spec.add_sensor(name=b.name + "_touch", type=S.mjSENS_TOUCH, objtype=O.mjOBJ_SITE, objname=b.name + "_t")
    if meta.get("timestep"): spec.option.timestep = meta["timestep"]; spec.option.tolerance = 1e-5      # learning only: a third faster, same walk to 0.1 mm
    for k, (link, pts, share) in enumerate(meta.get("contacts") or ()):           # the foot as built (forge/feet.py) instead of the ball
        ball = spec.geom(meta["feet"][0]); spec.add_mesh(name=f"real{k}", uservert=np.ravel(pts).tolist())
        spec.body(link).add_geom(name=f"real{k}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"real{k}", contype=ball.contype, conaffinity=ball.conaffinity, condim=4, friction=ball.friction, solref=ball.solref, solimp=ball.solimp, mass=0)
    if meta.get("contacts"):
        for f in meta["feet"]: g = spec.geom(f); g.contype = g.conaffinity = 0      # the ball stays as a marker only
    if meta.get("step"):                                                          # a board lying across the way, 0.3 to 0.7 m ahead: one step up, one step down
        fl = next(g for g in spec.worldbody.geoms if g.type == mujoco.mjtGeom.mjGEOM_PLANE)
        spec.worldbody.add_geom(name="board", type=mujoco.mjtGeom.mjGEOM_BOX, size=[.2, 3, meta["step"] / 2], pos=[.5, 0, meta["step"] / 2], contype=fl.contype, conaffinity=fl.conaffinity,
                                condim=fl.condim, friction=fl.friction, solref=fl.solref, solimp=fl.solimp)
    return spec.compile(), base.name


def _find_legs(m, meta, base):
    """Order the feet FL FR RL RR and, per leg, find the joint that swings, the one that lifts, and the signs."""
    d = mujoco.MjData(m); J = [m.joint(j) for j in meta["joints"]]; bq = m.joint(m.body_jntadr[m.body(base).id]).qposadr[0]
    neutral = np.array(meta["neutral"], float); lim = np.array(meta["limits"], float)
    def foot(q, f):
        mujoco.mj_resetData(m, d)
        for j, v in zip(J, q): d.qpos[j.qposadr[0]] = v
        d.qpos[bq:bq + 7] = [0, 0, meta["stand_height"], 1, 0, 0, 0]
        mujoco.mj_kinematics(m, d); return d.geom(f).xpos.copy()
    out = {}
    for f in meta["feet"]:
        p0 = foot(neutral, f); chain = []; b = m.geom(f).bodyid[0]
        while b and m.body(b).name != base:
            chain += [k for k, j in enumerate(J) if m.jnt_bodyid[j.id] == b]; b = m.body_parentid[b]
        def move(k, dq):
            q = neutral.copy(); q[k] = np.clip(q[k] + dq, *lim[k]); return foot(q, f) - p0
        lift = chain[0]                                   # the joint nearest the foot
        swing = max(chain[1:], key=lambda k: abs(move(k, .1)[0]) + abs(move(k, -.1)[0]))
        out[("F" if p0[0] > 0 else "R") + ("L" if p0[1] > 0 else "R")] = dict(
            swing=swing, lift=lift, foot=f, swing_sign=1. if move(swing, .15)[0] - move(swing, -.15)[0] > 0 else -1.,
            lever=(move(swing, .15)[0] - move(swing, -.15)[0]) / .3, lift_sign=1. if move(lift, .6)[2] > move(lift, -.6)[2] else -1., pos=p0)
        if len(chain) == 3: out[("F" if p0[0] > 0 else "R") + ("L" if p0[1] > 0 else "R")]["roll"] = chain[2]
    assert set(out) == set(LEGS), f"feet are not in four corners: {out}"
    L = [out[k] for k in LEGS]
    return dict(**(dict(ik=meta["ik"], roll=np.array([l["roll"] for l in L])) if meta.get("ik") else {}),swing=np.array([l["swing"] for l in L]), lift=np.array([l["lift"] for l in L]),
                swing_sign=np.array([l["swing_sign"] for l in L]), lift_sign=np.array([l["lift_sign"] for l in L]),
                lever=float(np.mean([abs(l["lever"]) for l in L])), half_track=float(np.mean([abs(l["pos"][1]) for l in L])))


class WalkEnvBatch:
    """n robots, each its own randomised MjModel, stepped together at 50 Hz.

    step(action) takes residuals in [-1, 1] (n,J) and returns obs, reward, fell, info.
    Falls are not reset for you: call reset(mask). servo(n, meta, rng, dt, randomize) builds the actuator model:
    torque(target_cmd, q, qd, v_bus) -> (n,J), reset(ids, q, pick), and arrays (n,J) stall_fraction and current;
    frictionloss, armature and damping are copied into MuJoCo when it has them. Runs on the calling thread unless nthread > 0.
    """
    def __init__(self, model_xml_path, meta, n, seed=0, servo=None, randomize=1.0, gait=None, gait_type="trot",
                 v_ref=.15, nthread=0, dr_groups=None, dr=None):
        self.meta, self.n, self.k = meta, n, randomize
        self.dr = {**DR, **meta.get("dr", {}), **(dr or {})}; self.groups = dr_groups or n
        self.rng = np.random.default_rng(seed)
        self.m, self.base = _walk_model(model_xml_path, meta); m = self.m
        self.legs = _find_legs(m, meta, self.base)
        self.J = len(meta["joints"]); self.neutral = np.array(meta["neutral"], float); self.lim = np.array(meta["limits"], float)
        self.leg = np.zeros(self.J); self.leg[np.r_[self.legs['swing'], self.legs['lift'], self.legs.get('roll', [])].astype(int)] = 1.
        self.qa = np.array([m.joint(j).qposadr[0] for j in meta["joints"]]); self.va = np.array([m.joint(j).dofadr[0] for j in meta["joints"]])
        root = m.joint(m.body_jntadr[m.body(self.base).id]); self.rq, self.rv = root.qposadr[0], root.dofadr[0]
        self.models = [copy.copy(m) for _ in range(n)]; self.fl = [x.dof_frictionloss for x in self.models]
        self.pool = mjroll.Rollout(nthread=nthread); self.datas = [mujoco.MjData(m) for _ in range(max(1, nthread))]
        self.spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
        self.ns = mujoco.mj_stateSize(m, self.spec); assert self.ns == 1 + m.nq + m.nv, "model keeps extra state"
        self.sub = round(CTRL_DT / m.opt.timestep); self.dt = CTRL_DT
        self.state = np.zeros((n, 1, self.ns)); self.sens = np.zeros((n, 1, m.nsensordata)); self.frc = np.zeros((n, 1, m.nv))
        self.qp = self.state[:, 0, 1:1 + m.nq]; self.qv = self.state[:, 0, 1 + m.nq:]          # live views
        adr = lambda s: m.sensor(s).adr[0]
        self.s_touch = np.array([adr(f + "_touch") for f in meta["feet"]]); self.s_vel = np.array([adr(f + "_vel") for f in meta["feet"]])[:, None] + np.arange(2)
        self.s_pos = np.array([adr(f + "_pos") + 2 for f in meta["feet"]]); self.foot_r = np.array([m.geom(f).size[0] for f in meta["feet"]])
        self.com = m.body_ipos[m.body(self.base).id].copy(); self.h0 = meta["stand_height"] + float(self.com[2])      # height of the body's centre of mass: a CAD origin may lie on the floor
        self.clear = meta.get("clearance") or float(np.clip(.2 * self.h0, .006, .015))        # m, how high a foot must get to count as a step
        self.s_body = np.array([m.sensor_adr[i] for i in range(m.nsensor) if m.sensor(i).name.endswith("_touch") and m.sensor(i).name[:-6] not in meta["feet"]])
        self.mass = float(m.body_mass.sum())
        self.grip = None                                                       # each surface's friction as a share of rubber's; None: everything grips alike
        if meta.get("contacts"):
            self.grip = np.full(m.ngeom, .3 / .8); self.grip[m.geom_type == mujoco.mjtGeom.mjGEOM_PLANE] = 1e-3      # the larger of the two counts, so the floor steps back
            for k, c in enumerate(meta["contacts"]): self.grip[m.geom(f"real{k}").id] = c[2]
        self.servo = (servo or default_servo)(n, meta, np.random.default_rng(seed + 991), m.opt.timestep, randomize)
        self.set_gait(gait if gait is not None else space(meta)[3], gait_type, v_ref)
        z = lambda *s: np.zeros((n, *s))
        self.fric, self.delay, self.g, self.vb = z(), z(), z(3), z()
        self.horn, self.imu, self.bias = z(self.J), z(3), z(3)
        self.hist = np.zeros((4, n, self.J)); self.last = z(self.J); self.phase, self.cmd = z(), z(2)
        self.vema, self.head, self.push, self.push_t, self.t = z(2), z(), z(2), z(), z()
        self.obs_dim = 10 + self.J; self.priv_dim = self.obs_dim + 3 + 4 + 1 + 5
        self.x0, self.heading_hold, self.rec = z(2), False, None
        self.reset(np.ones(n, bool))

    def close(self): self.pool.close()

    def set_gait(self, p, gait_type="trot", v_ref=None):
        self.gp = np.broadcast_to(np.asarray(p, float), (self.n, len(space(self.meta)[0]))).copy(); self.gait_type = gait_type
        self.offs = np.broadcast_to(np.array(PHASES[gait_type], float), (self.n, 4))
        if v_ref: self.v_ref = v_ref

    def reset(self, mask):
        ids = np.flatnonzero(mask)
        if not len(ids): return
        r, D, G = self.rng, self.dr, self.groups; q = len(ids)
        # dr_groups < n gives robots i and i+groups the same draw, so gaits are compared on equal terms
        def u(lo, hi, *s, mid=None):                                   # k < 1 shrinks each range towards the nominal robot
            x = r.uniform(size=(G, *s))[ids % G] if G < self.n else r.uniform(size=(q, *s))
            c = mid if mid is not None else 1. if lo > 0 or hi < 0 else 0.
            return c + self.k * (lo + (hi - lo) * x - c) if self.k < 1 else lo + (hi - lo) * x
        u2 = lambda lo, hi: r.uniform(lo, hi, G)[ids % G] if G < self.n else r.uniform(lo, hi, q)
        pick = r.integers(0, 2**40, G)[ids % G] if G < self.n else r.integers(0, 2**40, q)
        self.fric[ids] = fr = u(*D["friction"], mid=.9) if self.k else .9
        self.delay[ids] = u(*D["delay"])
        self.vb[ids] = u(*D["v_bus"], mid=self.meta.get("v_nom", 5.)) if self.k else self.meta.get("v_nom", 5.)
        tilt, az = u(*np.radians(D["tilt_deg"] if isinstance(D["tilt_deg"], tuple) else (0, D["tilt_deg"]))), r.uniform(0, 2 * np.pi, G)[ids % G] if G < self.n else r.uniform(0, 2 * np.pi, q)
        self.g[ids] = np.stack([np.sin(tilt) * np.cos(az), np.sin(tilt) * np.sin(az), -np.cos(tilt)], 1)
        mass, pay, com = u(*D["mass"], self.m.nbody), u(*D["payload"]), u(-D["com"], D["com"], 3)
        self.horn[ids] = u(-D["horn"], D["horn"], self.J); self.imu[ids] = u(-D["imu_tilt"], D["imu_tilt"], 3)
        self.bias[ids] = u(-D["gyro_bias"], D["gyro_bias"], 3)
        b, fr = self.m.body(self.base).id, np.broadcast_to(fr, q)
        for a, i in enumerate(ids):
            m = self.models[i]
            # MuJoCo takes the LARGER friction of the two touching geoms, so both sides must change
            m.geom_friction[:, 0] = fr[a] * (1 if self.grip is None else self.grip); m.opt.gravity[:] = 9.81 * self.g[i]
            m.body_mass[:] = self.m.body_mass * mass[a]; m.body_mass[b] += pay[a] * self.mass
            m.body_inertia[:] = self.m.body_inertia * mass[a][:, None]; m.body_ipos[b] = self.m.body_ipos[b] + com[a]
        s = self.state[ids, 0]; s[:] = 0; nq = self.m.nq
        s[:, 1 + self.rq:8 + self.rq] = [0, 0, self.meta["stand_height"] + .002, 1, 0, 0, 0]
        start = foot_targets(self.gp[ids], self.offs[ids], np.zeros(q), np.zeros((q, 2)), self.legs, self.neutral) if "ik" in self.legs else gait_targets(self.gp[ids], self.offs[ids], np.zeros(q), np.zeros((q, 4)), self.legs, self.neutral)
        s[:, 1 + self.qa] = np.clip(start, *self.lim.T); self.state[ids, 0] = s
        self.hist[:, ids] = s[:, 1 + self.qa]
        for x in (self.last, self.vema, self.head, self.push, self.t, self.x0): x[ids] = 0
        self.phase[ids] = 0; self.push_t[ids] = u2(*D["push_every"])
        self.sens[ids] = 0
        self.servo.reset(ids, s[:, 1 + self.qa], pick)
        for i in ids:
            for f, a in (("armature", "dof_armature"), ("damping", "dof_damping"), ("friction", "dof_frictionloss")):
                if hasattr(self.servo, f): getattr(self.models[i], a)[self.va] = getattr(self.servo, f)[i]
            mujoco.mj_setConst(self.models[i], self.datas[0])

    def gains(self):
        """Per-leg stride scale from the request; left legs shorten to turn left."""
        side = np.array([1., -1., 1., -1.])
        return np.clip(self.cmd[:, :1] / self.v_ref - side * self.cmd[:, 1:] * self.legs["half_track"] / self.v_ref, -1.4, 1.4)

    def step(self, action=None):
        a = np.zeros((self.n, self.J)) if action is None else np.clip(action, -1, 1) * self.leg
        tgt = (foot_targets(self.gp, self.offs, self.phase, self.cmd, self.legs, self.neutral) if "ik" in self.legs else gait_targets(self.gp, self.offs, self.phase, self.gains(), self.legs, self.neutral)) + RESIDUAL * a
        return self.apply(np.clip(tgt, *self.lim.T), a)

    def apply(self, tgt, a=None):
        n, dt = self.n, self.m.opt.timestep
        a = np.zeros((n, self.J)) if a is None else a
        self.hist = np.roll(self.hist, 1, 0); self.hist[0] = tgt
        hot = self.push_t < .1
        G = self.groups; tile = np.arange(n) % G; dv = self.rng.normal(size=(G, 2))[tile] * self.dr["push_dv"] * self.k
        fresh = hot & (self.push[:, 0] == 0); self.push[fresh] = (self.mass * dv / .1)[fresh]; self.push[~hot] = 0
        self.frc[:, 0, self.rv:self.rv + 2] = self.push
        self.push_t -= self.dt; again = self.push_t < 0; self.push_t[again] = self.rng.uniform(*self.dr["push_every"], G)[tile][again]
        frac = np.zeros((n, self.J)); loss = np.zeros((n, self.J)); power = np.zeros(n); pos0 = self.qp[:, self.rq:self.rq + 2].copy(); slip = np.zeros(n); row = np.arange(n)
        d = np.rint(self.delay / dt).astype(int)
        for s in range(self.sub):
            late = np.clip(-((s - d) // self.sub), 0, 3)
            q, qd = self.qp[:, self.qa], self.qv[:, self.va]
            self.frc[:, 0, self.va] = self.servo.torque(self.hist[late, row] + self.horn, q, qd, self.vb)
            frac += self.servo.stall_fraction; loss += self.servo.loss; power += self.servo.current.sum(1) * self.vb
            if hasattr(self.servo, "frictionloss"):
                for m_fl, x in zip(self.fl, self.servo.frictionloss): m_fl[self.va] = x
            self.pool.rollout(self.models, self.datas, self.state, self.frc, control_spec=mujoco.mjtState.mjSTATE_QFRC_APPLIED,
                              skip_checks=True, nstep=1, state=self.state, sensordata=self.sens)
            if self.rec is not None: self.rec.append((self.state[0, 0, 0], self.qp[0].copy()))
        frac_j = frac / self.sub; frac = frac.mean(1)
        touch = self.sens[:, 0, self.s_touch] > .02; fv = np.linalg.norm(self.sens[:, 0, self.s_vel], axis=2)
        belly = (self.sens[:, 0, self.s_body] > .02).any(1); slip = (fv * touch).sum(1)
        qt = self.qp[:, self.rq + 3:self.rq + 7]; w, x, y, z = qt.T
        R = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
                      2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(n, 3, 3)
        yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0]); vw = self.qv[:, self.rv:self.rv + 2]; c, sn = np.cos(yaw), np.sin(yaw)
        vb = np.stack([c * vw[:, 0] + sn * vw[:, 1], -sn * vw[:, 0] + c * vw[:, 1]], 1)
        self.vema += .1 * (vb - self.vema)
        om = self.qv[:, self.rv + 3:self.rv + 6]; h = self.qp[:, self.rq + 2] + R[:, 2] @ self.com
        gyro = om + self.bias * bool(self.k) + self.rng.normal(size=(n, 3)) * self.dr["gyro_noise"] * self.k
        grav = np.einsum("nij,ni->nj", R, self.g) + np.cross(self.imu, self.g) + self.rng.normal(size=(n, 3)) * self.dr["grav_noise"] * self.k
        self.head += gyro[:, 2] * self.dt; self.t += self.dt
        if self.heading_hold: self.cmd[:, 1] = np.clip(-YAW_HOLD * self.head, -1, 1)      # here, so the network sees the request it will get, as in C
        self.phase = np.mod(self.phase + self.gp[:, 0] * self.dt, 1.)
        bad = ~np.isfinite(self.state).all((1, 2)); fell = bad | (R[:, 2, 2] < .5) | (h < .35 * self.h0)
        # reward: follow the request, stay level and quiet, do not skate, do not cook the servos
        ev = (self.vema[:, 0] - self.cmd[:, 0]) / (.3 * self.v_ref + .01)
        rew = (1.5 * np.exp(-ev ** 2) + .5 * np.exp(-((om[:, 2] - self.cmd[:, 1]) / 1.) ** 2) - .3 * np.minimum(np.abs(self.vema[:, 1]) / self.v_ref, 2)
               - 2. * (1 - R[:, 2, 2]) - .01 * (om[:, :2] ** 2).sum(1).clip(0, 50) - .15 * np.minimum(slip / self.v_ref, 6)
               - .5 * (frac / self.sub) - .05 * ((a - self.last) ** 2).sum(1) - .02 * (a ** 2).sum(1) - .5 * belly - 20. * fell)
        if "ik" in self.legs: rew = rew - 1.5 * np.maximum(frac_j.max(1) - .3, 0)
        rew = np.where(np.isfinite(rew), rew, -20.)
        self.last = a.copy()
        self.obs = np.concatenate([grav, gyro * .2, self.last, np.sin(2 * np.pi * self.phase)[:, None], np.cos(2 * np.pi * self.phase)[:, None],
                                   self.cmd[:, :1] / self.v_ref, self.cmd[:, 1:] * .5], 1)
        self.priv = np.concatenate([self.obs, vb / self.v_ref, (h / self.h0)[:, None], touch, belly[:, None], self.fric[:, None],
                                    self.servo_strength(), self.delay[:, None] * 25, self.g[:, :2] * 10], 1)
        for o in (self.obs, self.priv): np.nan_to_num(o, copy=False, posinf=0, neginf=0); np.clip(o, -10, 10, out=o)
        return self.obs, rew, fell, dict(frac=frac / self.sub, power=power / self.sub, slip=slip, belly=belly, touch=touch, foot_h=self.sens[:, 0, self.s_pos] - self.foot_r, frac_j=frac_j, loss_j=loss / self.sub, yaw=yaw,
                                         ds=np.linalg.norm(self.qp[:, self.rq:self.rq + 2] - pos0, axis=1), lean=np.stack([R[:, 0, 2], R[:, 1, 2], h], 1))

    def servo_strength(self):
        s = self.servo; return (s.t_stall / s.rated if hasattr(s, "rated") else s.s).mean(1, keepdims=True)

    def observe(self):
        """Observation without moving time: used right after reset."""
        ph = 2 * np.pi * self.phase; n = self.n
        o = np.concatenate([self.g, np.zeros((n, 3)), self.last, np.sin(ph)[:, None], np.cos(ph)[:, None], self.cmd[:, :1] / self.v_ref, self.cmd[:, 1:] * .5], 1)
        p = np.concatenate([o, np.zeros((n, 2)), np.ones((n, 1)), np.ones((n, 4)), np.zeros((n, 1)), self.fric[:, None], self.servo_strength(),
                            self.delay[:, None] * 25, self.g[:, :2] * 10], 1)
        return o, p


# ---------------------------------------------------------------- controller = gait + optional network
class Controller:
    """What ships: a gait, and optionally a small tanh network that adds to it."""
    def __init__(self, xml, meta, gait, gait_type, v_ref, net=None, mean=None, std=None, heading_hold=True):
        self.xml, self.meta, self.gait, self.gait_type, self.v_ref = str(xml), meta, np.asarray(gait, float), gait_type, float(v_ref)
        self.net, self.mean, self.std, self.heading_hold = net, mean, std, heading_hold

    def act(self, obs):
        if self.net is None: return None
        x = (obs - self.mean) / self.std
        for i, (W, b) in enumerate(self.net):
            x = x @ W + b
            if i < len(self.net) - 1: x = np.tanh(x)
        return np.clip(x, -1, 1)

    def save(self, path):
        r = lambda a: np.round(np.asarray(a, float), 7).tolist()
        d = dict(format="robot-forge/walk-1", joints=self.meta["joints"], neutral=self.meta["neutral"], limits=self.meta["limits"], gait_type=self.gait_type,
                 gait=dict(zip(space(self.meta)[0], r(self.gait))), **({"ik": self.meta["ik"]} if self.meta.get("ik") else {}), leg_phase=PHASES[self.gait_type], v_ref=self.v_ref, ctrl_hz=1 / CTRL_DT, residual_rad=RESIDUAL,
                 yaw_hold=YAW_HOLD if self.heading_hold else 0, obs=OBS, model=os.path.relpath(self.xml, Path(path).parent), meta={k: v for k, v in self.meta.items() if k != "contacts"})
        if self.net: d.update(obs_mean=r(self.mean), obs_std=r(self.std), layers=[dict(W=r(W.T), b=r(b)) for W, b in self.net], activation="tanh, last layer clipped to [-1,1]")
        Path(path).parent.mkdir(parents=True, exist_ok=True); Path(path).write_text(json.dumps(d)); return path

    @classmethod
    def load(cls, path, xml=None, meta=None):
        d = json.loads(Path(path).read_text())
        net = [(np.array(l["W"]).T, np.array(l["b"])) for l in d["layers"]] if "layers" in d else None
        return cls(xml or Path(path).parent / d["model"], meta or d["meta"], [d["gait"][k] for k in space(meta or d["meta"])[0]], d["gait_type"], d["v_ref"], net,
                   np.array(d["obs_mean"]) if net else None, np.array(d["obs_std"]) if net else None, bool(d["yaw_hold"]))


def export_c(ctrl, path):
    """One self-contained header: same gait, same network, float32. Call walk_step() at 50 Hz."""
    m, _b = _walk_model(ctrl.xml, ctrl.meta); L = _find_legs(m, ctrl.meta, _b); J = len(ctrl.meta["joints"]); leg = np.zeros(J); leg[np.r_[L['swing'], L['lift'], L.get('roll', [])].astype(int)] = 1
    f = lambda a: "{" + ",".join(f"{float(v):.7e}f" for v in np.ravel(a)) + "}"
    i = lambda a: "{" + ",".join(str(int(v)) for v in a) + "}"
    g = dict(zip(space(ctrl.meta)[0], ctrl.gait)); net = ctrl.net or []; sizes = [net[0][0].shape[0]] + [W.shape[1] for W, _ in net] if net else [10 + J]
    s = f"""/* Generated by robot-forge forge/train.py. Joints: {' '.join(ctrl.meta['joints'])}. Angles in rad. */
#pragma once
#include <math.h>
#define WALK_J {J}
#define WALK_OBS {10 + J}
#define WALK_HZ {1 / CTRL_DT:.0f}
#define WALK_VREF {ctrl.v_ref:.6f}f
static const float wk_neutral[WALK_J]={f(ctrl.meta['neutral'])},wk_lo[WALK_J]={f(np.array(ctrl.meta['limits'])[:, 0])},wk_hi[WALK_J]={f(np.array(ctrl.meta['limits'])[:, 1])};
static const float wk_phase[4]={f(PHASES[ctrl.gait_type])},wk_ss[4]={f(L['swing_sign'])},wk_ls[4]={f(L['lift_sign'])};
static const float wk_leg[WALK_J]={f(leg)};
static const int wk_swing[4]={i(L['swing'])},wk_lift[4]={i(L['lift'])};
typedef struct {{ float phase, heading, last[WALK_J]; }} walk_state;
"""
    if "ik" not in L: s += f"static const float wk_sweep[2]={f([g['sweep_f'], g['sweep_r']])},wk_lifta[2]={f([g['lift_f'], g['lift_r']])},wk_so[2]={f([g['swing_off_f'], g['swing_off_r']])},wk_lo_[2]={f([g['lift_off_f'], g['lift_off_r']])};\n"
    if net:
        s += f"static const float wk_mean[WALK_OBS]={f(ctrl.mean)},wk_std[WALK_OBS]={f(ctrl.std)};\n"
        for k, (W, b) in enumerate(net): s += f"static const float wk_W{k}[{W.shape[1]}][{W.shape[0]}]={{{','.join(f(r) for r in W.T)}}},wk_b{k}[{W.shape[1]}]={f(b)};\n"
    s += """/* grav: unit gravity in the body frame (0,0,-1 when level); gyro: rad/s; vx: m/s; heading hold: pass wz=NAN */
static void walk_step(walk_state*s,const float grav[3],const float gyro[3],float vx,float wz,float target[WALK_J]){
  s->heading+=gyro[2]/WALK_HZ;
  if(isnan(wz)){wz=-YAWHOLDf*s->heading;wz=wz>1?1:wz<-1?-1:wz;}
""".replace("YAWHOLD", str(YAW_HOLD))
    if net:
        s += """  float a[WALK_J],x[WALK_OBS];
  for(int i=0;i<3;i++){x[i]=grav[i];x[3+i]=gyro[i]*0.2f;}
  for(int i=0;i<WALK_J;i++)x[6+i]=s->last[i];
  x[6+WALK_J]=sinf(6.2831853f*s->phase);x[7+WALK_J]=cosf(6.2831853f*s->phase);x[8+WALK_J]=vx/WALK_VREF;x[9+WALK_J]=wz*0.5f;
  for(int i=0;i<WALK_OBS;i++){x[i]=x[i]>10?10:x[i]<-10?-10:x[i];x[i]=(x[i]-wk_mean[i])/wk_std[i];}
"""
        prev = "x"
        for k in range(len(net)):
            o = "a" if k == len(net) - 1 else f"h{k}"
            if o != "a": s += f"  float {o}[{sizes[k + 1]}];\n"
            end = "(v>1?1:v<-1?-1:v)*wk_leg[i]" if o == "a" else "tanhf(v)"
            s += f"  for(int i=0;i<{sizes[k + 1]};i++){{float v=wk_b{k}[i];for(int j=0;j<{sizes[k]};j++)v+=wk_W{k}[i][j]*{prev}[j];{o}[i]={end};}}\n"; prev = o
    if "ik" in L:
        k = L["ik"]; n = lambda v: f"{float(v):.7e}f"; H0 = k["l1"] * math.cos(k["a"]) + k["l2"] * math.cos(k["b"])
        s += f"""  static const int wk_roll[4]={i(L['roll'])};static const float fx[4]={{1,1,-1,-1}},sy[4]={{1,-1,1,-1}},x0[2]={f([g['x_f'], g['x_r']])};
  const float duty={n(g['duty'])},pi=3.14159265f,half={n(g['reach'] * g['duty'] / g['freq'] / 2)},l1={n(k['l1'])},l2={n(k['l2'])},d={n(k['d'])},top={n(STRIDE)};float vxl[4],vyl[4],act=0;
  for(int l=0;l<4;l++){{vxl[l]=vx-wz*sy[l]*{n(k['hip_y'] + k['d'])};vyl[l]=wz*fx[l]*{n(k['hip_x'])};float v=sqrtf(vxl[l]*vxl[l]+vyl[l]*vyl[l]);if(v>act)act=v;}}
  act=act/0.03f>1?1:act/0.03f;
  for(int i=0;i<WALK_J;i++)target[i]=wk_neutral[i];
  for(int l=0;l<4;l++){{float p=s->phase+wk_phase[l];p-=floorf(p);float sw=p<duty?1-2*p/duty:-cosf(pi*(p-duty)/(1-duty));
    float b=p+{n(g['lead'])};b-=floorf(b);float up=act*(b<duty?-({n(g['press'])})*sinf(pi*b/duty):{n(g['lift'])}*sinf(pi*(b-duty)/(1-duty)));
    float sx=vxl[l]*half,s2=vyl[l]*half;sx=sx>top?top:sx<-top?-top:sx;s2=s2>top?top:s2<-top?-top:s2;
    float x=x0[l>>1]+sw*sx,Y=d+{n(g['width'])}+sy[l]*(sw*s2+act*{n(g['sway'])}*sinf(2*pi*s->phase)),H={n(H0 + g['height'])}+fx[l]*{n(g['pitch'])}-up;
    float h=Y*Y+H*H-d*d;h=sqrtf(h<1e-6f?1e-6f:h);float c=(x*x+h*h-l1*l1-l2*l2)/(2*l1*l2);c=c>0.9998f?0.9998f:c<-1?-1:c;float K=acosf(c);
    target[wk_roll[l]]+=atan2f(Y,H)-atan2f(d,h);target[wk_swing[l]]+=atan2f(x,h)-atan2f(l2*sinf(K),l1+l2*c)+{n(k['a'])};target[wk_lift[l]]+=K-{n(k['a'] + k['b'])};}}
"""
    else:
        s += f"""  float gain[4],act=0;const float duty={g['duty']:.7f}f,pi=3.14159265f;
  for(int l=0;l<4;l++){{float v=vx/WALK_VREF-((l&1)?-1.f:1.f)*wz*{L['half_track']:.7f}f/WALK_VREF;gain[l]=v>1.4f?1.4f:v<-1.4f?-1.4f:v;if(fabsf(gain[l])>act)act=fabsf(gain[l]);}}
  act=act*4>1?1:act*4;
  for(int i=0;i<WALK_J;i++)target[i]=wk_neutral[i];
  for(int l=0;l<4;l++){{int r=l>>1;float p=s->phase+wk_phase[l];p-=floorf(p);
    float sw=p<duty?1-2*p/duty:-cosf(pi*(p-duty)/(1-duty));
    float b=p+{g['lift_lead']:.7f}f;b-=floorf(b);
    float li=b<duty?-({g['press']:.7f}f)*sinf(pi*b/duty):wk_lifta[r]*sinf(pi*(b-duty)/(1-duty));
    target[wk_swing[l]]+=wk_ss[l]*(wk_sweep[r]*gain[l]*sw+wk_so[r]);
    target[wk_lift[l]]+=wk_ls[l]*(li*act+wk_lo_[r]);}}
"""
    if net: s += f"  for(int i=0;i<WALK_J;i++){{target[i]+={RESIDUAL}f*a[i];s->last[i]=a[i];}}\n"
    s += f"""  for(int i=0;i<WALK_J;i++)target[i]=target[i]<wk_lo[i]?wk_lo[i]:target[i]>wk_hi[i]?wk_hi[i]:target[i];
  s->phase+={g['freq']:.7f}f/WALK_HZ;s->phase-=floorf(s->phase);
}}
"""
    Path(path).write_text(s); return path


# ---------------------------------------------------------------- evaluate
def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0., c - h), min(1., c + h)


_POOL = None


def pool():
    global _POOL
    if _POOL is None: _POOL = ProcessPoolExecutor(WORKERS, mp_context=mp.get_context("spawn"))
    return _POOL


def minutes_to(sv, watts, limit=70., longest=60.):
    """Minutes of walking on before each servo's winding passes `limit` C, from a cold 25 C start in a 25 C room; `longest` = never within that time.
    watts (robots, joints): mean heat made while walking. Copper resists more when warm, so the heat grows as it warms; a hopeless servo runs away, hence the lid at 500 C."""
    w = c = np.full(watts.shape, 25.); out = np.full(watts.shape, longest); h = .5
    for k in range(int(longest * 60 / h)):
        a, b = (w - c) / sv.r_wind_case, (c - 25) / sv.r_case_air
        w, c = np.minimum(w + h * (watts * (1 + servo_mod.ALPHA_CU * (w - 25)) - a) / sv.c_wind, 500.), c + h * (a - b) / sv.c_case; out = np.where((w >= limit) & (out == longest), k * h / 60, out)
    return out


def _eval_chunk(policy, n, seed, distance, limit, v, randomize, servo, dr, target_fn=None):
    e = WalkEnvBatch(policy.xml, policy.meta, n, seed, servo, randomize, policy.gait, policy.gait_type, policy.v_ref, dr=dr)
    e.cmd[:] = [v, 0]; e.heading_hold = policy.heading_hold; o, _ = e.observe()
    live, won, fell = np.ones(n, bool), np.zeros(n, bool), np.zeros(n, bool); T, x, y, frac, peak, en, slip, belly, hot = np.zeros((9, n)); fj, lj = np.zeros((2, n, e.J)); m1, m2 = np.zeros((2, n, 3))
    for k in range(int(limit / e.dt)):
        if target_fn: o, _, f, i = e.apply(np.clip(target_fn(k * e.dt, e), *e.lim.T))
        else: o, _, f, i = e.step(policy.act(o))
        x, y = np.where(live, e.qp[:, e.rq], x), np.where(live, e.qp[:, e.rq + 1], y)
        frac += live * i["frac"]; en += live * i["power"] * e.dt; slip += live * i["slip"] * e.dt / 4; belly += live * i["belly"]; T += live * e.dt
        fj += live[:, None] * i["frac_j"] * e.dt; lj += live[:, None] * i["loss_j"] * e.dt; m1 += live[:, None] * i["lean"] * e.dt; m2 += live[:, None] * i["lean"] ** 2 * e.dt
        if hasattr(e.servo, "temperature"): hot = np.maximum(hot, live * e.servo.temperature.max(1))
        fell |= live & f; won |= live & ~f & (x >= distance); live &= ~(fell | won)
        if not live.any(): break
    cool = e.servo.r_wind_case + e.servo.r_case_air if hasattr(e.servo, "r_case_air") else 0
    own = fj / T[:, None] * (e.servo.rated / e.servo.t_stall if hasattr(e.servo, "rated") else 1)      # load against what each motor itself can do, weak copies included
    # own: leg motors only; a neck that just holds still must not water down the average
    sway = np.sqrt(np.maximum(m2 / T[:, None] - (m1 / T[:, None]) ** 2, 0))                            # how much the body rocks and bobs around its own mean
    warm = minutes_to(e.servo, lj / T[:, None]) if hasattr(e.servo, "r_case_air") else fj * 0 + 60
    e.close(); return dict(warm=warm[:, e.leg > 0], own=own[:, e.leg > 0].mean(1), own_j=own.max(1), rock=np.degrees(np.hypot(sway[:, 0], sway[:, 1])), bob=sway[:, 2] * 1000, fj=fj / T[:, None], steady=25 + (lj / T[:, None] * cool).max(1), won=won, fell=fell, x=x, y=y, T=T, frac=frac * e.dt / T, en=en, slip=slip, belly=belly * e.dt / T, hot=hot)


def evaluate(policy, n=100, distance=1.0, seed=12345, time_limit=None, randomize=1.0, speed=None, servo=None, target_fn=None, dr=None, raw=False):
    """Share of n randomised robots that get `distance` ahead of where they started, along +x, without falling.

    policy is a Controller. target_fn(t, env) -> joint targets (a module-level function) replaces it, for playing
    back someone else's gait. Robots that are upright but not there by time_limit count as failures, too_slow."""
    v = speed or policy.v_ref; limit = time_limit or max(10., 3 * distance / v); sizes = [len(c) for c in np.array_split(range(n), max(1, round(n / 25)))]      # not by worker count: the same seed is the same robots on every computer
    fs = [pool().submit(_eval_chunk, policy, k, seed + 1000 * i, distance, limit, v, randomize, servo, dr, target_fn) for i, k in enumerate(sizes)]
    r = [f.result() for f in fs]; r = {k: np.concatenate([c[k] for c in r]) for k in r[0]}
    if raw: return r
    won, x, T = r["won"], r["x"], r["T"]; m = won if won.any() else np.ones(n, bool); lo, hi = wilson(int(won.sum()), n); go = np.maximum(np.abs(x), .02); f = lambda a, d=3: round(float(a), d)
    return dict(n=n, distance_m=distance, success=int(won.sum()) / n, wilson95=[f(lo), f(hi)], fell=int(r["fell"].sum()), too_slow=int((~won & ~r["fell"]).sum()),
                speed_mps=f((x / T)[m].mean(), 4), speed_all=f((x / T).mean(), 4), drift_m=f(np.abs(r["y"][m]).mean()), drift_p95_m=f(np.percentile(np.abs(r["y"][m]), 95)),
                torque_frac=f(r["frac"][m].mean()), torque_frac_worst=f(r["frac"].max()), joint_frac=f(r["fj"][m].mean(0).max()), joint_frac_worst=f(r["fj"].max()), steady_C=f(np.median(r["steady"]), 0), steady_C_worst=f(r["steady"].max(), 0), energy_J_per_m=f((r["en"] / go)[m].mean(), 1), power_W=f((r["en"] / T)[m].mean(), 2),
                slip_per_m=f((r["slip"] / go)[m].mean()), belly_share=f(r["belly"][m].mean()), own_frac=f(r["own"][m].mean()), own_frac_worst=f(r["own"].max()), own_hardest=f(r["own_j"].mean()), own_joint_worst=f(r["own_j"].max()), min_to_70C=f(np.median(r["warm"]), 1), min_to_70C_hottest=f(np.median(r["warm"].min(1)), 1), min_to_70C_worst=f(r["warm"].min(), 1), rock_deg=f(r["rock"][m].mean(), 2), bob_mm=f(r["bob"][m].mean(), 2), servo_max_C=f(r["hot"].max(), 0), time_limit_s=f(limit, 1))


# ---------------------------------------------------------------- CMA-ES gait tuning
_ENV = {}
STATE = "x sig C pc ps steps hist first spent rng".split()


def _tune_chunk(xml, meta, G, gait_type, vt, reps, seconds, seed, servo):
    key = (xml, len(G), reps, str(servo), json.dumps(meta, sort_keys=True))
    if key not in _ENV: _ENV.clear(); _ENV[key] = WalkEnvBatch(xml, meta, len(G) * reps, 5, servo, dr_groups=reps, v_ref=vt)
    e = _ENV[key]; e.rng = np.random.default_rng(seed); e.set_gait(np.repeat(G, reps, 0), gait_type, vt); e.reset(np.ones(e.n, bool)); e.cmd[:] = [vt, 0]
    if meta.get("ik"): e.cmd[:, 0] *= ways(reps, len(G))
    alive = np.ones(e.n, bool); acc = np.zeros((4, e.n)); N = int(seconds / e.dt); pos = np.zeros((e.n, 2)); yaw = np.zeros(e.n); high = np.zeros((e.n, 4)); load = np.zeros((e.n, e.J))
    for k in range(N):
        _, _, f, i = e.step(); alive &= ~f
        acc += alive * np.stack([i["frac"], i["slip"] / 4, i["belly"], (e.qv[:, e.rv + 3:e.rv + 5] ** 2).sum(1).clip(0, 50)]) / N
        load += i["frac_j"] ** 2 / N
        if k > 25: high = np.maximum(high, i["foot_h"])
        pos[alive] = e.qp[alive, e.rq:e.rq + 2]; yaw[alive] = i["yaw"][alive]
    return np.concatenate([pos.T, yaw[None], alive[None], acc, np.minimum(high / e.clear, 1).mean(1)[None], np.sqrt(load.max(1))[None]])


def ways(reps, n): return np.tile(np.where(np.arange(reps) % 3 == 2, -.7, 1.), n)      # every third try goes backwards


def tune_gait(xml, meta, gait_type="trot", gens=40, pop=32, reps=8, seconds=5., target_speed=None, seed=0, servo=None, log=lambda x: print(x, flush=True), stop_at=None, min_gens=16, state=None, deadline=None, start=None):
    """CMA-ES over the 12 gait numbers, each gait tried on `reps` randomised robots at once. Returns (Controller, info).
    state: a dict that is kept up to date after every generation and continued from when it holds something.
    deadline: time.time() at which to stop and return None, with the work so far in state.
    start: a gait to begin from, searched more narrowly than from nothing."""
    vt = target_speed or meta.get("target_speed", .15); GP, G_LO, G_HI, G_0 = space(meta); d = len(GP); rng = np.random.default_rng(seed)
    lo = np.array([G_LO_BY.get(gait_type, {}).get(k, v) for k, v in zip(GP, G_LO)]); hi = G_HI
    xml = str(xml)
    mu = pop // 2; w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
    cs = (me + 2) / (d + me + 5); ds = 1 + 2 * max(0, math.sqrt((me - 1) / (d + 1)) - 1) + cs; cc = (4 + me / d) / (d + 4 + 2 * me / d)
    c1 = 2 / ((d + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((d + 2) ** 2 + me)); chi = math.sqrt(d) * (1 - 1 / (4 * d) + 1 / (21 * d * d))
    x, sig, C, pc, ps = (np.clip(G_0 if start is None else start, lo, hi) - lo) / (hi - lo), .22 if start is None else .1, np.eye(d), np.zeros(d), np.zeros(d)
    t0 = time.time(); steps = 0; hist = []; first = None
    if state: x, sig, C, pc, ps, steps, hist, first, spent, rng = (state[k] for k in STATE); t0 -= spent
    for g in range(len(hist), gens):
        if deadline and time.time() > deadline: return None
        D, B = np.linalg.eigh(C); D = np.sqrt(np.maximum(D, 1e-12)); Y = rng.normal(size=(pop, d)) * D @ B.T; X = x + sig * Y; Xc = np.clip(X, 0, 1)
        fs = [pool().submit(_tune_chunk, xml, meta, c, gait_type, vt, reps, seconds, seed * 7919 + g, servo) for c in np.array_split(lo + Xc * (hi - lo), WORKERS)]
        r = np.concatenate([f.result() for f in fs], 1); pos, yaw, alive, acc = r[:2].T, r[2], r[3] > 0, r[4:]
        steps += int(seconds / CTRL_DT) * pop * reps; v = pos[:, 0] / seconds / (ways(reps, pop) if meta.get("ik") else 1)
        s = (np.minimum(v / vt, 1.15) - 1. * ~alive - .5 * np.minimum(np.abs(pos[:, 1]) / (vt * seconds), 1) - .3 * np.minimum(np.abs(yaw), 1.5)
             - .25 * np.minimum(acc[1] / vt, 2) - .8 * acc[0] - 1. * np.maximum(acc[0] - .4, 0) - .3 * acc[2] - .03 * acc[3] - .6 * (1 - acc[4]))      # the last: feet that shuffle on a perfect floor trip on a real one
        if meta.get("ik"): s = s - 4. * np.maximum(acc[5] - .22, 0) - .4 * np.minimum(np.abs(v / vt - 1), 1)      # twelve small motors: the one that works hardest burns first
        s = s.reshape(pop, reps); fit = .5 * s.mean(1) + .5 * np.sort(s, 1)[:, :max(1, reps // 3)].mean(1) - .5 * ((X - Xc) ** 2).sum(1)   # half the score is the worst third
        o = np.argsort(-fit); y = w @ Y[o[:mu]]; x = x + sig * y; ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * me) * (B / D @ B.T @ y)
        hs = np.linalg.norm(ps) / math.sqrt(1 - (1 - cs) ** (2 * (g + 1))) < (1.4 + 2 / (d + 1)) * chi
        pc = (1 - cc) * pc + hs * math.sqrt(cc * (2 - cc) * me) * y; C = (1 - c1 - cm) * C + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]
        sig *= math.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
        bv, ba = float(v.reshape(pop, reps)[o[0]].mean()), float(alive.reshape(pop, reps)[o[0]].mean())
        if first is None and bv > .6 * vt and ba == 1: first = dict(seconds=round(time.time() - t0, 1), control_steps=steps, gen=g)
        hist.append([g, round(time.time() - t0, 1), steps, round(float(fit[o[0]]), 3), round(bv, 3), ba])
        if log and (g % 5 == 0 or g == gens - 1): log(f"  {gait_type} gen {g:3d} {time.time() - t0:6.1f}s best {fit[o[0]]:.3f} v {bv:.3f} m/s upright {ba:.2f} sigma {sig:.3f}")
        if state is not None: state.update(zip(STATE, (x, sig, C, pc, ps, steps, hist, first, time.time() - t0, rng)), best=float(fit[o[0]]))
        if stop_at and time.time() - t0 > stop_at and g >= min_gens - 1: break
    gait = lo + np.clip(x, 0, 1) * (hi - lo)
    c = Controller(xml, meta, gait, gait_type, vt)
    c.v_ref = max(.02, evaluate(c, 32, distance=99, time_limit=6., randomize=.01, servo=servo, speed=vt)["speed_all"])      # what full stride really gives
    if meta.get("ik"): c.gait[GP.index("reach")] *= vt / c.v_ref
    return c, dict(gait_type=gait_type, seconds=round(time.time() - t0, 1), control_steps=steps, steps_per_s=round(steps / (time.time() - t0)), first_walk=first, fitness=hist[-1][3], history=hist)


# ---------------------------------------------------------------- PPO
PSTATE = "A V logstd oa ov stat lr steps it hist t_env spent rng".split()


class MLP:
    def __init__(self, sizes, rng, last=.01):
        self.p = []
        for i, (a, b) in enumerate(zip(sizes, sizes[1:])):
            q = np.linalg.qr(rng.normal(size=(max(a, b),) * 2))[0][:a, :b] * (last if i == len(sizes) - 2 else math.sqrt(2))
            self.p += [q.astype(np.float32), np.zeros(b, np.float32)]

    def __call__(self, x):
        self.h = [x]
        for i in range(0, len(self.p), 2):
            x = x @ self.p[i] + self.p[i + 1]
            if i < len(self.p) - 2: x = np.tanh(x); self.h.append(x)
        return x

    def back(self, d):
        g = [None] * len(self.p)
        for i in range(len(self.p) - 2, -1, -2):
            h = self.h[i // 2]; g[i], g[i + 1] = h.T @ d, d.sum(0)
            if i: d = d @ self.p[i].T * (1 - h * h)
        return g


class Adam:
    def __init__(self, ps): self.ps, self.m, self.v, self.t = ps, [np.zeros_like(p) for p in ps], [np.zeros_like(p) for p in ps], 0

    def step(self, gs, lr, clip=1.):
        self.t += 1; s = min(1., clip / (math.sqrt(sum(float((g * g).sum()) for g in gs)) + 1e-8))
        for p, g, m, v in zip(self.ps, gs, self.m, self.v):
            m += .1 * (g * s - m); v += .001 * ((g * s) ** 2 - v)
            p -= (lr * m / (1 - .9 ** self.t) / (np.sqrt(v / (1 - .999 ** self.t)) + 1e-8)).astype(p.dtype)


def _normed(x, s): return np.clip((x - s[0]) / s[1], -8, 8).astype(np.float32)


def _ppo_worker(pipe, ctrl, n, seed, servo, episode_s, speed_range, gamma):
    """Owns n robots and a copy of the networks; answers each request with a stretch of experience."""
    rng = np.random.default_rng(seed); e = WalkEnvBatch(ctrl.xml, ctrl.meta, n, seed + 7, servo, 1., ctrl.gait, ctrl.gait_type, ctrl.v_ref)
    A, V = MLP([1, 1], rng), MLP([1, 1], rng); ends = np.zeros(n)
    def fresh(mask):
        k = int(mask.sum()); e.reset(mask); ends[mask] = rng.uniform(.5, 1, k) * episode_s
        vx = rng.uniform(*speed_range, k) * ctrl.v_ref; vx[rng.random(k) < .08] = 0
        e.cmd[mask] = np.stack([vx, np.where(rng.random(k) < .5, 0, rng.uniform(-.8, .8, k))], 1)
    fresh(np.ones(n, bool)); o, p = e.observe(); pipe.send(None)
    while (job := pipe.recv()) is not None:
        A.p, V.p, logstd, so, sp, H, e.k = job; e.servo.k_rand = e.k; std = np.exp(logstd); B = [[] for _ in range(7)]; stats = np.zeros(4); raw = []
        for _ in range(H):
            raw.append((o, p)); no, np_ = _normed(o, so), _normed(p, sp); mu = A(no); act = mu + std * rng.normal(size=mu.shape).astype(np.float32)
            lp = (-.5 * ((act - mu) / std) ** 2 - logstd).sum(1); v = V(np_)[:, 0]; o, r, fell, i = e.step(act); p = e.priv; r = r * .1; late = (e.t >= ends) & ~fell
            if late.any(): r = r + gamma * late * V(_normed(p, sp))[:, 0]           # time running out is not a fall
            done = fell | late
            for b, x in zip(B, (no, np_, act, lp, r, done, v)): b.append(x)
            stats += [r.mean(), fell.mean(), np.abs(e.vema[:, 0] - e.cmd[:, 0]).mean(), i["frac"].mean()]
            if done.any():
                fresh(done); oo, pp = e.observe(); o, p = np.where(done[:, None], oo, o), np.where(done[:, None], pp, p)
        mom = [(len(x), x.mean(0), x.var(0)) for x in (np.concatenate([q[j] for q in raw]) for j in (0, 1))]
        pipe.send(([np.stack(b).astype(np.float32) for b in B], V(_normed(p, sp))[:, 0], stats / H, mom))


def train_ppo(ctrl, seconds=300, n=512, horizon=32, hidden=(64, 64), epochs=4, minibatches=4, lr=4e-4, gamma=.98, lam=.95, ent=.002, std0=.35,
              episode_s=8., seed=0, servo=None, curriculum=.3, log=print, on_iter=None, speed_range=(0., 1.3), state=None, deadline=None):
    """PPO on residuals over ctrl's gait. The critic sees true speed, friction and so on; the exported actor does not.
    on_iter(iteration, seconds, control_steps, export) may return True to stop. state, deadline: as in tune_gait."""
    rng = np.random.default_rng(seed); J = len(ctrl.meta["joints"]); no, npv = 10 + J, 23 + J; W = min(WORKERS, n // 8); t0 = time.time()
    A, V = MLP([no, *hidden, J], rng), MLP([npv, 128, 128, 1], rng, 1.); logstd = np.full(J, math.log(std0), np.float32)
    oa, ov = Adam(A.p + [logstd]), Adam(V.p); stat = [[np.zeros(d), np.ones(d), 1.] for d in (no, npv)]; ctx = mp.get_context("spawn"); pipes, procs = [], []
    steps = it = 0; hist = []; t_env = spent = 0.
    if state: A.p, V.p, logstd, oa, ov, stat, lr, steps, it, hist, t_env, spent, rng = (state[k] for k in PSTATE)
    for w in range(W):
        a, b = ctx.Pipe(); q = ctx.Process(target=_ppo_worker, args=(b, ctrl, n // W, seed * 100 + w + 1000 * it, servo, episode_s, speed_range, gamma), daemon=True); q.start(); pipes.append(a); procs.append(q)
    for q in pipes: q.recv()
    t_start = time.time() - t0; t0 = time.time() - spent
    norm = lambda j: (stat[j][0], np.sqrt(stat[j][1] + 1e-4))
    def export():
        return Controller(ctrl.xml, ctrl.meta, ctrl.gait, ctrl.gait_type, ctrl.v_ref, [(A.p[i].astype(float), A.p[i + 1].astype(float)) for i in range(0, len(A.p), 2)], norm(0)[0].copy(), norm(0)[1], ctrl.heading_hold)
    cut = False
    while time.time() - t0 < seconds:
        k = min(1., curriculum + (1 - curriculum) * 2 * (time.time() - t0) / seconds)          # full randomisation from half way on
        for q in pipes: q.send((A.p, V.p, logstd, norm(0), norm(1), horizon, k))
        t1 = time.time(); got = [q.recv() for q in pipes]; t_env += time.time() - t1
        O, P, Ac, Lp, R, Dn, Vv = (np.concatenate([g[0][i] for g in got], 1) for i in range(7)); v = np.concatenate([g[1] for g in got]); st = np.mean([g[2] for g in got], 0)
        if it < 200:                                                                          # then freeze, so the network stops chasing its own inputs
            for j in (0, 1):
                for g in got:
                    c, m, va = g[3][j]; s = stat[j]; t = s[2] + c; dl = m - s[0]; s[1] = (s[1] * s[2] + va * c + dl ** 2 * s[2] * c / t) / t; s[0] = s[0] + dl * c / t; s[2] = t
        adv = np.zeros_like(R); g = 0
        for h in reversed(range(horizon)):
            nd = 1 - Dn[h]; g = R[h] + gamma * nd * v - Vv[h] + gamma * lam * nd * g; adv[h] = g; v = Vv[h]
        flat = lambda x: x.reshape(-1, *x.shape[2:]); O, P, Ac, Lp, Ad = map(flat, (O, P, Ac, Lp, adv)); Rt = Ad + flat(Vv); Ad = (Ad - Ad.mean()) / (Ad.std() + 1e-8); kls = []
        for ep in range(epochs):
            for b in np.array_split(rng.permutation(len(O)), minibatches):
                mu = A(O[b]); std = np.exp(logstd); z = (Ac[b] - mu) / std; lr_ = (-.5 * z * z - logstd).sum(1) - Lp[b]; ra = np.exp(np.clip(lr_, -5, 5)); a_ = Ad[b]
                on = ~(((ra > 1.2) & (a_ > 0)) | ((ra < .8) & (a_ < 0))); c = (-(a_ * ra * on) / len(b))[:, None]          # d loss / d log-probability
                oa.step(A.back((c * z / std).astype(np.float32)) + [((c * (z * z - 1)).sum(0) - ent).astype(np.float32)], lr)
                np.clip(logstd, math.log(.05), math.log(.6), out=logstd)
                e_ = V(P[b])[:, 0] - Rt[b]; ov.step(V.back((e_[:, None] / len(b)).astype(np.float32)), 1e-3); kls.append(float((ra - 1 - lr_).mean()))
            if np.mean(kls[-minibatches:]) > .03: break
        kl = np.mean(kls); lr = float(np.clip(lr * (1.25 if kl < .006 else .7 if kl > .015 else 1), 5e-5, 2e-3))
        steps += len(O); it += 1; T = time.time() - t0; hist.append([it, round(T, 1), steps, *np.round(st, 4).tolist()])
        if log and it % 25 == 1: log(f"  ppo {it:4d} {T:6.1f}s {steps / 1e6:5.2f}M  reward {st[0] * 10:.3f} falls/s {st[1] / CTRL_DT:.3f} speed err {st[2]:.3f} torque {st[3]:.2f} std {np.exp(logstd).mean():.2f} kl {kl:.4f} lr {lr:.1e}", flush=True)
        if on_iter and on_iter(it, T, steps, export): break
        if deadline and time.time() > deadline: cut = T < seconds; break
    for q in pipes: q.send(None)
    for q in procs: q.join(5)
    if state is not None: state.update(zip(PSTATE, (A.p, V.p, logstd, oa, ov, stat, lr, steps, it, hist, t_env, T, rng)))      # pickled as one, so the optimiser still points at these weights
    if cut: return None
    return export(), dict(seconds=round(T, 1), start_s=round(t_start, 1), control_steps=steps, steps_per_s=round(steps / T), env_steps_per_s=round(steps / t_env), history=hist)


# ---------------------------------------------------------------- one machine, start to finish
ROOT = Path(__file__).resolve().parent.parent


def machine_meta(build):
    """robot.json (forge/mjcf.py) -> the meta this file works with. Joints that are not in a leg are held at their stand angle."""
    r = json.loads((build / "robot.json").read_text()); at = {j: i for i, j in enumerate(r["joints"])}; J = r["actuated"]; s = r.get("supply") or {}; v = s.get("v_bus") or 5.
    if len(r["feet"]) != 4: raise SystemExit(f"{r['name']} has {len(r['feet'])} feet; this teaches four-legged machines")
    meta = dict(joints=J, neutral=[r["stand"][at[j]] for j in J], limits=[[r["lo"][at[j]], r["hi"][at[j]]] for j in J], feet=r["feet"], stand_height=r["root_height"],
                v_nom=v, r_source=s.get("r_source") or .15, dr=dict(v_bus=(.94 * v, 1.04 * v)), all_joints=r["joints"], all_stand=r["stand"], **{k: r[k] for k in ("base", "assets", "servo", "ik") if k in r})
    m, base = _walk_model(build / "robot.xml", meta); L = _find_legs(m, meta, base)
    meta["target_speed"] = (r.get("gait") or {}).get("speed") or round(float(np.clip(5 * L["lever"], .04, .3)), 3)      # half a radian of sweep each way at 2.5 steps a second
    return meta


def play(ctrl, seconds=8., cmd=None, push=None, fps=60, randomize=0., seed=1):
    """One robot's motion for film and app. cmd(t) -> (vx, wz) or None for straight ahead at full stride; push = (t, dv sideways in m/s)."""
    e = WalkEnvBatch(ctrl.xml, ctrl.meta, 1, seed, None, randomize, ctrl.gait, ctrl.gait_type, ctrl.v_ref, dr=dict(push_dv=0.)); m = e.m
    e.heading_hold = cmd is None and ctrl.heading_hold; e.cmd[:] = [ctrl.v_ref, 0]; e.push_t[:] = push[0] + .1 if push else 1e9; e.rec = [(0., e.qp[0].copy())]
    J = [m.joint(j).qposadr[0] for j in ctrl.meta.get("all_joints", ctrl.meta["joints"])]; o, _ = e.observe(); air = []; fell = False; force = 0.
    for k in range(int(round(seconds / e.dt))):
        if cmd is not None: e.cmd[:] = cmd(k * e.dt); o[:, -2:] = [e.cmd[0, 0] / e.v_ref, e.cmd[0, 1] * .5]
        if push and e.push_t[0] < .1 and not force: force = e.mass * push[1] / .1; e.push[:] = [1e-9, force]      # apply() holds it for 0.1 s
        o, _, f, i = e.step(ctrl.act(o)); fell |= bool(f[0]); air.append(~i["touch"][0])
    t = np.array([x[0] for x in e.rec]); Q = np.array([x[1] for x in e.rec]); T = np.arange(int(seconds * fps)) / fps; Q = np.stack([np.interp(T, t, q) for q in Q.T], 1)
    quat = Q[:, e.rq + 3:e.rq + 7]; quat /= np.linalg.norm(quat, axis=1, keepdims=True); d = mujoco.MjData(m); z = []; up = []
    for q in Q:                                                                # how high each foot really goes, above where it stands
        d.qpos[:] = q; mujoco.mj_kinematics(m, d); z.append([d.geom(f).xpos[2] - m.geom(f).size[0] for f in ctrl.meta["feet"]])
    z = np.array(z); e.close()
    return dict(t=T, root_pos=Q[:, e.rq:e.rq + 3], root_quat=quat, q=Q[:, J], foot_height=z, fell=fell, air=np.array(air), push_t=push[0] if push else -1., push_N=force)


def _command_test(ctrl):
    """What the nominal robot does when asked for each speed and turn rate."""
    out = []
    for vx, wz in ((1, 0), (.5, 0), (-.7, 0), (0, .8), (0, -.8), (1, .5), (1, -.5)):
        p = play(ctrl, 5., cmd=lambda t, a=(vx * ctrl.v_ref, wz): a); q = p["root_quat"]; yaw = np.unwrap(2 * np.arctan2(q[:, 3], q[:, 0])); n = 60; dx = np.diff(p["root_pos"][n:, :2], axis=0) * 60
        out.append(dict(vx=round(vx * ctrl.v_ref, 3), wz=wz, got_vx=round(float((dx[:, 0] * np.cos(yaw[n:-1]) + dx[:, 1] * np.sin(yaw[n:-1])).mean()), 3),
                        got_wz=round(float((yaw[-1] - yaw[n]) / (p["t"][-1] - p["t"][n])), 2), fell=p["fell"]))
    return out


def teach(name, minutes=3., ppo=False, n=100, gaits=("trot", "walk"), keep=None, slice_min=None):
    """Tune, optionally refine with PPO, judge on n fresh random robots, and write every file the forge needs.
    slice_min: stop after about that many minutes and return None; the same call later carries on (build/.walk_state.pkl)."""
    t0 = time.time(); b = Path(name) if (Path(name) / "robot.xml").exists() else ROOT / "machines" / name / "build"; meta = machine_meta(b); xml = b / "robot.xml"; info = {}; fast = {**meta, "timestep": .004}; end = t0 + slice_min * 60 if slice_min else None
    if (ROOT / "machines" / name / "design.py").exists():                      # learn on the quick rubber ball; choose, judge and film on the foot as it is built
        from . import feet; from .assembly import load
        meta = {**meta, "contacts": feet.real(load(name))}
    key = hashlib.sha256(xml.read_bytes() + repr((sorted(meta.items(), key=str), minutes, ppo, gaits, keep)).encode()).hexdigest(); sf = b / ".walk_state.pkl"; S = {}
    if slice_min and sf.exists():
        S = pickle.loads(sf.read_bytes())
        if S.get("key") != key: S = {}                                         # the machine or the request changed: start afresh
    S.setdefault("key", key); S.setdefault("tune", {}); S.setdefault("done", {}); S.setdefault("ppo", {}); S.setdefault("spent", 0.)
    def pause():
        S["spent"] += time.time() - t0; sf.write_bytes(pickle.dumps(S)); print("paused; run the same command again to carry on", flush=True)
    print(f"{name}: {len(meta['joints'])} servos, aiming for {meta['target_speed']} m/s", flush=True)
    best = score = old = None
    if keep:                                                                   # the old one stays unless a new one beats it on this robot
        best = old = Controller.load(keep, xml, meta); score = evaluate(best, 48, seed=777); gaits = (old.gait_type,)
        print(f"kept {old.gait_type}: {score['success']:.0%} of 48 trials, {score['speed_mps']} m/s, drift {score['drift_m']} m", flush=True)
    if minutes:
        share = minutes * 60 * (.45 if ppo else .85) / len(gaits)
        for g in gaits:
            if g not in S["done"]:
                got = tune_gait(xml, fast, g, gens=120 if meta.get("ik") else 60, pop=40 if meta.get("ik") else 20, reps=9 if meta.get("ik") else 6, seconds=4., stop_at=share, state=S["tune"].setdefault(g, {}), deadline=end, start=old.gait if old else None)
                if got is None: return pause()
                got[0].meta = meta                                             # learn in 4 ms steps, half the cost; judge in the model's own 2 ms
                S["done"][g] = (*got, evaluate(got[0], 48, seed=777))
            c, i, r = S["done"][g]; info[g] = dict(seconds=i["seconds"], generations=len(i["history"]), control_steps=i["control_steps"], first_walk=i["first_walk"], trial=r)      # seed 777 chooses, seed 12345 judges
            print(f"{g}: {r['success']:.0%} of 48 trials, {r['speed_mps']} m/s, drift {r['drift_m']} m, load {r['torque_frac']}", flush=True)
            if score is None or (round(r["success"], 1), r["speed_mps"]) > (round(score["success"], 1), score["speed_mps"]): best, score = c, r
    if ppo:
        if end and time.time() > end - 30: return pause()
        pupil = copy.copy(best); pupil.meta = fast; got = train_ppo(pupil, max(20, minutes * 60 * .5), state=S["ppo"], deadline=end, speed_range=(-.8, 1.3) if meta.get("ik") else (0., 1.3))
        if got is None: return pause()
        c, i = got; c.meta = meta; r = evaluate(c, 48, seed=777); info["ppo"] = dict(seconds=i["seconds"], control_steps=i["control_steps"], trial=r)
        print(f"ppo: {r['success']:.0%} of 48 trials, {r['speed_mps']} m/s, slip {r['slip_per_m']} (gait alone {score['success']:.0%}, {score['speed_mps']}, {score['slip_per_m']})", flush=True)
        if (round(r["success"], 2), -r["drift_m"]) > (round(score["success"], 2), -score["drift_m"]): best = c
    if end and time.time() > end: return pause()
    r = evaluate(best, n); w = play(best); sh = play(best, 8., push=(2., .3)); lift = w["foot_height"][60:]; b.mkdir(exist_ok=True)
    out = dict(n=n, successes=round(r["success"] * n), rate=r["success"], ci95=r["wilson95"], speed_m_s=r["speed_mps"], drift_m=r["drift_m"], mean_torque_fraction=r["torque_frac"], mean_own_stall_fraction=r["own_frac"], hardest_motor_own_stall_fraction=r["own_hardest"], minutes_to_70c=dict(typical_servo=r["min_to_70C"], hottest_servo_of_a_typical_robot=r["min_to_70C_hottest"], worst_servo_of_all_runs=r["min_to_70C_worst"], capped_at=60), drift_p95_m=r["drift_p95_m"], body_rock_deg=r["rock_deg"], body_bob_mm=r["bob_mm"],
               worst_joint_torque_fraction=r["joint_frac"], max_temperature_c=r["servo_max_C"], steady_temperature_c=r["steady_C"], steady_temperature_worst_c=r["steady_C_worst"],
               fell=r["fell"], too_slow=r["too_slow"], gait=best.gait_type, network=best.net is not None, full_stride_m_s=round(best.v_ref, 4), energy_j_per_m=r["energy_J_per_m"], power_w=r["power_W"],
               foot_lift_mm=np.round(np.percentile(lift, 98, axis=0) * 1000, 1).tolist(), foot_air_share=np.round(w["air"][50:].mean(0), 2).tolist(), foot_slip_per_m=r["slip_per_m"], belly_share=r["belly_share"],
               shove=dict(sideways_m_s=.3, force_n=round(sh["push_N"], 2), fell=sh["fell"]), commands=_command_test(best), test="walk 1 m along +x without falling, each run a new random robot and floor", foot="as built" if meta.get("contacts") else "rubber ball",
               randomised={**DR, **meta["dr"], "servo": "ServoParams.sample, 30% weak copies"}, training=info, seconds=round(S["spent"] + time.time() - t0))
    best.save(b / "policy.json"); export_c(Controller.load(b / "policy.json"), b / "policy.h")      # from the file, so the header holds the same rounded numbers
    for f, p in (("walk", w), ("shove", sh)): np.savez_compressed(b / f"{f}.npz", **{k: p[k] for k in ("t", "root_pos", "root_quat", "q", "foot_height", "push_t", "push_N")})
    (b / "walk.json").write_text(json.dumps(out, indent=1)); sf.unlink(missing_ok=True); print(json.dumps({k: v for k, v in out.items() if k not in ("training", "randomised")}, indent=1)); return out


def main():
    if len(sys.argv) > 1 and sys.argv[1] not in ("tune", "ppo", "eval", "servo-parity", "-h", "--help"):
        a = argparse.ArgumentParser(); a.add_argument("machine"); a.add_argument("--minutes", type=float, default=3.); a.add_argument("--ppo", action="store_true"); a.add_argument("-n", type=int, default=100)
        a.add_argument("--gaits", default="trot,walk"); a.add_argument("--keep", help="start from this policy.json; with --minutes 0 only judge it on the robot as it is now"); a.add_argument("--slice", type=float, help="minutes per run; exits with 75 when there is more to do, run it again to carry on"); o = a.parse_args()
        return 0 if teach(o.machine, o.minutes, o.ppo, o.n, o.gaits.split(","), o.keep, o.slice) else 75
    a = argparse.ArgumentParser(); a.add_argument("cmd", choices=["tune", "ppo", "eval", "servo-parity"]); a.add_argument("xml", nargs="?"); a.add_argument("meta", nargs="?")
    a.add_argument("--out", default="out/walk"); a.add_argument("--gaits", default="trot,walk,crawl"); a.add_argument("--gait"); a.add_argument("--policy")
    a.add_argument("--gens", type=int, default=40); a.add_argument("--seconds", type=float, default=300); a.add_argument("--speed", type=float); a.add_argument("-n", type=int, default=100)
    o = a.parse_args()
    if o.cmd == "servo-parity": return print("largest difference", servo_parity(), "N m")
    meta = json.loads(Path(o.meta).read_text()); out = Path(o.out); out.mkdir(parents=True, exist_ok=True)
    def report(c, name, info=None):
        r = evaluate(c, o.n); c.save(out / f"{name}.json"); export_c(c, out / f"{name}.h"); (out / f"{name}.eval.json").write_text(json.dumps(dict(eval=r, info=info), indent=1)); print(name, c.gait_type, r, flush=True); return r
    if o.cmd == "tune":
        got = []
        for g in o.gaits.split(","):
            c, i = tune_gait(o.xml, meta, g, gens=o.gens, target_speed=o.speed); print(g, {k: v for k, v in i.items() if k != "history"}, flush=True); r = report(c, f"gait-{g}", i); got.append((r["success"], r["speed_mps"], c))
        best = max(got, key=lambda t: t[:2])[2]; best.save(out / "gait.json"); export_c(best, out / "gait.h"); print("best:", best.gait_type)
    elif o.cmd == "ppo":
        c, i = train_ppo(Controller.load(o.gait or out / "gait.json", o.xml, meta), o.seconds); print({k: v for k, v in i.items() if k != "history"}); report(c, "policy", i)
    else: print(json.dumps(evaluate(Controller.load(o.policy or o.gait, o.xml, meta), o.n), indent=1))


if __name__ == "__main__": sys.exit(main())
