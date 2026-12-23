"""Bench rig for forge/servo.py: one horn in MuJoCo. Run: uv run python checks/servo_model.py
Exits 1 if any check fails. The targets are datasheet figures (research/servo.md)."""
import sys
import time
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from forge.servo import DEG, KGCM, MG90S, MG92B, ServoBank  # noqa: E402

DT = 0.002
ARM = 0.04  # m
failed = []


def check(name, ok, detail):
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")
    if not ok:
        failed.append(name)


class Rig:
    """Horizontal hinge with a horn. q = 0 is arm level; a hung mass resists positive q."""

    def __init__(self, params, mass=0.0, v=None, r_source=0.0, q0=0.0):
        a = " ".join(f'{k}="{x}"' for k, x in params.mjcf_joint_attrs().items())
        self.m = mujoco.MjModel.from_xml_string(f"""
<mujoco><option timestep="{DT}" integrator="implicitfast"/>
<worldbody><body><joint name="j" axis="0 -1 0" {a}/>
<geom type="sphere" size=".002" mass="1e-4" contype="0" conaffinity="0"/>
<geom type="sphere" size=".005" pos="{ARM} 0 0" mass="{mass + 1e-6}" contype="0" conaffinity="0"/>
</body></worldbody><actuator><motor joint="j"/></actuator></mujoco>""")
        self.d = mujoco.MjData(self.m)
        self.d.qpos[0] = q0
        self.bank = ServoBank([params], DT, v_source=v or params.v_rated, r_source=r_source)
        self.bank.reset([q0])

    def run(self, target, seconds, load=0.0, log=None, v_bus=None):
        for _ in range(round(seconds / DT)):
            self.d.ctrl[:] = self.bank.torque(np.array([target]), self.d.qpos, self.d.qvel, v_bus)
            self.m.dof_frictionloss[:] = self.bank.frictionloss
            self.d.qfrc_applied[0] = load
            mujoco.mj_step(self.m, self.d)
            if log is not None:
                log.append(self.d.qpos[0])
        return self.d.qpos[0]


def lift_limit(p, v):
    """Heaviest mass the horn carries up through level, as torque (N m)."""
    lo, hi = 0.0, 3 * p.stall_torque / (9.81 * ARM)
    while hi - lo > 1e-3:
        mid = (lo + hi) / 2
        rig = Rig(p, mid, v, q0=-3 * DEG)
        lo, hi = (mid, hi) if rig.run(60 * DEG, 1.0) > 3 * DEG else (lo, mid)
    return lo * 9.81 * ARM


def sweep_time(p, v):
    """No-load: seconds for the middle 60 deg of a 150 deg move, and for 60 deg from rest."""
    x = []
    Rig(p, 0.0, v, q0=-75 * DEG).run(75 * DEG, 1.0, log=x)
    t = np.arange(len(x)) * DT
    mid = np.interp(30 * DEG, x, t) - np.interp(-30 * DEG, x, t)
    y = []
    Rig(p, 0.0, v, q0=-30 * DEG).run(30 * DEG, 1.0, log=y)
    return mid, np.argmax(np.array(y) > 27 * DEG) * DT


# 1. Datasheet stall torque and speed. The last voltage of each servo is a prediction, not a fit.
for p, v, torque, sec, tol_t, tol_s in (
        (MG90S, 4.8, 1.8, 0.10, 0.05, 0.10), (MG90S, 6.0, 2.2, 0.08, 0.05, 0.10),
        (MG92B, 5.0, 3.1, 0.13, 0.05, 0.10)):
    got = lift_limit(p, v) / KGCM
    check(f"{p.name} stall torque {v} V", abs(got / torque - 1) < tol_t,
          f"{got:.2f} kgf cm, datasheet {torque}")
    mid, rest = sweep_time(p, v)
    check(f"{p.name} 60 deg time {v} V", abs(mid / sec - 1) < tol_s,
          f"{mid:.3f} s, datasheet {sec} (from command at rest to 95%: {rest:.3f} s)")

# 2. Supply sag: eight servos stalled together on a weak supply
one = ServoBank([MG90S], DT, 5.0, 0.3)
many = ServoBank([MG90S] * 8, DT, 5.0, 0.3)
for _ in range(20):
    a = one.torque(np.full(1, 1.0), np.zeros(1), np.zeros(1))
    b = many.torque(np.full(8, 1.0), np.zeros(8), np.zeros(8))
total = many.current.sum()
check("supply sag", many.v < one.v - 0.5 and b[0] < 0.85 * a[0]
      and abs(5.0 - 0.3 * total - many.v) < 1e-9,
      f"1 stalled {one.v:.2f} V, 8 stalled {many.v:.2f} V at {total:.2f} A; "
      f"torque each {a[0]:.3f} -> {b[0]:.3f} N m")

# 3. Backlash, measured as on a bench: press an unpowered horn slowly each way with less torque than gear friction
#    can hold. Two rig effects are kept out, as neither is gear play: a sudden push arrives at the far tooth with
#    speed and drives the gears on, and MuJoCo's default friction is soft and creeps under a steady load.
#    So the load is ramped and this rig's friction is stiff; the creep of the default is measured by itself below.
def free_play(deg, stiff=True, load=0.005):
    rig, x = Rig(replace(MG90S, backlash=deg * DEG)), []
    if stiff:
        rig.m.dof_solref[:], rig.m.dof_solimp[:] = (0.004, 1), (0.99, 0.999, 0.001, 0.5, 2)
    last = 0.0
    for end in (load, -load, load, -load):
        for f in np.linspace(last, end, 200):
            rig.run(0.0, 0.01, f, x, v_bus=0.0)
        rig.run(0.0, 0.2, end, x, v_bus=0.0)
        last = end
    return np.ptp(x[len(x) // 4:]) / DEG, abs(x[-1] - x[-1 - round(0.1 / DT)]) / DEG / 0.1


play = {d: free_play(d)[0] for d in (0.0, 1.0, 3.0)}
check("backlash", play[0.0] < 0.1 and all(abs(play[d] - d) < 0.2 for d in (1.0, 3.0)),
      ", ".join(f"set {k} deg -> {v:.2f} deg free play" for k, v in play.items()))
creep = free_play(0.0, stiff=False)[1]
check("unpowered creep", creep < 2.0, f"{creep:.2f} deg/s at 0.008 N m with MuJoCo's default soft friction "
      "(a real gear train holds still; a powered servo corrects it)")

# 4. Heat. No published test times a stalled MG90S to burn-out. What was measured (research/servo.md): one MG90S died
#    after about 15 min of swinging half its maximum torque, so a full stall must reach the winding limit sooner;
#    and swinging 0.083 N m for an hour brought 9 g housings to a little over 40 C.
rig = Rig(MG90S, 1.0, 5.0)
rig.m.jnt_limited[0], rig.m.jnt_range[0] = 1, (-0.02, 2.0)
temps, frac = [], 0.0
for sec in range(900):
    rig.run(60 * DEG, 1.0)
    temps.append(rig.bank.temperature[0])
    frac = max(frac, rig.bank.stall_fraction[0])
    if rig.bank.overheated[0]:
        break
hot, late = len(temps), rig.bank.current[0]
rig.run(-0.02, 180.0)
check("stall heating", rig.bank.t_max[0] <= max(temps) and temps[9] > 40 and hot < 900 and frac > 0.95
      and late < 0.9 * MG90S.stall_current(5.0) and rig.bank.temperature[0] < temps[-1] - 30,
      f"{temps[9]:.0f} C at 10 s, {temps[59]:.0f} C at 60 s, reaches {MG90S.t_max:.0f} C after {hot} s, "
      f"stall current {MG90S.stall_current(5.0):.2f} -> {late:.2f} A; "
      f"{rig.bank.temperature[0]:.0f} C after 180 s rest")
rig, watts, n = Rig(MG90S, 0.0, 5.0, q0=-80 * DEG), 0.0, 0
for k in range(10):                                   # weight on a pulley: the same torque at every angle
    for _ in range(round(2.0 / DT)):
        rig.run(80 * DEG * (-1) ** k, DT, -0.083)
        watts, n = watts + float(rig.bank._im[0] ** 2 * rig.bank.R[0] * rig.bank.i_gain[0]), n + 1
house = 25 + watts / n * MG90S.r_case_air
check("housing under 0.083 N m", 35 < house < 60, f"settles at {house:.0f} C, measured: a little over 40 C")

# 5. Command timing: nothing may move before the pulse has been read and acted on
rig, x = Rig(replace(MG90S, command_delay=0.008)), []
rig.bank.frame_phase = 5  # command arrives mid-frame
rig.run(20 * DEG, 0.1, log=x)
first = np.argmax(np.array(x) > 0.05 * DEG) * DT
check("frame wait + delay", 0.018 <= first <= 0.026, f"first motion {first * 1e3:.0f} ms "
      "after the command (10 ms frame wait + 8 ms delay + inertia)")

# 6. Random units stay finite and settle near the target
rng = np.random.default_rng(0)
units = [MG90S.sample(rng) for _ in range(40)]
errs, buzz = [], 0
for p in units:
    rig, x = Rig(p, 0.03, 5.0, 0.15), []
    rig.run(30 * DEG, 1.5, log=x)
    tail = np.array(x[-250:]) / DEG
    errs.append(tail.mean() - 30)
    buzz += np.ptp(tail) > 1.0
errs = np.abs(errs)
check("40 random units", np.isfinite(errs).all() and errs.max() < 12,
      f"30 deg step with 30 g at 40 mm: error median {np.median(errs):.1f}, worst {errs.max():.1f} deg; "
      f"{buzz}/40 hunt by more than 1 deg")

# 7. Speed. CPU time, best chunk, so a busy machine does not fail the check.
bank, q, qd, tgt = ServoBank(units[:8], DT), np.zeros(8), np.zeros(8), np.full(8, 0.3)
best = 1e9
for _ in range(60):
    t0 = time.process_time()
    for _ in range(500):
        bank.torque(tgt, q, qd)
    best = min(best, (time.process_time() - t0) / 500 * 1e6)
check("cost", best < 20, f"{best:.1f} us CPU per 8-joint step")

print(f"{len(failed)} failed" if failed else "all passed")
sys.exit(bool(failed))
