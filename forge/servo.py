"""Hobby-servo model for cheap 9 g-class metal-gear servos. SI units, output-shaft side.

Sources, ranges and confidence: research/servo.md. Proof: checks/servo_model.py.
Nominal values are the DATASHEET servo. Real units are usually weaker, so decide a design
on `sample()`, not on the nominal.

Division of labour (do not double count):
  MuJoCo joint: armature, damping, and frictionloss (rewritten every step, see below).
  ServoBank   : command timing, position loop, motor, supply sag, gear play, heat.

Use with MuJoCo (one motor actuator per joint, gear 1, no ctrlrange tighter than stall):
    tau = bank.torque(target, data.qpos[qadr], data.qvel[dadr])
    data.ctrl[:] = tau
    model.dof_frictionloss[dadr] = bank.frictionloss   # gear friction grows with load
    mujoco.mj_step(model, data)
Skipping the frictionloss line makes the servo about 15% too strong.
"""
from dataclasses import dataclass, replace
from math import pi

import numpy as np

KGCM = 0.0980665      # N m per kgf cm
DEG = pi / 180.0
T_REF = 25.0          # C, where R is stated
ALPHA_CU = 0.0039     # copper resistance rise per K
CONTACT = 1e-4        # rad, teeth this close count as touching; without it contact chatters and the horn ratchets


@dataclass(frozen=True)
class ServoParams:
    name: str = "MG90S"
    # datasheet point (net torque it can lift, net no-load speed, both at v_rated)
    v_rated: float = 4.8
    stall_torque: float = 1.8 * KGCM
    no_load_speed: float = 60 * DEG / 0.10
    current_scale: float = 1.0        # real current / the ideal-motor (kt = ke) current
    idle_current: float = 0.008       # A, electronics
    # mechanics
    friction: float = 0.018           # N m, gear + brush Coulomb friction
    load_friction: float = 0.15       # extra friction per N m of motor torque
    bearing_friction: float = 0.002   # N m, left when the teeth are not touching
    damping: float = 0.0008           # N m s/rad, on top of back-EMF
    armature: float = 5e-4            # kg m2, rotor + gears seen at the output
    backlash: float = 1.0 * DEG       # rad, total play
    travel: float = 90 * DEG          # rad, command clamp each side of centre
    # control
    frame_hz: float = 50.0            # PWM frames
    command_delay: float = 0.004      # s, pulse end to new setpoint; must be < one frame
    drive_hz: float = 300.0           # motor drive refresh: digital ~300, analog = 50
    kp: float = 10.0                  # duty per rad of error; full drive at 1/kp rad
    deadband: float = 0.3 * DEG       # rad, each side of the setpoint
    zero_offset: float = 0.0          # rad, horn/pot centring error left after trim
    travel_gain: float = 1.0          # real angle / commanded angle
    # heat: winding -> case -> air
    r_wind_case: float = 25.0         # K/W
    r_case_air: float = 33.0          # K/W
    c_wind: float = 0.5               # J/K
    c_case: float = 8.0               # J/K
    t_max: float = 130.0              # C, winding insulation

    def motor(self):
        """(k, R, i_gain): torque/back-EMF constant at the output, winding+driver
        resistance, and the factor that turns ideal into real current."""
        t_stall = (self.stall_torque + self.friction) / (1 - self.load_friction)
        t_run = (self.friction + self.damping * self.no_load_speed) / (1 - self.load_friction)
        k = self.v_rated * (1 - t_run / t_stall) / self.no_load_speed
        return k, self.v_rated * k / t_stall, self.current_scale

    def stall_current(self, v=None):
        k, r, g = self.motor()
        return g * (self.v_rated if v is None else v) / r + self.idle_current

    def mjcf_joint_attrs(self):
        """Attributes for this servo's <joint>. frictionloss is only the unloaded start value."""
        return {"armature": self.armature, "damping": self.damping,
                "frictionloss": self.friction + self.bearing_friction}

    def sample(self, rng, clone_prob=0.3):
        """One randomised unit. `clone_prob`: chance of a weak counterfeit."""
        u = rng.uniform
        clone = rng.random() < clone_prob
        analog = rng.random() < (0.9 if clone else 0.3)
        return replace(
            self,
            stall_torque=self.stall_torque * (u(0.40, 0.75) if clone else u(0.75, 1.02)),
            no_load_speed=self.no_load_speed * (u(0.65, 0.95) if clone else u(0.80, 1.05)),
            current_scale=u(0.8, 1.4),
            idle_current=u(0.004, 0.015),
            friction=self.friction * u(0.5, 1.9),
            load_friction=u(0.08, 0.25),
            damping=self.damping * u(0.3, 3.0),
            armature=self.armature * u(0.5, 2.5),
            backlash=u(0.5, 3.0) * DEG,
            command_delay=u(0.002, 0.012),
            drive_hz=self.frame_hz if analog else 300.0,
            kp=u(4.0, 9.0) if analog else u(7.0, 25.0),
            deadband=u(0.4, 1.2) * DEG if analog else u(0.1, 0.6) * DEG,
            zero_offset=u(-2.0, 2.0) * DEG,
            travel_gain=u(0.92, 1.05),
            r_wind_case=self.r_wind_case * u(0.6, 1.6),
            r_case_air=self.r_case_air * u(0.7, 1.4),
            c_wind=self.c_wind * u(0.6, 1.6),
            c_case=self.c_case * u(0.7, 1.3),
        )


MG90S = ServoParams()
# TowerPro: 3.1 kgf cm and 0.13 s/60 deg at 5.0 V
MG92B = ServoParams(name="MG92B", v_rated=5.0, stall_torque=3.1 * KGCM,
                    no_load_speed=60 * DEG / 0.13, friction=0.025, armature=8e-4)


class ServoBank:
    """n servos on one supply. Every array is one value per joint; call once per physics step.

    v_source is the open-circuit supply voltage, r_source everything between it and the
    servos (cell, regulator, wire, connector). After each call: tau, frictionloss, current (A drawn from the
    supply), v (bus volts), temperature (winding C), case_temperature, stall_fraction
    (motor torque / rated stall motor torque), duty."""

    HEAT_EVERY = 10  # physics steps per thermal update

    def __init__(self, params_list, dt, v_source=5.0, r_source=0.15, ambient=25.0, frame_phase=0):
        ps = self.params = list(params_list)
        self.n, self.dt, self.v_source, self.r_source = len(ps), dt, v_source, r_source
        self.ambient, self.frame_phase = ambient, frame_phase

        def col(f):
            return np.array([float(f(p)) for p in ps])

        self.k = col(lambda p: p.motor()[0])
        self.R0 = col(lambda p: p.motor()[1])
        self.i_gain = col(lambda p: p.motor()[2])
        self.t_stall = col(lambda p: p.v_rated) * self.k / self.R0
        for f in ("friction", "load_friction", "bearing_friction", "travel", "kp", "deadband",
                  "zero_offset", "travel_gain", "r_wind_case", "r_case_air", "c_wind",
                  "c_case", "t_max"):
            setattr(self, f, col(lambda p: getattr(p, f)))
        self.idle = col(lambda p: p.idle_current)
        self.idle_sum = float(self.idle.sum())
        self.half_play = np.maximum(col(lambda p: p.backlash) / 2, 3 * CONTACT)
        self.touch_at = self.half_play - CONTACT
        self.v_start = self.R0 * self.friction / self.k  # volts to overcome friction
        self.frame_steps = max(1, round(1 / (ps[0].frame_hz * dt)))
        if any(p.frame_hz != ps[0].frame_hz for p in ps):
            raise ValueError("one ServoBank has one PWM frame rate")
        self.delay_steps = np.array([round(p.command_delay / dt) for p in ps])
        self.delays = set(self.delay_steps.tolist())
        if self.delay_steps.max() >= self.frame_steps:
            raise ValueError("command_delay must be shorter than one PWM frame")
        self.drive_steps = np.array([max(1, round(1 / (p.drive_hz * dt))) for p in ps])
        self.drives = set(self.drive_steps.tolist())
        self.reset(np.zeros(self.n))

    def reset(self, q):
        """Start at rest at q, holding q, at ambient temperature."""
        q = np.array(q, dtype=float)
        self.step = 0
        self.setpoint = q.copy()
        self.pending = q.copy()
        self.latched_at = -10**9
        self.duty = np.zeros(self.n)
        self.play = np.zeros(self.n)           # motor-side minus output angle, within +-half_play
        self.temperature = np.full(self.n, self.ambient)
        self.case_temperature = np.full(self.n, self.ambient)
        self.heat = np.zeros(self.n)           # J in the winding since the last thermal update
        self.R = self.R0 * (1 + ALPHA_CU * (self.ambient - T_REF))
        self.k_over_R = self.k / self.R
        self.v = self.v_source
        self._im = self._tm = self.tau = np.zeros(self.n)
        self.frictionloss = self.friction + self.bearing_friction

    def torque(self, target_cmd, q, qd, v_bus=None):
        """Joint torque for this step. v_bus overrides v_source; sag still applies on top."""
        # 1. PWM frame: one shared 50 Hz clock latches the command, each servo acts on it later
        s = self.step
        if (s + self.frame_phase) % self.frame_steps == 0:
            cmd = np.minimum(np.maximum(target_cmd, -self.travel), self.travel)
            self.pending = cmd * self.travel_gain + self.zero_offset
            self.latched_at = s
        since = s - self.latched_at
        if since in self.delays:                 # some servo acts on the command now
            self.setpoint = np.where(self.delay_steps == since, self.pending, self.setpoint)
        self.step = s + 1

        # 2. Position loop: deadband, gain, saturation; duty is held between drive refreshes
        d = self.duty
        if any(s % n == 0 for n in self.drives):
            e = self.setpoint - q
            e = e - np.minimum(np.maximum(e, -self.deadband), self.deadband)
            d = np.minimum(np.maximum(self.kp * e, -1.0), 1.0)
            if len(self.drives) > 1:
                d = np.where(s % self.drive_steps == 0, d, self.duty)
            self.duty = d

        # 3. Supply sag, solved in closed form: V = Vs - r * sum(gain * duty * motor current + idle)
        emf = self.k * qd
        g = d * self.i_gain / self.R
        vs = self.v_source if v_bus is None else v_bus
        r = self.r_source
        v = (vs + r * (float(g.dot(emf)) - self.idle_sum)) / (1 + r * float(g.dot(d)))
        self.v = v = min(max(v, 0.0), vs)

        # 4. Motor: torque falls with speed through back-EMF
        va = d * v
        im = (va - emf) / self.R                 # ideal motor current
        self._im = im
        self._tm = tm = self.k * im

        # 5. Gear play: the motor side runs free until its teeth touch one flank
        free = va - np.minimum(np.maximum(va, -self.v_start), self.v_start)
        h = self.half_play
        play = self.play + (free / self.k - qd) * self.dt
        self.play = play = np.minimum(np.maximum(play, -h), h)
        side = np.trunc(play / self.touch_at)    # +1 / -1 touching, 0 in the gap

        # 6. A flank only pushes. It can push with anything from lo to hi: motor torque
        #    minus friction when lifting, plus friction when being driven back.
        #    MuJoCo gets the middle as torque and the half-width as frictionloss.
        f = self.friction + self.load_friction * np.abs(tm)
        t = tm * side
        lo = np.maximum(t - f, 0.0)
        hi = np.maximum(t + f, 0.0)
        self.frictionloss = np.abs(side) * (hi - lo) * 0.5 + self.bearing_friction
        self.tau = side * (hi + lo) * 0.5

        # 7. Heat
        self.heat = self.heat + im * im
        if self.step % self.HEAT_EVERY == 0:
            self._thermal(self.HEAT_EVERY * self.dt)
        return self.tau

    def _thermal(self, h):
        watts = self.heat / self.HEAT_EVERY * self.R * self.i_gain
        self.heat = np.zeros(self.n)
        to_case = (self.temperature - self.case_temperature) / self.r_wind_case
        to_air = (self.case_temperature - self.ambient) / self.r_case_air
        self.temperature = self.temperature + h * (watts - to_case) / self.c_wind
        self.case_temperature = self.case_temperature + h * (to_case - to_air) / self.c_case
        self.R = self.R0 * (1 + ALPHA_CU * (self.temperature - T_REF))

    @property
    def current(self):
        return np.maximum(self.duty * self._im * self.i_gain, 0.0) + self.idle

    @property
    def stall_fraction(self):
        return np.abs(self._tm) / self.t_stall

    @property
    def overheated(self):
        return self.temperature > self.t_max
