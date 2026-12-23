// forge/servo.py, ServoParams and ServoBank, line by line. checks/app_servo_parity.mjs proves both give the same numbers.
const KGCM = 0.0980665, DEG = Math.PI / 180, T_REF = 25.0, ALPHA_CU = 0.0039, CONTACT = 1e-4;
export const rint = x => { const r = Math.round(x); return Math.abs(x % 1) === 0.5 && r % 2 ? r - 1 : r; };   // Python's round

export const BASE = {name: 'MG90S', v_rated: 4.8, stall_torque: 1.8 * KGCM, no_load_speed: 60 * DEG / 0.10, current_scale: 1.0, idle_current: 0.008,
  friction: 0.018, load_friction: 0.15, bearing_friction: 0.002, damping: 0.0008, armature: 5e-4, backlash: 1.0 * DEG, travel: 90 * DEG,
  frame_hz: 50.0, command_delay: 0.004, drive_hz: 300.0, kp: 10.0, deadband: 0.3 * DEG, zero_offset: 0.0, travel_gain: 1.0,
  r_wind_case: 25.0, r_case_air: 33.0, c_wind: 0.5, c_case: 8.0, t_max: 130.0};
export const PARTS = {mg90s: BASE, mg92b: {...BASE, name: 'MG92B', v_rated: 5.0, stall_torque: 3.1 * KGCM, no_load_speed: 60 * DEG / 0.13, friction: 0.025, armature: 8e-4}};

export function motor(p) {
  const t_stall = (p.stall_torque + p.friction) / (1 - p.load_friction);
  const t_run = (p.friction + p.damping * p.no_load_speed) / (1 - p.load_friction);
  const k = p.v_rated * (1 - t_run / t_stall) / p.no_load_speed;
  return [k, p.v_rated * k / t_stall, p.current_scale];
}

export class ServoBank {
  static HEAT_EVERY = 10;
  constructor(params, dt, {v_source = 5.0, r_source = 0.15, ambient = 25.0, frame_phase = 0} = {}) {
    const ps = this.params = params, col = f => Float64Array.from(ps, f); this.n = ps.length;
    Object.assign(this, {dt, v_source, r_source, ambient, frame_phase});
    this.k = col(p => motor(p)[0]); this.R0 = col(p => motor(p)[1]); this.i_gain = col(p => motor(p)[2]);
    this.t_stall = col((p, i) => p.v_rated * this.k[i] / this.R0[i]);
    for (const f of ['friction', 'load_friction', 'bearing_friction', 'travel', 'kp', 'deadband', 'zero_offset', 'travel_gain', 'r_wind_case', 'r_case_air', 'c_wind', 'c_case', 't_max']) this[f] = col(p => p[f]);
    this.idle = col(p => p.idle_current); this.idle_sum = this.idle.reduce((a, b) => a + b, 0);
    this.half_play = col(p => Math.max(p.backlash / 2, 3 * CONTACT));
    this.touch_at = this.half_play.map(h => h - CONTACT);
    this.v_start = col((p, i) => this.R0[i] * p.friction / this.k[i]);
    this.frame_steps = Math.max(1, rint(1 / ((ps[0]?.frame_hz ?? 50) * dt)));
    if (ps.some(p => p.frame_hz !== ps[0].frame_hz)) throw new Error('one ServoBank has one PWM frame rate');
    this.delay_steps = ps.map(p => rint(p.command_delay / dt));
    if (Math.max(0, ...this.delay_steps) >= this.frame_steps) throw new Error('command_delay must be shorter than one PWM frame');
    this.drive_steps = ps.map(p => Math.max(1, rint(1 / (p.drive_hz * dt))));
    this.reset(new Float64Array(this.n));
  }
  reset(q) {
    const z = () => new Float64Array(this.n), fill = v => z().fill(v);
    this.step = 0; this.setpoint = Float64Array.from(q); this.pending = Float64Array.from(q); this.latched_at = -1e9;
    this.duty = z(); this.play = z(); this.temperature = fill(this.ambient); this.case_temperature = fill(this.ambient); this.heat = z();
    this.R = this.R0.map(r => r * (1 + ALPHA_CU * (this.ambient - T_REF))); this.v = this.v_source;
    this._im = z(); this._tm = z(); this.tau = z(); this.frictionloss = this.friction.map((f, i) => f + this.bearing_friction[i]);
  }
  torque(target, q, qd, v_bus) {
    const n = this.n, s = this.step, r = this.r_source, vs = v_bus ?? this.v_source;
    // 1. PWM frame: one shared 50 Hz clock latches the command, each servo acts on it later
    if ((s + this.frame_phase) % this.frame_steps === 0) {
      for (let i = 0; i < n; i++) this.pending[i] = Math.min(Math.max(target[i], -this.travel[i]), this.travel[i]) * this.travel_gain[i] + this.zero_offset[i];
      this.latched_at = s;
    }
    const since = s - this.latched_at;
    if (since < this.frame_steps) for (let i = 0; i < n; i++) if (this.delay_steps[i] === since) this.setpoint[i] = this.pending[i];
    this.step = s + 1;
    // 2. Position loop: deadband, gain, saturation; duty is held between drive refreshes
    let ge = 0, gd = 0;
    for (let i = 0; i < n; i++) {
      let e = this.setpoint[i] - q[i]; e -= Math.min(Math.max(e, -this.deadband[i]), this.deadband[i]);
      if (s % this.drive_steps[i] === 0) this.duty[i] = Math.min(Math.max(this.kp[i] * e, -1), 1);
      const g = this.duty[i] * this.i_gain[i] / this.R[i]; ge += g * (this.k[i] * qd[i]); gd += g * this.duty[i];
    }
    // 3. Supply sag, solved in closed form
    this.v = Math.min(Math.max((vs + r * (ge - this.idle_sum)) / (1 + r * gd), 0), vs);
    for (let i = 0; i < n; i++) {
      // 4. Motor: torque falls with speed through back-EMF
      const k = this.k[i], va = this.duty[i] * this.v, im = (va - k * qd[i]) / this.R[i], tm = k * im; this._im[i] = im; this._tm[i] = tm;
      // 5. Gear play: the motor side runs free until its teeth touch one flank
      const free = va - Math.min(Math.max(va, -this.v_start[i]), this.v_start[i]), h = this.half_play[i];
      const play = this.play[i] = Math.min(Math.max(this.play[i] + (free / k - qd[i]) * this.dt, -h), h), side = Math.trunc(play / this.touch_at[i]);
      // 6. A flank only pushes: MuJoCo gets the middle as torque and the half-width as frictionloss
      const f = this.friction[i] + this.load_friction[i] * Math.abs(tm), t = tm * side, lo = Math.max(t - f, 0), hi = Math.max(t + f, 0);
      this.frictionloss[i] = Math.abs(side) * (hi - lo) * 0.5 + this.bearing_friction[i]; this.tau[i] = side * (hi + lo) * 0.5;
      // 7. Heat
      this.heat[i] += im * im;
    }
    if (this.step % ServoBank.HEAT_EVERY === 0) this._thermal(ServoBank.HEAT_EVERY * this.dt);
    return this.tau;
  }
  _thermal(h) {
    for (let i = 0; i < this.n; i++) {
      const watts = this.heat[i] / ServoBank.HEAT_EVERY * this.R[i] * this.i_gain[i]; this.heat[i] = 0;
      const to_case = (this.temperature[i] - this.case_temperature[i]) / this.r_wind_case[i], to_air = (this.case_temperature[i] - this.ambient) / this.r_case_air[i];
      this.temperature[i] += h * (watts - to_case) / this.c_wind[i]; this.case_temperature[i] += h * (to_case - to_air) / this.c_case[i];
      this.R[i] = this.R0[i] * (1 + ALPHA_CU * (this.temperature[i] - T_REF));
    }
  }
  current(i) { return Math.max(this.duty[i] * this._im[i] * this.i_gain[i], 0) + this.idle[i]; }
  load(i) { return Math.abs(this._tm[i]) / this.t_stall[i]; }
}
