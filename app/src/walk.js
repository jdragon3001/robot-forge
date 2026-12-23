// The gait and controller of forge/train.py (gait_targets, _find_legs, Controller.act), for one robot.
export const LEGS = ['FL', 'FR', 'RL', 'RR'], PHASES = {trot: [0, .5, .5, 0], walk: [0, .5, .75, .25], crawl: [0, .5, .75, .25], bound: [0, 0, .5, .5]};
export const START = {freq: 1.6, duty: .6, sweep_f: .35, sweep_r: .35, lift_f: .5, lift_r: .5, swing_off_f: 0, swing_off_r: 0, lift_off_f: .1, lift_off_r: .1, lift_lead: 0, press: 0};
const mod = (a, b) => ((a % b) + b) % b, clamp = (x, a, b) => Math.min(Math.max(x, a), b), PI = Math.PI;

export function gaitTargets(p, offs, phase, gain, legs, neutral) {
  const q = Array.from(neutral), duty = p.duty, act = Math.min(1, 4 * Math.max(...gain.map(Math.abs)));
  for (let i = 0; i < 4; i++) {
    const e = i < 2 ? '_f' : '_r', a = mod(phase + offs[i], 1), sweep = a < duty ? 1 - 2 * a / duty : -Math.cos(PI * (a - duty) / (1 - duty));
    const b = mod(a + p.lift_lead, 1), lift = b < duty ? -p.press * Math.sin(PI * b / duty) : p['lift' + e] * Math.sin(PI * (b - duty) / (1 - duty));
    q[legs.swing[i]] += legs.swing_sign[i] * (p['sweep' + e] * gain[i] * sweep + p['swing_off' + e]);
    q[legs.lift[i]] += legs.lift_sign[i] * (lift * act + p['lift_off' + e]);
  }
  return q;
}

export function net(layers, mean, std, obs) {
  let x = obs.map((o, i) => (o - mean[i]) / std[i]);
  layers.forEach((L, n) => { x = L.W.map((row, r) => { let s = L.b[r]; for (let c = 0; c < row.length; c++) s += row[c] * x[c]; return n < layers.length - 1 ? Math.tanh(s) : clamp(s, -1, 1); }); });
  return x;
}

/** foot(q, k) gives the position of foot k; chain[k] lists the joints from that foot up to the body. */
export function findLegs(neutral, limits, feet, chain, foot) {
  const out = {};
  feet.forEach((_, f) => {
    const p0 = foot(neutral, f), move = (k, dq) => { const q = Array.from(neutral); q[k] = clamp(q[k] + dq, ...limits[k]); return foot(q, f).map((x, i) => x - p0[i]); };
    const ch = chain[f]; if (ch.length < 2) return; const lift = ch[0], reach = k => Math.abs(move(k, .1)[0]) + Math.abs(move(k, -.1)[0]);
    const swing = ch.slice(1).reduce((a, b) => reach(b) > reach(a) ? b : a);
    out[(p0[0] > 0 ? 'F' : 'R') + (p0[1] > 0 ? 'L' : 'R')] = {swing, lift, swing_sign: move(swing, .15)[0] - move(swing, -.15)[0] > 0 ? 1 : -1, lift_sign: move(lift, .6)[2] > move(lift, -.6)[2] ? 1 : -1, pos: p0};
  });
  if (!LEGS.every(k => out[k])) return null; const L = LEGS.map(k => out[k]);
  return {swing: L.map(l => l.swing), lift: L.map(l => l.lift), swing_sign: L.map(l => l.swing_sign), lift_sign: L.map(l => l.lift_sign), half_track: L.reduce((s, l) => s + Math.abs(l.pos[1]), 0) / 4};
}

/** Learned or plain gait. tick() runs at 50 Hz and returns joint targets. */
export class GaitWalker {
  constructor(d, legs) { this.d = d; this.legs = legs; this.neutral = d.neutral; this.reset(); this.kind = d.layers ? 'learned' : d.untrained ? 'untrained' : 'tuned'; }
  reset() { this.phase = 0; this.head = 0; this.last = this.neutral.map(() => 0); }
  tick(cmd, grav, gyro) {
    const d = this.d, dt = 1 / (d.ctrl_hz || 50), turning = Math.abs(cmd.w) > .02; let w = cmd.w;
    if (turning || !cmd.v) this.head = 0; else { this.head += gyro[2] * dt; w = clamp(-(d.yaw_hold || 0) * this.head, -1, 1); }
    const v = cmd.v * d.v_ref; let a = null;
    if (d.layers) a = this.last = net(d.layers, d.obs_mean, d.obs_std, [...grav, ...gyro.map(x => x * .2), ...this.last, Math.sin(2 * PI * this.phase), Math.cos(2 * PI * this.phase), v / d.v_ref, w * .5].map(x => clamp(x, -10, 10)));
    const gain = [1, -1, 1, -1].map(s => clamp(v / d.v_ref - s * w * this.legs.half_track / d.v_ref, -1.4, 1.4));
    let q = gaitTargets(d.gait, d.leg_phase, this.phase, gain, this.legs, this.neutral);
    if (a) q = q.map((x, i) => x + (d.residual_rad ?? .3) * a[i]);
    const idle = !cmd.v && !cmd.w; this.phase = idle ? 0 : mod(this.phase + d.gait.freq * dt, 1);
    return q.map((x, i) => clamp(x, ...d.limits[i]));
  }
}

/** A machine's own key poses, as its firmware plays them. frames: [{q: {joint: rad}, t: seconds to hold}] per direction. */
export class KeyWalker {
  constructor(tracks, joints, stand) { this.tracks = tracks; this.j = joints; this.stand = stand; this.kind = 'keys'; this.reset(); }
  reset() { this.k = 0; this.left = 0; this.was = null; this.q = [...this.stand]; }
  tick(cmd) {
    const T = this.tracks, pick = Math.abs(cmd.w) > Math.abs(cmd.v) ? (cmd.w > 0 ? T.left : T.right) : cmd.v > 0 ? T.forward : cmd.v < 0 ? T.back || T.forward : null, flip = cmd.v < 0 && !T.back;
    if (!pick?.length) { this.was = null; this.q = [...this.stand]; return this.q; }
    if (this.was !== pick) { this.was = pick; this.k = 0; this.left = 0; }
    if (this.left <= 0) { const f = pick[flip ? pick.length - 1 - this.k : this.k]; this.j.forEach((n, i) => { if (f.q[n] != null) this.q[i] = f.q[n]; }); this.left = f.t; this.k = (this.k + 1) % pick.length; }
    this.left -= .02; return this.q;
  }
}

/** Accept the ways a machine may write its gait down; null when there is none. */
export function readGait(g, joints) {
  if (!g || typeof g !== 'object') return null;
  const frames = x => {
    const list = Array.isArray(x) ? x : x?.frames || x?.keyframes || x?.keys; if (!Array.isArray(list) || !list.length) return null;
    const names = x?.joints || g.joints || joints, dt = (x?.frame_ms ?? g.frame_ms ?? (x?.dt ?? g.dt ?? .1) * 1000) / 1000;
    return list.map(f => {
      const src = Array.isArray(f) ? f : f.q ?? f.pose ?? f.joints ?? f, q = Array.isArray(src) ? Object.fromEntries(src.map((v, i) => [names[i], v])) : Object.fromEntries(Object.entries(src).filter(([k]) => joints.includes(k)));
      return {q, t: f.hold ?? f.hold_s ?? (f.ms != null ? f.ms / 1000 : f.hold_ms != null ? f.hold_ms / 1000 : f.dt ?? dt)};
    });
  };
  const pick = (...ks) => { for (const k of ks) { const f = g[k] && frames(g[k]); if (f) return f; } return null; };
  const forward = pick('forward', 'walk', 'fwd') || frames(g); if (!forward) return null;
  return {forward, back: pick('back', 'backward', 'reverse'), left: pick('left', 'turn_left'), right: pick('right', 'turn_right')};
}
