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

/** For legs with three joints: the foot is led along a line on the floor and the joints follow (foot_targets in forge/train.py). vx in m/s, wz in rad/s. */
export function footTargets(p, offs, phase, vx, wz, legs, neutral, k) {
  const q = Array.from(neutral), {duty} = p, half = p.reach * duty / p.freq / 2, top = .03, fx = [1, 1, -1, -1], sy = [1, -1, 1, -1], V = sy.map((s, i) => [vx - wz * s * (k.hip_y + k.d), wz * fx[i] * k.hip_x]);
  const act = Math.min(1, Math.max(...V.map(v => Math.hypot(...v))) / .03), H0 = k.l1 * Math.cos(k.a) + k.l2 * Math.cos(k.b);
  for (let i = 0; i < 4; i++) {
    const a = mod(phase + offs[i], 1), s = a < duty ? 1 - 2 * a / duty : -Math.cos(PI * (a - duty) / (1 - duty)), b = mod(a + p.lead, 1), up = act * (b < duty ? -p.press * Math.sin(PI * b / duty) : p.lift * Math.sin(PI * (b - duty) / (1 - duty)));
    const x = (i < 2 ? p.x_f : p.x_r) + s * clamp(V[i][0] * half, -top, top), Y = k.d + p.width + sy[i] * (s * clamp(V[i][1] * half, -top, top) + act * p.sway * Math.sin(2 * PI * phase)), H = H0 + p.height + fx[i] * p.pitch - up;
    const h = Math.sqrt(Math.max(Y * Y + H * H - k.d * k.d, 1e-6)), c = clamp((x * x + h * h - k.l1 ** 2 - k.l2 ** 2) / (2 * k.l1 * k.l2), -1, .9998), K = Math.acos(c);
    q[legs.roll[i]] += Math.atan2(Y, H) - Math.atan2(k.d, h); q[legs.swing[i]] += Math.atan2(x, h) - Math.atan2(k.l2 * Math.sin(K), k.l1 + k.l2 * c) + k.a; q[legs.lift[i]] += K - k.a - k.b;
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
    out[(p0[0] > 0 ? 'F' : 'R') + (p0[1] > 0 ? 'L' : 'R')] = {swing, lift, roll: ch.find(k => k !== swing && k !== lift), swing_sign: move(swing, .15)[0] - move(swing, -.15)[0] > 0 ? 1 : -1, lift_sign: move(lift, .6)[2] > move(lift, -.6)[2] ? 1 : -1, pos: p0};
  });
  if (!LEGS.every(k => out[k])) return null; const L = LEGS.map(k => out[k]);
  return {swing: L.map(l => l.swing), roll: L.map(l => l.roll), lift: L.map(l => l.lift), swing_sign: L.map(l => l.swing_sign), lift_sign: L.map(l => l.lift_sign), half_track: L.reduce((s, l) => s + Math.abs(l.pos[1]), 0) / 4};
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
    let q = d.ik ? footTargets(d.gait, d.leg_phase, this.phase, v, w, this.legs, this.neutral, d.ik) : gaitTargets(d.gait, d.leg_phase, this.phase, gain, this.legs, this.neutral);
    if (a) q = q.map((x, i) => x + (d.residual_rad ?? .3) * a[i]);
    const idle = !cmd.v && !cmd.w; this.phase = idle ? 0 : mod(this.phase + d.gait.freq * dt, 1);
    return q.map((x, i) => clamp(x, ...d.limits[i]));
  }
}

/** A machine's own key poses, as its firmware plays them. Frames are [{q: {joint: rad}, t: seconds}]. What the keys do not
    cover (turning, going back) is handed to the plain gait. */
export class KeyWalker {
  constructor(tracks, joints, stand, other) { this.tracks = tracks; this.j = joints; this.stand = stand; this.other = other; this.kind = 'keys'; this.reset(); }
  reset() { this.k = 0; this.left = 0; this.was = null; this.intro = false; this.q = [...this.stand]; this.other?.reset(); }
  tick(cmd, grav, gyro) {
    const T = this.tracks, pick = Math.abs(cmd.w) > Math.abs(cmd.v) * .5 ? (cmd.w > 0 ? T.left : T.right) : cmd.v > 0 ? T.forward : cmd.v < 0 ? T.back : null;
    if (!pick?.length) { this.was = null; if ((cmd.v || cmd.w) && this.other) return this.other.tick(cmd, grav, gyro); this.other?.reset(); this.q = [...this.stand]; return this.q; }
    if (this.was !== pick) { this.was = pick; this.k = 0; this.left = 0; this.intro = pick === T.forward && !!T.start?.length; }
    while (this.left < 1e-9) { const F = this.intro ? T.start : pick, f = F[this.k]; this.j.forEach((n, i) => { if (f.q[n] != null) this.q[i] = f.q[n]; }); this.left += f.t; if (++this.k >= F.length) { this.k = 0; this.intro = false; } }
    this.left -= .02; return this.q;
  }
}

/** Accept the ways a machine may write its gait down; null when there is none. joints are the machine's Joint records. */
export function readGait(g, joints) {
  if (!g || typeof g !== 'object') return null; const by = new Map(joints.map(j => [j.name, j])), rad = (n, deg) => (deg - (by.get(n).centre_deg ?? 90)) * PI / 180 * (by.get(n).sign || 1);
  if (Array.isArray(g.loop)) {          // firmware groups: [[joint, servo degrees], ...]; a short wait after each channel, a long one after each group
    const one = (g.servo_ms ?? 0) / 1000, all = (g.frame_ms ?? 100) / 1000;
    const play = groups => groups.flatMap(G => { const f = G.filter(([n]) => by.has(n)).map(([n, d]) => ({q: {[n]: rad(n, d)}, t: one})); if (f.length) f[f.length - 1].t += all; else f.push({q: {}, t: all}); return f; });
    const forward = play(g.loop); return forward.some(f => f.t > 0) ? {start: play(g.start || []), forward} : null;
  }
  const frames = x => { const L = Array.isArray(x) ? x : x?.frames; return Array.isArray(L) && L.length && L.every(f => f?.q) ? L.map(f => ({q: f.q, t: Math.max(f.t ?? (f.ms ?? g.frame_ms ?? 100) / 1000, .02)})) : null; };
  const forward = frames(g.forward || g.walk || g); return forward && {forward, back: frames(g.back), left: frames(g.left), right: frames(g.right)};
}
