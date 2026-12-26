// MuJoCo, compiled to WebAssembly, runs the same robot.xml that the Python checks run.
import * as THREE from 'three';
import loadMujoco from '@mujoco/mujoco';
import {ServoBank, PARTS, BASE} from './servo.js';
import {GaitWalker, KeyWalker, findLegs, readGait, START, PHASES} from './walk.js';
let MJ = null;
export const engine = opts => MJ ??= loadMujoco(opts);
const clamp = (x, a, b) => Math.min(Math.max(x, a), b), BALLS = 4, BALL_R = .02, BALL_M = .03, WALL = [[0, -1], [0, 0], [0, 1], [1, -.5], [1, .5], [2, 0]];          // toy blocks: [row, place in the row]

export class Sim {
  static async make(machine, opts) { const mj = await engine(opts); return new Sim(mj, machine); }
  constructor(mj, machine) {
    this.mj = mj; this.machine = machine; const meta = this.meta = machine.robot || {}, D = machine.data;
    const balls = Array.from({length: BALLS}, (_, i) => `<body name="ball${i}" pos="${40 + i} 0 5" gravcomp="1"><freejoint name="ballj${i}"/><geom name="ballg${i}" type="sphere" size="${BALL_R}" mass="${BALL_M}" contype="6" conaffinity="6" condim="4" friction="0.6 0.004 0.0002" solref="0.012 0.45"/></body>`).join('\n');
    const s = this.block = clamp(machine.R * .15, .009, .02), walks = machine.robot?.feet?.length === 4, blocks = walks ? WALL.map((_, i) => `<body name="block${i}" pos="${50 + i} 0 5"><freejoint name="blockj${i}"/><geom type="box" size="${s} ${s} ${s}" density="260" contype="6" conaffinity="6" condim="4" friction="0.55 0.003 0.0001"/></body>`).join('\n') : '';
    this.desk = D.meta?.edge_eyes ? {x: .6, y: .35, h: .7} : null; let xml = machine.xml; if (this.desk) { const K = this.desk; xml = xml.replace(/<geom name="floor" type="plane" size="[^"]*"([^>]*)\/>/, (_, r) => `<geom name="floor" type="box" size="${K.x} ${K.y} .02" pos="0 0 -.02"${r}/><geom name="ground" type="plane" size="20 20 .1" pos="0 0 ${-K.h}"${r}/>`); }          // this one looks out for the edge of the desk, so it gets a desk
    const m = this.m = mj.MjModel.from_xml_string(xml.replace('</worldbody>', balls + blocks + '\n</worldbody>')); if (!m) throw new Error('MuJoCo could not read robot.xml');
    const d = this.d = new mj.MjData(m), O = mj.mjtObj, id = (t, n) => mj.mj_name2id(m, t.value ?? t, n); this.id = id; this.O = O;
    this.dt = m.opt.timestep; this.sub = Math.max(1, Math.round(.02 / this.dt));
    this.links = [...machine.links.keys()].map(n => [n, id(O.mjOBJ_BODY, n)]).filter(x => x[1] > 0); this.root = id(O.mjOBJ_BODY, machine.rootLink);
    const rj = id(O.mjOBJ_JOINT, 'root'); this.free = rj >= 0; this.rq = this.free ? m.jnt_qposadr[rj] : -1; this.rv = this.free ? m.jnt_dofadr[rj] : -1;
    this.names = meta.joints || machine.joints.map(j => j.name); const byJ = new Map(machine.joints.map(j => [j.name, j])), jid = this.names.map(n => id(O.mjOBJ_JOINT, n));
    this.qa = jid.map(i => m.jnt_qposadr[i]); this.va = jid.map(i => m.jnt_dofadr[i]); this.lim = this.names.map((n, i) => [meta.lo?.[i] ?? byJ.get(n)?.lo ?? -1.5, meta.hi?.[i] ?? byJ.get(n)?.hi ?? 1.5]);
    this.stand = this.names.map((n, i) => meta.stand?.[i] ?? machine.stand[n] ?? 0);
    this.act = (meta.actuated || machine.joints.filter(j => j.servo).map(j => j.name)); this.ai = this.act.map(n => this.names.indexOf(n)); this.mi = this.act.map(n => id(O.mjOBJ_ACTUATOR, 'm_' + n));
    const sup = meta.supply || D.supply || {}; this.v0 = sup.v_bus || 5; this.bank = new ServoBank(this.act.map(n => PARTS[byJ.get(n)?.part] || BASE), this.dt, {v_source: this.v0, r_source: sup.r_source ?? .15});
    this.floor = id(O.mjOBJ_GEOM, 'floor'); this.feet = (meta.feet || []).map(n => id(O.mjOBJ_GEOM, n)); this.mass = 0; for (const [, b] of this.links) this.mass += m.body_mass[b]; this.weight = this.mass * 9.81; this.bj = Array.from({length: BALLS}, (_, i) => [id(O.mjOBJ_JOINT, 'ballj' + i), id(O.mjOBJ_BODY, 'ball' + i)]); this.kj = walks ? WALL.map((_, i) => [id(O.mjOBJ_JOINT, 'blockj' + i), id(O.mjOBJ_BODY, 'block' + i)]) : [];
    this.mu0 = this.feet.length ? m.geom_friction[this.feet[0] * 3] : .8; this.mu = this.mu0; this.slope = 0; this.z0 = machine.origin.get(machine.rootLink).z + machine.standZ(machine.fk(machine.stand)) ;
    this.cmd = {v: 0, w: 0}; this.want = {v: 0, w: 0}; this.poseT = null; this.hold = null; this.hist = []; this.acc = 0; this.nextBall = 0; this.balls = Array(BALLS).fill(false);
    this.walker = this.makeWalker(); this.reset();
  }
  makeWalker() {
    if (!this.free || this.feet.length !== 4) return null; const M = this.machine, p = M.policy;
    const keys = !p && readGait(M.data.gait, M.joints);
    let d = p?.format?.startsWith('robot-forge/walk') ? p : {untrained: true, neutral: this.stand, limits: this.lim, gait: {...START, freq: 1.5, sweep_f: .28, sweep_r: .28}, leg_phase: PHASES.trot, v_ref: .1, ctrl_hz: 50, yaw_hold: 2};
    if (d.joints && d.joints.join() !== this.names.join()) { console.warn('policy joints differ from the model, using the plain gait'); return null; }
    const {m, d: dat, mj} = this, chain = this.feet.map(g => { const out = []; let b = m.geom_bodyid[g]; while (b > 0 && b !== this.root) { this.names.forEach((_, k) => { if (m.jnt_bodyid[this.id(this.O.mjOBJ_JOINT, this.names[k])] === b) out.push(k); }); b = m.body_parentid[b]; } return out; });
    const foot = (q, f) => { mj.mj_resetData(m, dat); q.forEach((v, i) => { dat.qpos[this.qa[i]] = v; }); dat.qpos.set([0, 0, this.z0, 1, 0, 0, 0], this.rq); mj.mj_kinematics(m, dat); return [0, 1, 2].map(i => dat.geom_xpos[this.feet[f] * 3 + i]); };
    const legs = findLegs(d.neutral, d.limits, this.feet, chain, foot); const plain = legs && new GaitWalker(d, legs); return keys ? new KeyWalker(keys, this.names, this.stand, plain) : plain;
  }
  reset(at) {
    const {m, d, mj} = this, x = at?.x || 0, y = at?.y || 0, yaw = at?.yaw || 0; mj.mj_resetData(m, d); this.hold = null; this.want = {v: 0, w: 0}; this.cmd = {v: 0, w: 0}; this.poseT = null;
    this.edge = null; this.seen = 0; this.walker?.reset(); const start = this.walker ? this.walker.tick({v: 0, w: 0}, [0, 0, -1], [0, 0, 0]) : this.stand; this.walker?.reset(); this.targets = [...start];
    start.forEach((v, i) => { d.qpos[this.qa[i]] = v; }); if (this.free) d.qpos.set([x, y, this.z0 + .002, Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)], this.rq);
    this.bank.reset(this.ai.map(i => start[i])); for (let i = 0; i < BALLS; i++) this.park(i); this.balls.fill(false); this.kj.forEach(([j], i) => { const [row, k] = WALL[i], s = this.block, a = this.desk ? .36 : this.machine.R * 2.05, b = k * 2.12 * s, c = Math.cos(yaw), n = Math.sin(yaw); d.qpos.set([x + a * c - b * n, y + a * n + b * c, s * (1 + 2 * row) + .0003, Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)], m.jnt_qposadr[j]); }); mj.mj_forward(m, d); this.n = 0; this.t = 0; this.fell = 0; this.acc = 0; this.hist.length = 0; this.hit = 0; this.now = this.snap(); this.was = this.now; this.speed = this.act.map(() => 0);
  }
  park(i) { const [j, b] = this.bj[i], q = this.m.jnt_qposadr[j]; this.d.qpos.set([40 + i, 0, 5, 1, 0, 0, 0], q); this.d.qvel.fill(0, this.m.jnt_dofadr[j], this.m.jnt_dofadr[j] + 6); this.m.body_gravcomp[b] = 1; }
  throwBall(p, v) { const i = this.nextBall; this.nextBall = (i + 1) % BALLS; const [j, b] = this.bj[i], q = this.m.jnt_qposadr[j], a = this.m.jnt_dofadr[j]; this.d.qpos.set([p.x, p.y, p.z, 1, 0, 0, 0], q); this.d.qvel.set([v.x, v.y, v.z, 0, 6, 0], a); this.m.body_gravcomp[b] = 0; this.balls[i] = true; this.mj.mj_forward(this.m, this.d); this.now = this.snap(); this.was = this.now; return i; }
  setFriction(mu) {                                           // the floor meets feet, hulls and pads: the larger of the two numbers counts, so every one is set
    this.mu = mu; const F = this.m.geom_friction, own = this.own0 ||= Float64Array.from(F), foot = new Set([this.floor, ...this.feet]); for (let g = 0; g < this.m.ngeom; g++) if (foot.has(g)) F[g * 3] = mu; else if (this.m.geom_contype[g] & 2) F[g * 3] = Math.min(own[g * 3], mu);
  }
  /** The four sensors that look down past the feet, and what forge's firmware does when one sees no desk (brain_tick in firmware/robot/brain.h). */
  edges() {
    const E = this.machine.data.meta.edge_eyes, o = this.machine.origin.get(this.machine.rootLink), q = this.quat(this.root), p = this.pos(this.root), K = this.desk; let bits = 0;
    ['fl', 'fr', 'rl', 'rr'].forEach((n, i) => { const a = new THREE.Vector3(...E[n][0]).multiplyScalar(.001).sub(o).applyQuaternion(q).add(p), r = new THREE.Vector3(...E[n][1]).applyQuaternion(q), t = -a.z / r.z; if (r.z > -1e-3 || t > .2 || t < 0 || Math.abs(a.x + t * r.x) > K.x || Math.abs(a.y + t * r.y) > K.y) bits |= 1 << i; }); return bits;
  }
  guard(want) {
    const s = this.edge ||= {n: [0, 0, 0, 0], away: 0, spin: 0, left: 0}, bits = this.edges(); let seen = 0; s.n = s.n.map((n, i) => bits >> i & 1 ? n + 1 : 0); s.n.forEach((n, i) => { if (n > 1) seen |= 1 << i; }); this.seen = seen;
    const f = !!(seen & 3), r = !!(seen & 12), side = (seen & 5 ? 1 : 0) - (seen & 10 ? 1 : 0); if (f && r) { s.left = 0; return {v: 0, w: 0, hurry: 1}; }
    if ((f || r) && (want.v || want.w || this.cmd.v || this.cmd.w)) { s.away = f ? -1 : 1; s.spin = f ? -side : side; s.left = 40; }
    if (s.left > 0) { s.left--; if (want.v * s.away <= 0 || want.w) return {v: s.spin ? 0 : s.away, w: s.spin * .8, hurry: 3}; } return {...want, hurry: 1};
  }
  setSlope(deg) { this.slope = deg; const a = deg * Math.PI / 180; this.g = [-9.81 * Math.sin(a), 0, -9.81 * Math.cos(a)]; this.m.opt.gravity.set(this.g); }
  setPose(name) { const p = this.machine.data.poses?.[name]; this.poseT = p ? this.names.map((n, i) => clamp(p[n] ?? this.stand[i], ...this.lim[i])) : null; this.poseName = p ? name : null; }
  nudge(i, v) { this.poseT ??= [...this.targets]; this.poseT[i] = clamp(v, ...this.lim[i]); }

  quat(b) { const q = this.d.xquat, i = b * 4; return new THREE.Quaternion(q[i + 1], q[i + 2], q[i + 3], q[i]); }
  pos(b) { const p = this.d.xpos, i = b * 3; return new THREE.Vector3(p[i], p[i + 1], p[i + 2]); }
  snap() { const o = new Map(); for (const [n, b] of this.links) o.set(n, {p: this.pos(b), q: this.quat(b)}); this.bj.forEach(([, b], i) => o.set('ball' + i, {p: this.pos(b), q: this.quat(b)})); this.kj.forEach(([, b], i) => o.set('block' + i, {p: this.pos(b), q: this.quat(b)})); return o; }
  /** Between two physics steps, for slow motion. */
  view() { const a = clamp(this.acc / this.dt, 0, 1), o = new Map(); for (const [n, x] of this.now) { const w = this.was.get(n); o.set(n, {p: w.p.clone().lerp(x.p, a), q: w.q.clone().slerp(x.q, a)}); } return o; }

  control() {
    const {d, bank} = this, ease = (a, b, k) => Math.abs(b - a) < k ? b : a + Math.sign(b - a) * k, go = this.desk ? this.guard(this.want) : {...this.want, hurry: 1}; this.cmd.v = ease(this.cmd.v, go.v, .06 * go.hurry); this.cmd.w = ease(this.cmd.w, go.w, .12 * go.hurry);
    const moving = this.cmd.v || this.cmd.w; if (this.want.v || this.want.w) { this.poseT = null; this.poseName = null; } let t = this.stand, up = 1;
    if (this.free) { const q = this.quat(this.root).invert(), g = new THREE.Vector3(...(this.g || [0, 0, -9.81])).normalize().applyQuaternion(q), w = d.qvel; up = new THREE.Vector3(0, 0, 1).applyQuaternion(this.quat(this.root)).z; this.fell = up < .5 ? this.fell + .02 : 0; if (this.walker) t = this.walker.tick(this.fell > .1 ? {v: 0, w: 0} : this.cmd, [g.x, g.y, g.z], [w[this.rv + 3], w[this.rv + 4], w[this.rv + 5]]); }
    const posing = this.poseT && !moving; if (posing) t = this.poseT; const rate = posing || (this.walker?.kind !== 'keys' && !moving) ? .07 : 9; this.targets = t.map((x, i) => ease(this.targets[i], clamp(x, ...this.lim[i]), rate));
    let load = 0, amp = 0, hot = 0, mean = 0; const n = bank.n; for (let i = 0; i < n; i++) { const l = this.peak?.[i] ?? 0; load = Math.max(load, l); mean += l / n; amp += bank.current(i); hot = Math.max(hot, bank.temperature[i]); } const loads = this.loads = this.peak || Array(n).fill(0); this.peak = Array(n).fill(0);
    this.hist.push({t: this.t, loads, load, mean, amp, hot, v: bank.v}); if (this.hist.length > 600) this.hist.shift();
  }
  step() {
    const {m, d, mj, bank} = this; if (this.n % this.sub === 0) this.control();
    const q = this.ai.map(i => d.qpos[this.qa[i]]), qd = this.speed = this.ai.map(i => d.qvel[this.va[i]]), tau = bank.torque(this.ai.map(i => this.targets[i]), q, qd);
    for (let i = 0; i < bank.n; i++) { d.ctrl[this.mi[i]] = tau[i]; m.dof_frictionloss[this.va[this.ai[i]]] = bank.frictionloss[i]; this.peak[i] = Math.max(this.peak[i], bank.load(i)); }
    d.xfrc_applied.fill(0); const h = this.hold;
    if (h) {
      const b = h.body, p = h.local.clone().applyQuaternion(this.quat(b)).add(this.pos(b)), v = h.p ? p.clone().sub(h.p).divideScalar(this.dt) : new THREE.Vector3(); h.p = p; const k = this.weight * 32, c = 1.1 * Math.sqrt(k * this.mass), F = h.goal.clone().sub(p).multiplyScalar(k).addScaledVector(v, -c), max = this.weight * 3.2; if (F.length() > max) F.setLength(max); h.F = F;
      const com = d.xipos, T = p.clone().sub(new THREE.Vector3(com[b * 3], com[b * 3 + 1], com[b * 3 + 2])).cross(F); d.xfrc_applied.set([F.x, F.y, F.z, T.x, T.y, T.z], b * 6);
    }
    mj.mj_step(m, d); this.n++; this.t += this.dt;
  }
  advance(dt) {
    this.acc += Math.min(dt, .05); let k = 0; while (this.acc >= this.dt) { this.acc -= this.dt; if (this.acc < this.dt) this.was = this.snap(); this.step(); k++; } if (k) this.now = this.snap();
    if (!Number.isFinite(this.now.get(this.machine.rootLink)?.p.x ?? 0)) { console.warn('simulation reset'); this.reset(); }
    for (let i = 0; i < BALLS; i++) if (this.balls[i] && this.now.get('ball' + i).p.length() > 6) { this.park(i); this.balls[i] = false; }
  }
  yaw() { const f = new THREE.Vector3(1, 0, 0).applyQuaternion(this.quat(this.root)); return Math.atan2(f.y, f.x); }
  grab(link, point) { const b = this.links.find(x => x[0] === link)?.[1]; if (!b) return false; this.hold = {body: b, local: point.clone().sub(this.pos(b)).applyQuaternion(this.quat(b).invert()), goal: point.clone(), F: new THREE.Vector3()}; return true; }
  dispose() { this.d.delete(); this.m.delete(); }
}
export {BALLS, BALL_R};
