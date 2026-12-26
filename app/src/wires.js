// Every wire of a machine, pin to pin, on the very path that forge/wiring.py checked. Inside a link it lies still; across a joint it hangs in a loop of fixed length.
import * as THREE from 'three'; import {PAPER} from './paper.js';
const MM = .001, clamp = x => Math.min(Math.max(x, 0), 1), V = a => new THREE.Vector3(...a).multiplyScalar(MM), RADIAL = 7, N = 17, UP = new THREE.Vector3(0, 0, 1);
export const HEX = {red: '#d8342b', black: '#26282e', orange: '#ef8a2b', yellow: '#f2c530', blue: '#3579d8', green: '#3aa655', purple: '#8b57c9', white: '#f1efe8', brown: '#7c5135', grey: '#8d929b'};
const DIA = {16: 3, 18: 2.3, 20: 1.8, 22: 1.7, 24: 1.5, 26: 1.3, 28: 1.2, 30: .8};

const T = Array.from({length: N}, (_, i) => i / (N - 1)), H = T.map(t => [2 * t ** 3 - 3 * t * t + 1, t ** 3 - 2 * t * t + t, -2 * t ** 3 + 3 * t * t, t ** 3 - t * t]);
const curve = (a, ta, b, tb, h) => H.map(k => new THREE.Vector3().addScaledVector(a, k[0]).addScaledVector(ta, k[1] * h).addScaledVector(b, k[2]).addScaledVector(tb, -k[3] * h));
const len = P => { let s = 0; for (let i = 1; i < P.length; i++) s += P[i].distanceTo(P[i - 1]); return s; };
/** The same loop as forge/wiring.py: a smooth curve of length L that leaves a along ta and reaches b from tb. */
export function loop(a, ta, b, tb, L) { let lo = 0, hi = 6 * L; const f = h => curve(a, ta, b, tb, h); if (len(f(0)) >= L) return f(0); for (let i = 0; i < 22; i++) { const m = (lo + hi) / 2; if (len(f(m)) < L) lo = m; else hi = m; } return f(lo); }

/** A soft wire does not turn sharp corners: each one is cut off twice, the two ends stay. */
const soften = P => { for (let k = 0; k < 2 && P.length > 2; k++) P = P.flatMap((p, i) => i === 0 || i === P.length - 1 ? [p] : [p.clone().lerp(P[i - 1], .25), p.clone().lerp(P[i + 1], .25)]); return P; };

/** Moves the points of one tube; frames are carried along so that it does not twist. */
function sweep(geo, P, r, off) {
  const pos = geo.attributes.position, nor = geo.attributes.normal, t = new THREE.Vector3(), n = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3(), d = new THREE.Vector3(); let i = 0;
  for (let k = 0; k < P.length; k++) {
    t.subVectors(P[Math.min(k + 1, P.length - 1)], P[Math.max(k - 1, 0)]).normalize(); if (!k) n.copy(Math.abs(t.z) < .9 ? UP : new THREE.Vector3(1, 0, 0)); n.addScaledVector(t, -n.dot(t)); if (n.lengthSq() < 1e-9) n.set(t.y, -t.x, .01); n.normalize(); b.crossVectors(t, n);
    c.copy(P[k]).addScaledVector(b, off); for (let j = 0; j <= RADIAL; j++) { const a = j / RADIAL * 2 * Math.PI; d.copy(n).multiplyScalar(Math.cos(a)).addScaledVector(b, Math.sin(a)); pos.setXYZ(i, c.x + d.x * r, c.y + d.y * r, c.z + d.z * r); nor.setXYZ(i, d.x, d.y, d.z); i++; }
  }
  pos.needsUpdate = nor.needsUpdate = true;
}
function tube(P, r, off) {
  const g = new THREE.BufferGeometry(), n = P.length * (RADIAL + 1), ix = []; g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3)); g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
  for (let k = 0; k < P.length - 1; k++) for (let j = 0; j < RADIAL; j++) { const a = k * (RADIAL + 1) + j, b = a + RADIAL + 1; ix.push(a, b, a + 1, b, b + 1, a + 1); } g.setIndex(ix); sweep(g, P, r, off); g.computeBoundingSphere(); return g;
}
const plug = (at, dir, w, d, l, mat) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, l), mat), z = dir.clone().normalize(); m.quaternion.setFromUnitVectors(UP, z); m.position.copy(at).addScaledVector(z, l / 2); m.updateMatrix(); return m; };

export class Wires {
  constructor(machine, data) {
    this.m = machine; this.data = data; this.cores = []; this.loops = []; this.on = true; this.a = 0; const pads = machine.data.meta?.pads || {};
    for (const w of data.cables) {
      const n = w.cores.length, last = w.segs.length - 1, all = [], dark = new THREE.MeshPhysicalMaterial({color: '#1b1c20', roughness: .5, envMapIntensity: .5}); dark.userData.c = dark.color.clone();
      w.cores.forEach((c, k) => {
        const r = (DIA[c.awg] || 1.2) / 2 * MM, off = (k - (n - 1) / 2) * r * 2.02, mat = new THREE.MeshPhysicalMaterial({color: HEX[c.color] || '#888', roughness: .46, envMapIntensity: .6, clearcoat: .15}); mat.userData.c = mat.color.clone();
        const core = {cable: w.name, k, c, w, mat, meshes: [], line: [], plugs: [], glow: 0, glowTo: 0, alpha: 1, dim: 0, dark}; const A = pads[c.a], B = pads[c.b];
        w.segs.forEach((s, i) => {
          if (s.kind === 'run') {
            let P = s.pts.map(V); const fan = (pad, front) => { if (!pad) return; const p = V(pad[1]), d = new THREE.Vector3(...pad[2]).normalize(), keep = P.filter(q => q.distanceTo(p) > .012 + .003 * n), e = p.clone().addScaledVector(d, .010); P = front ? [p, e, ...keep] : [...keep, e, p]; };
            if (i === 0) fan(A, true); if (i === last) fan(B, false); if (P.length < 2) return; const C = new THREE.CatmullRomCurve3(soften(P), false, 'centripetal'), Q = C.getPoints(Math.min(160, P.length * 7)), o = off;
            const g = tube(Q, r, 0), pos = g.attributes.position;           // side by side in the bundle, together again at the pins
            if (n > 1) { const S = Q.map((_, j) => Math.min(1, i === 0 ? j / 6 : 1, i === last ? (Q.length - 1 - j) / 6 : 1)), t = new THREE.Vector3(), u = new THREE.Vector3(); for (let j = 0; j < Q.length; j++) { t.subVectors(Q[Math.min(j + 1, Q.length - 1)], Q[Math.max(j - 1, 0)]).normalize(); u.crossVectors(UP, t); if (u.lengthSq() < .05) u.set(1, 0, 0).cross(t); u.normalize().multiplyScalar(o * S[j]); for (let a = 0; a <= RADIAL; a++) { const x = j * (RADIAL + 1) + a; pos.setXYZ(x, pos.getX(x) + u.x, pos.getY(x) + u.y, pos.getZ(x) + u.z); } } }
            const m = new THREE.Mesh(g, mat); m.castShadow = m.receiveShadow = true; m.userData.core = core; core.meshes.push(m); core.line.push([m, s.length || 1]); m.userData.root = s.link === machine.rootLink; machine.links.get(s.link)?.add(m);
          } else {
            const a = V(s.a.p), b = V(s.b.p), L = {core, s, a, ta: new THREE.Vector3(...s.a.t), b, tb: new THREE.Vector3(...s.b.t), L: s.length * MM, r, off}; const m = new THREE.Mesh(tube(loop(a, L.ta, b, L.tb, L.L), r, off), mat); m.frustumCulled = false; m.castShadow = true; m.userData.core = core; L.mesh = m; core.meshes.push(m); core.line.push([m, s.length || 1]); this.loops.push(L); machine.links.get(s.a.link)?.add(m);
          }
        });
        for (const [pad, end] of [[A, w.ends?.[0]], [B, w.ends?.[1]]]) if (pad && end === 'jumper') { const p = plug(V(pad[1]), new THREE.Vector3(...pad[2]), .0025, .0025, .014, dark); p.userData.core = core; core.meshes.push(p); core.plugs.push([p, pad === B]); p.userData.root = true; machine.links.get(pad[0])?.add(p); }
        all.push(core); this.cores.push(core);
      });
      const B = w.cores.map(c => pads[c.b]).filter(Boolean); if (w.ends?.[1] === 'servo plug' && B.length === n) { const mid = B.reduce((s, p) => s.add(V(p[1])), new THREE.Vector3()).divideScalar(n), across = V(B[0][1]).distanceTo(V(B[n - 1][1])), p = plug(mid, new THREE.Vector3(...B[0][2]), .0025, across + .0026, .014, dark); p.userData.core = all[0]; p.userData.root = true; for (const c of all) { c.meshes.push(p); c.plugs.push([p, true]); } machine.links.get(B[0][0])?.add(p); }
    }
    this.keep = new THREE.Matrix4(); this.last = '';
  }
  find(cable, k) { return this.cores.filter(c => c.cable === cable && (k == null || c.k === k)); }
  /** Loops follow the joints. inside: also the wires within the closed body, which nobody sees while it drives about. */
  update(dt, inside = true) {
    const L = this.m.links, inv = this.keep; let i = 0, key = null;
    for (const l of this.loops) {
      const A = L.get(l.s.a.link)?.matrix, B = L.get(l.s.b.link)?.matrix; if (!A || !B) continue;
      if (!l.core.k || !key) { const M = inv.copy(A).invert().multiply(B), sig = M.elements.reduce((s, x, j) => s + x * (j + 1.37), 0); key = l.P && Math.abs(sig - l.sig) < 1e-6 ? l : null; if (!key) { l.sig = sig; const b = l.b.clone().applyMatrix4(M), tb = l.tb.clone().transformDirection(M); l.P = loop(l.a, l.ta, b, tb, l.L); key = l; l.fresh = true; } else l.fresh = false; }
      const lead = l.core.k ? this.loops.find(x => x.s === l.s && !x.core.k) : l; if (lead.fresh || !l.done) { sweep(l.mesh.geometry, lead.P, l.r, l.off); l.done = true; } i++;
    }
    this.a = clamp(this.a + (this.on ? dt * 2.5 : -dt * 6)); const k = 1 - Math.exp(-dt * 9); for (const c of this.cores) {
      const look = c.dim + (c.glowTo ? 2 : 0); if (c.dimmed !== look) { c.dimmed = look; const paper = document.body.classList.contains('paper'); for (const m of [c.mat, c.dark]) if (paper) { m.color.copy(m.userData.c).lerp(PAPER, c.dim ? .85 : 0); if (m === c.mat) { m.depthTest = !c.glowTo; for (const x of c.meshes) if (x.material === m) x.renderOrder = c.glowTo ? 5 : 0; } } else m.color.copy(m.userData.c).multiplyScalar(1 - c.dim); } { const a = c.alpha * this.a; if (c.was !== a) { c.was = a; if (c.mat.transparent !== a < 1) { c.mat.transparent = a < 1; c.mat.needsUpdate = true; } c.mat.opacity = a; c.mat.depthWrite = a > .5; } } if (Math.abs(c.glow - c.glowTo) > .002) { c.glow += (c.glowTo - c.glow) * k; c.mat.emissive.copy(c.mat.userData.c).multiplyScalar(c.glow * .75).addScalar(c.glow * .05); } for (const m of c.meshes) m.visible = this.a > .01 && c.alpha > .01 && !m.userData.off && (inside || !m.userData.root); }
  }
  alpha(c, a) { c.alpha = a; }
  /** Light up some cores and fade the others; nothing given: all as they are. */
  spotlight(set) { for (const c of this.cores) { const on = !set || set.has(c); this.alpha(c, on ? 1 : .1); c.glowTo = set && on ? .5 : 0; } }
  /** Show the wire from its first pin up to a share u of its length. */
  grow(c, u) { if (c.u === u) return; c.u = u; const S = c.line.reduce((s, x) => s + x[1], 0); let d = u * S; for (const [m, l] of c.line) { const v = clamp(d / l), n = m.geometry.index.count, r = RADIAL * 6; m.geometry.setDrawRange(0, v >= 1 ? Infinity : Math.floor(v * n / r) * r); d -= l; } for (const [p, far] of c.plugs) p.userData.off = far ? u < 1 : u <= 0; }
  whole() { for (const c of this.cores) { this.grow(c, 1); c.alpha = 1; c.glowTo = 0; c.dim = 0; } }
  /** The wire under the pointer; thin things are caught from a little way off. */
  pick(app, x, y) { let best = null, d0 = 11; const p = new THREE.Vector3(); for (const c of this.cores) if (c.alpha > .3) for (const [m] of c.line) { if (!m.visible) continue; const g = m.geometry.attributes.position, st = RADIAL + 1; for (let i = 0; i < g.count; i += st * 2) { p.fromBufferAttribute(g, i).applyMatrix4(m.matrixWorld); const [X, Y] = app.project(p), d = Math.hypot(X - x, Y - y); if (d < d0) { d0 = d; best = {core: c, at: p.clone()}; } } } return best; }
  /** Where a pin is now, in the world. */
  pad(name) { const p = this.m.data.meta?.pads?.[name]; return p ? V(p[1]).applyMatrix4(this.m.links.get(p[0]).matrixWorld) : null; }
}
