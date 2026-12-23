// The little screen, drawn at its true 128 x 64 pixels, so it looks like the real display and not like a decal.
import * as THREE from 'three';
const W = 128, H = 64;

export class Face {
  constructor() {
    this.cv = Object.assign(document.createElement('canvas'), {width: W, height: H}); this.g = this.cv.getContext('2d', {willReadFrequently: true});
    this.tex = new THREE.CanvasTexture(this.cv); this.tex.magFilter = THREE.NearestFilter; this.tex.minFilter = THREE.LinearMipmapLinearFilter; this.tex.anisotropy = 8;
    this.mood = 'happy'; this.until = 0; this.base = 'happy'; this.blink = 2; this.gaze = [0, 0]; this.gazeTo = [0, 0]; this.next = 1; this.open = 1; this.key = '';
  }
  show(mood, s = 1.4) { this.mood = mood; this.until = this.t + s; }
  rest(mood) { this.base = mood; }
  update(dt, t) {
    this.t = t; if (t > this.until) this.mood = this.base; this.blink -= dt; this.next -= dt;
    if (this.blink < 0) this.blink = 2.2 + Math.random() * 3.4; const b = this.blink < .16 ? Math.abs(this.blink - .08) / .08 : 1;
    if (this.next < 0) { this.next = .9 + Math.random() * 2.4; this.gazeTo = Math.random() < .45 ? [0, 0] : [(Math.random() - .5) * 13, (Math.random() - .5) * 6]; }
    for (const i of [0, 1]) this.gaze[i] += (this.gazeTo[i] - this.gaze[i]) * (1 - Math.exp(-dt * 14));
    const k = `${this.mood}|${Math.round(b * 6)}|${this.gaze.map(Math.round)}|${this.mood === 'dizzy' ? Math.floor(t * 8) : 0}`; if (k === this.key) return; this.key = k; this.draw(b, t); this.tex.needsUpdate = true;
  }
  draw(b, t) {
    const g = this.g, [x, y] = this.gaze.map(Math.round); g.fillStyle = '#000'; g.fillRect(0, 0, W, H); g.strokeStyle = g.fillStyle = '#fff'; g.lineCap = g.lineJoin = 'round'; g.lineWidth = 5;
    const arc = (cx, cy, r, a, z) => { g.beginPath(); g.arc(cx, cy, r, a, z); g.stroke(); }, line = (...p) => { g.beginPath(); g.moveTo(p[0], p[1]); for (let i = 2; i < p.length; i += 2) g.lineTo(p[i], p[i + 1]); g.stroke(); }, L = 38 + x, R = 90 + x, Y = 30 + y;
    const st = this.style, mood = this.mood === 'happy' && st === 'sharp' ? 'look' : this.mood === 'look' && st === 'happy' ? 'happy' : this.mood;
    if (mood === 'happy') { if (b < .5) { line(L - 10, Y, L + 10, Y); line(R - 10, Y, R + 10, Y); } else { arc(L, Y + 7, 12, Math.PI * 1.08, Math.PI * 1.92); arc(R, Y + 7, 12, Math.PI * 1.08, Math.PI * 1.92); } g.lineWidth = 4; arc(64 + x - 5, Y + 11, 5, .1, Math.PI - .1); arc(64 + x + 5, Y + 11, 5, .1, Math.PI - .1); }
    else if (mood === 'look') { const h = Math.max(3, 30 * b); for (const c of [L, R]) { g.beginPath(); g.roundRect(c - 10, Y + 2 - h / 2, 20, h, Math.min(9, h / 2)); g.fill(); } if (st === 'sharp') { g.fillStyle = '#000'; for (const [c, k] of [[L, 1], [R, -1]]) { g.beginPath(); g.moveTo(c - k * 14, Y - 15); g.lineTo(c + k * 14, Y - 15); g.lineTo(c + k * 14, Y + 4); g.fill(); } } else if (st === 'sleepy') { g.fillStyle = '#000'; for (const c of [L, R]) g.fillRect(c - 12, Y - 15, 24, 10); } }      // the same brows and lids as firmware/robot/face.h
    else if (this.mood === 'wow') { arc(L, Y, 11, 0, 7); arc(R, Y, 11, 0, 7); g.lineWidth = 4; arc(64 + x, Y + 20, 4, 0, 7); }
    else if (this.mood === 'dizzy') { for (const c of [38, 90]) { const a = t * 3; g.lineWidth = 3; g.beginPath(); for (let i = 0; i < 40; i++) { const r = i * .34, z = a + i * .42; g.lineTo(c + Math.cos(z) * r, 32 + Math.sin(z) * r); } g.stroke(); } }
    else if (this.mood === 'sleep') { arc(L, Y - 4, 11, .2, Math.PI - .2); arc(R, Y - 4, 11, .2, Math.PI - .2); }
    else if (this.mood === 'effort') { line(L - 9, Y - 8, L + 7, Y, L - 9, Y + 8); line(R + 9, Y - 8, R - 7, Y, R + 9, Y + 8); }
    const d = g.getImageData(0, 0, W, H), p = d.data; for (let i = 0; i < p.length; i += 4) { const on = p[i] > 110; p[i] = on ? 214 : 0; p[i + 1] = on ? 232 : 0; p[i + 2] = on ? 255 : 0; } g.putImageData(d, 0, 0);
  }
  /** A pane laid on the biggest outward face of the screen's mesh. */
  mount(mesh, outward, item) {
    const P = mesh.geometry.attributes.position, ix = mesh.geometry.index, n = ix ? ix.count : P.count, at = i => new THREE.Vector3().fromBufferAttribute(P, ix ? ix.getX(i) : i), groups = [];
    for (let i = 0; i < n; i += 3) {
      const a = at(i), b = at(i + 1), c = at(i + 2), N = b.clone().sub(a).cross(c.clone().sub(a)), A = N.length(); if (A < 1e-12) continue; N.divideScalar(A);
      const s = A * (1 + .5 * Math.max(0, N.dot(outward))); let k = groups.find(q => q.n.dot(N) > .97 && Math.abs(q.n.dot(a) - q.d) < 4e-4); if (!k) groups.push(k = {n: N, d: N.dot(a), s: 0, p: []}); k.s += s; k.p.push(a, b, c);
    }
    if (!groups.length) return null; const top = groups.reduce((a, b) => b.s > a.s ? b : a), z = top.n.clone(), ref = Math.abs(z.z) > .9 ? new THREE.Vector3(1, 0, 0).multiplyScalar(z.z > 0 ? 1 : -1) : new THREE.Vector3(0, 0, 1);
    const x = ref.clone().cross(z).normalize(), y = z.clone().cross(x), lo = [1e9, 1e9], hi = [-1e9, -1e9]; for (const p of top.p) [x, y].forEach((v, i) => { const s = p.dot(v); lo[i] = Math.min(lo[i], s); hi[i] = Math.max(hi[i], s); });
    let w = hi[0] - lo[0], h = hi[1] - lo[1]; const cx = (lo[0] + hi[0]) / 2, cy = (lo[1] + hi[1]) / 2; w *= .94; h *= .94; if (/096/.test(item?.d.part || '')) { w = .0217; h = .01085; }
    let front = top.d; for (const o of item?.meshes || []) if (/screen|glass/.test(o.material.userData.look)) { const q = o.geometry.attributes.position, p = new THREE.Vector3(); for (let i = 0; i < q.count; i++) front = Math.max(front, p.fromBufferAttribute(q, i).dot(z)); } if (w / h > 2) w = h * 2; else h = w / 2;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({map: this.tex, color: new THREE.Color(1.7, 1.75, 1.9), polygonOffset: true, polygonOffsetFactor: -2}));
    m.position.copy(x).multiplyScalar(cx).addScaledVector(y, cy).addScaledVector(z, front + 1.2e-4); m.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z)); m.name = 'face'; m.raycast = () => {}; return m;
  }
}
