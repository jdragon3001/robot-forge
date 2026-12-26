// One camera for every room. Drag orbits, scroll or pinch zooms, right-drag or two fingers pan, double-click focuses.
// Everything moves a goal; the picture glides after it. The eye stays above the floor and near the machine.
import * as THREE from 'three';
const clamp = (x, a, b) => Math.min(Math.max(x, a), b), Z = new THREE.Vector3(0, 0, 1);
export const LENS = {Wide: 46, Normal: 27, Long: 14};
export const ANGLES = {Corner: [.4, .2], Side: [Math.PI / 2, .1], Above: [.5, 1.42], Front: [.0, .1]};

export class Rig {
  constructor(cam, el) {
    this.cam = cam; this.el = el; this.home = {target: new THREE.Vector3(0, 0, .05), radius: .12};
    this.g = {t: new THREE.Vector3(0, 0, .05), az: .62, el: .2, d: .6, fov: LENS.Normal}; this.c = {...this.g, t: this.g.t.clone()};
    this.up = new THREE.Vector3(0, 0, 1); this.upGoal = new THREE.Vector3(0, 0, 1); this.shift = [0, 0]; this.shiftGoal = [0, 0];
    this.lens = 'Normal'; this.auto = false; this.touched = 0; this.grab = null; this.ptr = new Map(); this.onDouble = null; this.follow = new THREE.Vector3();
    el.addEventListener('contextmenu', e => e.preventDefault());
    el.addEventListener('pointerdown', e => this.down(e)); el.addEventListener('pointermove', e => this.move(e));
    for (const k of ['pointerup', 'pointercancel']) el.addEventListener(k, e => this.up_(e));
    el.addEventListener('wheel', e => { e.preventDefault(); this.user(); const k = e.deltaMode === 1 ? 16 : 1; this.zoom(Math.exp(clamp(e.deltaY * k, -240, 240) * (e.ctrlKey ? .009 : .0016))); }, {passive: false});
    el.addEventListener('dblclick', e => this.onDouble?.(e));
  }
  user() { this.touched = performance.now(); this.auto = false; this.az0 = null; this.sway = 0; this.onUser?.(); }
  zoom(f) { const whole = this.g.t.distanceTo(this.home.target) < this.home.radius * .3; this.g.d = clamp(this.g.d * f, whole ? this.home.radius * 1.3 : this.min(), this.max()); }      // looking at the whole machine, the eye stays outside it
  fit(r, fov = this.g.fov) { const [x, y] = this.want(), a = Math.min(y >= .2 ? .7 : 1, this.cam.aspect * (1 - Math.abs(x) * 2));return r / Math.sin(fov * Math.PI / 360) / Math.max(a, .45); }
  /** Where the picture sits: beside the words in a wide window, left of them in a low one, above them in a narrow one. */
  want() { if (this.plain) return [0, 0]; const w = this.el.clientWidth, h = this.el.clientHeight, [x, y] = this.shiftGoal, words = Math.abs(x) > .11; if (w > 900 && h > 560) return [x, y]; if (h <= 560 && w > 560) return x > .11 ? [.25, 0] : words ? [0, .22] : [.12, .14]; return [0, words ? .2 : .03]; }
  min() { return this.fit(this.home.radius * .2); }
  max() { return this.fit(this.home.radius * 3.6); }

  down(e) {
    this.el.setPointerCapture?.(e.pointerId); this.ptr.set(e.pointerId, [e.clientX, e.clientY]); this.moved = 0;
    if (this.ptr.size === 1 && e.button === 0 && !e.shiftKey && this.tryGrab?.(e)) { this.grab = e.pointerId; return; }
    this.mode = e.button === 2 || e.button === 1 || e.shiftKey ? 'pan' : 'orbit';
  }
  move(e) {
    const p = this.ptr.get(e.pointerId); if (!p) return;
    const dx = e.clientX - p[0], dy = e.clientY - p[1]; this.moved += Math.abs(dx) + Math.abs(dy);
    if (this.grab === e.pointerId) { this.onGrab?.(e); p[0] = e.clientX; p[1] = e.clientY; return; }
    if (this.ptr.size === 2) {
      const [a, b] = [...this.ptr.values()], old = Math.hypot(a[0] - b[0], a[1] - b[1]); p[0] = e.clientX; p[1] = e.clientY; const now = Math.hypot(a[0] - b[0], a[1] - b[1]);
      this.user(); this.pan(dx / 2, dy / 2); if (now > 5) this.zoom(old / now); return;
    }
    p[0] = e.clientX; p[1] = e.clientY; if (this.moved < 3) return;
    this.user(); if (this.mode === 'pan') this.pan(dx, dy); else { this.g.az -= dx * .0062; this.g.el = clamp(this.g.el + dy * .0052, -.35, 1.52); }
  }
  up_(e) { this.ptr.delete(e.pointerId); if (this.grab === e.pointerId) { this.grab = null; this.onRelease?.(e); } }
  pan(dx, dy) {
    const k = 2 * this.g.d * Math.tan(this.g.fov * Math.PI / 360) / this.el.clientHeight, r = new THREE.Vector3().setFromMatrixColumn(this.cam.matrixWorld, 0), u = new THREE.Vector3().setFromMatrixColumn(this.cam.matrixWorld, 1);
    this.g.t.addScaledVector(r, -dx * k).addScaledVector(u, dy * k); this.leash();
  }
  leash() { const h = this.home, v = this.g.t.clone().sub(h.target), m = h.radius * 2.5; if (v.length() > m) this.g.t.copy(h.target).addScaledVector(v.normalize(), m); this.g.t.z = Math.max(this.g.t.z, 0); }

  setHome(target, radius, go = true) { this.home = {target: target.clone(), radius}; if (go) this.frame(); }
  frame() { this.g.t.copy(this.home.target); this.g.d = this.fit(this.home.radius); }
  reset() { this.angle('Corner'); this.setLens('Normal'); this.frame(); this.auto = false; }
  focus(p, r) { this.g.t.copy(p); this.g.d = clamp(this.fit(r), this.min(), this.max()); }
  look(az, el) { this.auto = false; this.az0 = null; this.g.az = this.near(az); this.g.el = el; }
  near(az) { return az + Math.round((this.g.az - az) / (2 * Math.PI)) * 2 * Math.PI; }
  angle(n) { const a = Array.isArray(n) ? n : ANGLES[n]; if (a) this.look(...a); }
  setLens(n) { const f = LENS[n]; if (!f) return; this.g.d *= Math.sin(this.g.fov * Math.PI / 360) / Math.sin(f * Math.PI / 360); this.g.fov = f; this.lens = n; }
  carry(v) { this.g.t.add(v); this.c.t.add(v); this.home.target.add(v); }
  snap() { Object.assign(this.c, this.g, {t: this.g.t.clone()}); this.shift = [...this.want()]; }

  update(dt) {
    if (this.auto && !this.ptr.size) { if (this.az0 == null) this.g.az += dt * .09; else { this.sway = (this.sway || 0) + dt * .16; this.g.az = this.az0 + Math.sin(this.sway) * .26; } }   // on arrival it sways and keeps the face in view; O orbits
    const k = 1 - Math.exp(-dt * (this.ptr.size ? 16 : 6.5)), g = this.g, c = this.c;
    c.t.lerp(g.t, k); c.az += (g.az - c.az) * k; c.el += (g.el - c.el) * k; c.d *= Math.pow(g.d / c.d, k); c.fov += (g.fov - c.fov) * k;
    this.up.lerp(this.upGoal, 1 - Math.exp(-dt * 5)).normalize(); for (const i of [0, 1]) this.shift[i] += (this.want()[i] - this.shift[i]) * (1 - Math.exp(-dt * 5));
    const q = new THREE.Quaternion().setFromUnitVectors(Z, this.up), floor = Math.max(.004, this.home.radius * .07), off = new THREE.Vector3(); let el = c.el;
    const at = e => off.set(Math.cos(e) * Math.cos(c.az), Math.cos(e) * Math.sin(c.az), Math.sin(e)).applyQuaternion(q).multiplyScalar(c.d);
    at(el); if (c.t.z + off.z < floor) { let lo = el, hi = 1.5; for (let i = 0; i < 18; i++) { const m = (lo + hi) / 2; at(m); if (c.t.z + off.z < floor) lo = m; else hi = m; } el = hi; at(el); if (g.el < el && !this.ptr.size) g.el += (el - g.el) * k; }
    const cam = this.cam; cam.position.copy(c.t).add(off); cam.up.copy(this.up); cam.lookAt(c.t); cam.fov = c.fov; cam.near = Math.max(.002, c.d * .04); cam.far = c.d + 30;
    const w = this.el.clientWidth, h = this.el.clientHeight; cam.aspect = w / h; cam.setViewOffset(w, h, this.shift[0] * w, this.shift[1] * h, w, h); cam.updateMatrixWorld();
  }
}
