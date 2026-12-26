// machines/<name>/build -> links, items, joints. Works with whatever files are there.
import * as THREE from 'three';
import {PAPER} from './paper.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {Wires} from './wires.js';
import {computeBoundsTree, acceleratedRaycast} from 'three-mesh-bvh';
THREE.BufferGeometry.prototype.computeBoundsTree = computeBoundsTree; THREE.Mesh.prototype.raycast = acceleratedRaycast;
const MM = .001, v3 = a => new THREE.Vector3(...a).multiplyScalar(MM), clamp = (x, a = 0, b = 1) => Math.min(Math.max(x, a), b);
export const smooth = x => { x = clamp(x); return x * x * x * (x * (6 * x - 15) + 10); };
const LOOK = {plastic: [0, .56, .5], metal: [1, .3, 1.4], pcb: [0, .66, .35], screen: [0, .06, 1], screenlit: [0, .2, .6], battery: [0, .32, .8], rubber: [0, .85, .4], glass: [0, .04, 1.2]};

async function get(url, kind) { const r = await fetch(url); if (!r.ok) return null; try { return await r[kind](); } catch { return null; } }

// 0.2 mm layer lines, faded out before they could shimmer
function layered(m) {
  m.onBeforeCompile = s => {
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vO; varying vec3 vUpV;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvO=position; vUpV=normalize(normalMatrix*vec3(0.,0.,1.));');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vO; varying vec3 vUpV;').replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
      float lz=vO.z/.0002; float lf=1.-smoothstep(.18,.5,fwidth(lz)); normal=normalize(normal+vUpV*sin(lz*6.2831853)*.11*lf);`);
  }; m.customProgramCacheKey = () => 'layered';
}

export class Machine {
  static async load(info, onPart) {
    const u = f => `/m/${encodeURIComponent(info.name)}/${f}?v=${info.files[f] ?? 0}`, has = f => f in info.files, m = new Machine(info), one = async (f, k = 'json') => { const d = has(f) ? await get(u(f), k) : null; onPart?.(); return d; };
    const [data, glb, robot, xml, policy, bom, fit, report, power, walk, print, wiring] = await Promise.all([one('machine.json'), one('machine.glb', 'arrayBuffer'), one('robot.json'), one('robot.xml', 'text'), one('policy.json'), one('bom.json'), one('fit.json'), one('report.json'), one('power.json'), one('walk.json'), one('print/print.json'), one('wiring.json')]);
    Object.assign(m, {print, wiring, robot, xml, policy, bom, fit: fit || report?.fit, report, power: power || report?.power, walk: walk || report?.walk}); await m.make(data, glb); return m;
  }
  constructor(info) { this.info = info; this.name = info.name; this.root = new THREE.Group(); this.root.name = 'machine'; this.links = new Map(); this.items = []; this.byName = new Map(); }

  async make(data, glb) {
    this.data = data || {name: this.name, title: this.info.title, items: [], joints: [], links: ['body'], root: 'body', steps: [], poses: {}, stand: {}, feet: [], meta: {}};
    const D = this.data; this.title = D.title || this.info.title; this.blurb = D.blurb || ''; this.joints = D.joints || []; this.rootLink = D.root || 'body'; this.stand = D.stand || {}; this.steps = D.steps || []; this.feet = D.feet || [];
    const link = n => { if (!this.links.has(n)) { const g = new THREE.Group(); g.name = 'link:' + n; g.matrixAutoUpdate = false; this.links.set(n, g); this.root.add(g); } return this.links.get(n); };
    for (const n of new Set([this.rootLink, ...(D.links || [])])) link(n); this.jointOf = new Map(this.joints.map(j => [j.child, j]));
    const mk = (d, meshes) => {
      const g = new THREE.Group(); g.name = 'item:' + d.name; const it = {d, name: d.name, group: g, meshes, link: d.link, step: d.step || 0, dim: 1, dimTo: 1, glow: 0, glowTo: 0, alpha: 1, seed: Math.random() * 6.28, isScrew: d.kind === 'screw', explode: v3(d.explode || [0, 0, 40]), insert: (d.insert?.length ? d.insert : [[0, 0, 60]]).map(v3)};
      it.mats = [...new Set(meshes.map(m => m.material))]; for (const m of meshes) { m.userData.item = it; m.castShadow = m.receiveShadow = true; g.add(m); }
      const b = new THREE.Box3(); for (const m of meshes) b.union(m.geometry.boundingBox); it.box = b; it.centre = b.getCenter(new THREE.Vector3()); it.r = b.getSize(new THREE.Vector3()).length() / 2;
      if (it.isScrew && d.axis) { it.axis = new THREE.Vector3(...d.axis).normalize(); it.head = v3(d.head); it.len = +(d.size_code || 'M2x8').split('x')[1] * MM || .008; }
      link(d.link || this.rootLink).add(g); this.items.push(it); this.byName.set(d.name, it); return it;
    };
    const known = new Map((D.items || []).map(d => [d.name, d]));
    if (glb) {
      const gl = await new GLTFLoader().parseAsync(glb, ''), by = new Map(); gl.scene.updateMatrixWorld(true);
      gl.scene.traverse(o => {
        if (!o.isMesh) return; let n = o; while (n && !String(n.userData.name || n.name).includes('|') && n.parent) n = n.parent; const key = String(n?.userData.name || n?.name || o.name || 'part').split('|')[0];
        const geo = o.geometry; geo.applyMatrix4(o.matrixWorld); if (!geo.attributes.normal) geo.computeVertexNormals(); geo.computeBoundingBox(); geo.computeBoundingSphere(); if (geo.index?.count > 90) geo.computeBoundsTree();
        const [look, hex] = String(o.material.name).split(':'), known = LOOK[look], d = known || LOOK.plastic, c = /^#[0-9a-f]{6}$/i.test(hex) ? new THREE.Color(hex) : o.material.color;
        const mat = new THREE.MeshPhysicalMaterial({color: c, metalness: d[0], roughness: d[1], envMapIntensity: d[2], specularIntensity: look === 'plastic' ? .42 : look === 'pcb' ? .3 : 1, clearcoat: look === 'battery' ? .4 : 0}); mat.envMapIntensity = d[2]; if (look === 'plastic') { const L = Math.max(mat.color.r, mat.color.g, mat.color.b); if (L < .055) mat.color.addScalar(.055 - L); } if (look === 'screenlit') { mat.emissive.copy(c).multiplyScalar(.55); mat.userData.lit = true; } mat.userData.c = mat.color.clone(); mat.userData.look = look; if (look === 'plastic') layered(mat);
        if (!by.has(key)) by.set(key, []); by.get(key).push(new THREE.Mesh(geo, mat));
      });
      for (const [k, ms] of by) mk(known.get(k) || {name: k, kind: 'printed', link: this.rootLink, step: 0}, ms);
    } else for (const d of known.values()) if (d.centre && d.size) {          // no solid model yet: honest boxes
      const geo = new THREE.BoxGeometry(...d.size.map(x => Math.max(x, .5) * MM)); geo.translate(...d.centre.map(x => x * MM)); geo.computeBoundingBox();
      const mat = new THREE.MeshPhysicalMaterial({color: d.color || '#888', roughness: .7}); mat.userData.c = mat.color.clone(); mk(d, [new THREE.Mesh(geo, mat)]);
    }
    this.empty = !this.items.length; this.maxStep = Math.max(1, ...this.items.map(i => i.step)); this.minStep = Math.min(this.maxStep, ...this.items.map(i => i.step));
    this.origin = new Map([[this.rootLink, v3(D.meta?.root_origin || [0, 0, 0])], ...this.joints.map(j => [j.child, v3(j.origin)])]);
    this.accent = this.pickAccent(); this.measure(); if (this.wiring?.cables?.some(c => c.cores?.length)) this.wires = new Wires(this, this.wiring);
  }
  pickAccent() { const a = this.data.meta?.accent, w = new Map(); for (const i of this.items) if (i.d.kind === 'printed') for (const m of i.meshes) { const h = m.material.userData.c.getHSL({}), k = '#' + m.material.userData.c.getHexString(); if (h.s > .35) w.set(k, (w.get(k) || 0) + i.r); } const hex = /^#[0-9a-f]{6}$/i.test(a) ? a : [...w].sort((a, b) => b[1] - a[1])[0]?.[0] || '#ff8a3d'; const c = new THREE.Color(hex), h = c.getHSL({}); return '#' + c.setHSL(h.h, h.s, clamp(h.l, .53, .68)).getHexString(); }

  /** link -> matrix that carries design-pose points to pose q; the same maths as Machine.fk in Python. */
  fk(q = {}) {
    const T = new Map([[this.rootLink, new THREE.Matrix4()]]);
    const of = l => { if (T.has(l)) return T.get(l); const j = this.jointOf.get(l); if (!j) { const e = new THREE.Matrix4(); T.set(l, e); return e; } const o = v3(j.origin), M = of(j.parent).clone().multiply(new THREE.Matrix4().makeTranslation(o)).multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(...j.axis).normalize(), q[j.name] || 0)).multiply(new THREE.Matrix4().makeTranslation(o.negate())); T.set(l, M); return M; };
    for (const l of this.links.keys()) of(l); return T;
  }
  bottom(it, M, off) { let z = 1e9; const b = it.box, p = new THREE.Vector3(); for (let i = 0; i < 8; i++) { p.set(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z); if (off) p.add(off); z = Math.min(z, p.applyMatrix4(M).z); } return z; }
  lowest(T, off, only) { let z = 1e9; for (const i of this.items) if (!only || only(i)) z = Math.min(z, this.bottom(i, T.get(i.link) || T.get(this.rootLink), off?.(i))); return z === 1e9 ? 0 : z; }
  standZ(T) { if (this.feet.length) return -Math.min(...this.feet.map(f => v3(f.pos).applyMatrix4(T.get(f.link)).z - f.r * MM)); return -this.lowest(T); }
  /** The exploded picture: long throws are shortened, and legs also move outwards from the body. */
  spread(T) {
    const L = this.R * 1.5, subs = Object.values(this.data.meta?.subassemblies || {}); for (const i of this.items) { const d = i.d.explode ? v3(i.d.explode) : i.explode.clone(), b = subs.find(s => s.items?.includes(i.name)); if (b?.insert?.[0]) d.multiplyScalar(.45).add(new THREE.Vector3(...b.insert[0]).setLength((35 + 6 * b.step) * MM)); const l = d.length(); if (l > 1e-6) d.multiplyScalar(L * (1 - Math.exp(-l / (this.R * 1.25))) / l); let n = 0, k = i.link; while (this.jointOf.has(k)) { n++; k = this.jointOf.get(k).parent; } if (n) { const o = this.origin.get(i.link).clone().applyMatrix4(T.get(this.jointOf.get(i.link).parent)).setZ(0); if (o.length() > this.R * .12) d.add(o.setLength(this.R * (.28 + .3 * n))); } i.explode = d; }
  }
  measure() {
    const T = this.fk(this.stand), b = new THREE.Box3(), z = this.standZ(T), x = new THREE.Box3(); for (const i of this.items) b.union(i.box.clone().applyMatrix4(T.get(i.link) || T.get(this.rootLink)));
    this.R = b.isEmpty() ? .1 : b.getSize(new THREE.Vector3()).length() / 2 * .9; this.spread(T); for (const i of this.items) x.union(i.box.clone().applyMatrix4(T.get(i.link) || T.get(this.rootLink)).translate(i.explode));
    if (b.isEmpty()) b.set(new THREE.Vector3(-.05, -.05, 0), new THREE.Vector3(.05, .05, .08)); else { b.translate(new THREE.Vector3(0, 0, z)); }
    this.box = b; this.centre = b.getCenter(new THREE.Vector3()); this.R = b.getSize(new THREE.Vector3()).length() / 2 * .9; this.H = b.max.z; this.z = z; if (x.isEmpty()) x.copy(b); const s = x.getSize(new THREE.Vector3()); this.R1 = Math.max(this.R * 1.05, s.length() / 2 * .84, s.z * .64); this.centre1 = x.getCenter(new THREE.Vector3()).setZ(s.z / 2 + this.R * .22);
  }
  pose(q, z, tilt) { const T = this.fk(q); for (const [n, g] of this.links) g.matrix.copy(T.get(n)); if (z != null) this.root.position.set(0, 0, z); this.root.quaternion.identity(); if (tilt) this.root.rotation.set(...tilt); this.root.updateMatrixWorld(true); return T; }
  /** From the simulator: position and rotation of each body frame. */
  bodies(get) { this.root.position.set(0, 0, 0); this.root.quaternion.identity(); for (const [n, g] of this.links) { const b = get(n); if (!b) continue; const o = this.origin.get(n); g.matrix.compose(b.p, b.q, new THREE.Vector3(1, 1, 1)).multiply(new THREE.Matrix4().makeTranslation(-o.x, -o.y, -o.z)); } this.root.updateMatrixWorld(true); }

  /** Pull apart: 0 together, 1 apart. The last things to go in are the first to leave. */
  apart(e, t) {
    const n = Math.max(1, this.maxStep - this.minStep);
    for (const i of this.items) {
      const wait = (this.maxStep - i.step) / n * .5 + (i.isScrew ? 0 : .05), p = smooth((e * 1.55 - wait) / 1), g = i.group;
      g.position.copy(i.explode).multiplyScalar(p); if (p > 0) { g.position.z += Math.sin(t * .9 + i.seed) * .0011 * p; if (i.isScrew) { g.position.x += Math.sin(i.seed * 7) * .012 * p; g.position.y += Math.cos(i.seed * 5) * .012 * p; } }
      if (i.isScrew && i.axis) this.turn(i, p * 9 + (p > .98 ? 0 : 0)); else if (g.quaternion.w !== 1) g.quaternion.identity();
    }
  }
  /** Turn an item about its screw axis, keeping the axis in place. */
  turn(i, a) { const g = i.group; g.quaternion.setFromAxisAngle(i.axis, a); g.position.add(i.head).sub(i.head.clone().applyQuaternion(g.quaternion)); }
  home() { for (const i of this.items) { i.group.position.set(0, 0, 0); i.group.quaternion.identity(); i.group.visible = true; this.alpha(i, 1); } }
  alpha(i, a) { if (i.alpha === a) return; i.alpha = a; for (const m of i.mats) { if (m.transparent !== a < 1) { m.transparent = a < 1; m.needsUpdate = true; /* or a part once drawn solid stays solid */ } m.opacity = a; } for (const m of i.meshes) m.castShadow = a > .5; }
  tint(dt) {
    const k = 1 - Math.exp(-dt * 9);
    for (const i of this.items) { if (Math.abs(i.dim - i.dimTo) < .003 && Math.abs(i.glow - i.glowTo) < .003 && i.dim === i.dimTo) continue; i.dim = Math.abs(i.dim - i.dimTo) < .003 ? i.dimTo : i.dim + (i.dimTo - i.dim) * k; i.glow += (i.glowTo - i.glow) * k; for (const m of i.mats) { if (m.userData.lit) { m.emissive.copy(m.userData.c).multiplyScalar(.55 * i.dim); continue; } if (document.body.classList.contains('paper')) { const old = i.dim < .95; m.color.copy(m.userData.c).lerp(PAPER, old ? .88 : 0); m.userData.metal ??= m.metalness; m.metalness = old ? 0 : m.userData.metal; } else m.color.copy(m.userData.c).multiplyScalar(i.dim); m.specularIntensity = (m.userData.look === 'plastic' ? .42 : m.userData.look === 'pcb' ? .3 : 1) * i.dim; m.emissive.copy(i.hot || m.userData.c).multiplyScalar(i.glow * .34).addScalar(i.glow * .02); } }
  }
  spotlight(set) { for (const i of this.items) { const on = !set || set.has(i); i.dimTo = on ? 1 : .1; i.glowTo = set && on ? .5 : 0; } }
  worldOf(i) { return i.centre.clone().applyMatrix4(i.group.matrixWorld); }
  dispose() { this.root.removeFromParent(); this.root.traverse(o => { if (o.isMesh) { o.geometry.dispose(); o.material.dispose(); } }); }
}
