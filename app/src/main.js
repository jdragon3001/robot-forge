import './style.css';
import * as THREE from 'three';
import {Stage} from './stage.js';
import {Rig, LENS, ANGLES} from './camera.js';
import {Machine} from './machine.js';
import {Face} from './face.js';
import {Sound} from './sound.js';
import {engine} from './sim.js';
import {h, pretty, count, grams, naming} from './ui.js';
import {rooms} from './rooms.js';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';

const $ = s => document.querySelector(s), canvas = $('#stage'), ROOMS = [['look', 'Look'], ['drive', 'Drive'], ['build', 'Build'], ['wiring', 'Wiring'], ['parts', 'Parts'], ['idea', 'New idea']];
const stage = new Stage(canvas), rig = new Rig(stage.camera, canvas), face = new Face(), sound = new Sound(), ray = new THREE.Raycaster();
export const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
const app = window.__forge = {THREE, stage, rig, face, sound, calm, list: [], machine: null, room: null, roomName: '', t: 0, frames: 0, mouse: null, engine: () => engine({locateFile: f => f.endsWith('.wasm') ? wasmUrl : f}), errors: []};

// ---- picking
app.pick = (x, y) => {
  if (!app.machine) return null; ray.setFromCamera(new THREE.Vector2(x / innerWidth * 2 - 1, 1 - y / innerHeight * 2), stage.camera); ray.firstHitOnly = true;
  const ms = []; for (const i of app.machine.items) if (i.group.visible && i.alpha > .4) ms.push(...i.meshes); const s = ray.intersectObjects(ms, false)[0]; return s ? {item: s.object.userData.item, point: s.point} : null;
};
app.ray = (x, y) => { ray.setFromCamera(new THREE.Vector2(x / innerWidth * 2 - 1, 1 - y / innerHeight * 2), stage.camera); return ray.ray; };
app.project = p => { const v = p.clone().project(stage.camera); return [(v.x + 1) / 2 * innerWidth, (1 - v.y) / 2 * innerHeight, v.z < 1]; };
const tag = $('#tag'), leader = $('#leader');
/** A name beside a part, or beside any {name, at} in the world. */
app.label = (item, sub = '') => {
  const on = !!item; tag.classList.toggle('on', on); leader.classList.toggle('on', on); if (!on) return; const [x, y] = app.project(item.at || app.machine.worldOf(item));
  if (tag.dataset.n !== item.name + sub) { tag.dataset.n = item.name + sub; tag.replaceChildren(item.at ? item.name : pretty(item.name), sub ? h('span', sub) : ''); } const W = tag.offsetWidth, edge = document.querySelector('.side')?.getBoundingClientRect().left || innerWidth, left = x > innerWidth * .62 || x + 80 + W > Math.min(edge, innerWidth) && x - 80 - W > 0, X = x + (left ? -64 : 64), Y = Math.max(y - 46, 70), w = left ? -W - 8 : 8; tag.style.transform = `translate(${X + w}px,${Y - 13}px)`;
  const l = leader.firstElementChild, c = leader.lastElementChild; for (const [k, v] of [['x1', x], ['y1', y], ['x2', X], ['y2', Y]]) l.setAttribute(k, v); c.setAttribute('cx', x); c.setAttribute('cy', y);
};
canvas.addEventListener('pointermove', e => { app.mouse = [e.clientX, e.clientY]; }); canvas.addEventListener('pointerleave', () => { app.mouse = null; });
canvas.addEventListener('pointerup', e => { if (rig.moved < 4 && e.button === 0) app.room?.click?.(app.pick(e.clientX, e.clientY), e); });
rig.onDouble = e => { const p = app.pick(e.clientX, e.clientY); if (p) { rig.user(); rig.focus(app.machine.worldOf(p.item), Math.min(Math.max(p.item.r * 1.7, app.machine.R * .16), rig.home.radius * .8)); } else rig.frame(); };
rig.tryGrab = e => app.room?.grab?.(e) || false; rig.onGrab = e => app.room?.drag?.(e); rig.onRelease = e => app.room?.release?.(e);

// ---- notes
let noteT; app.note = (text, act, ms = 3200) => { const n = $('#note'); n.replaceChildren(text, ...(act ? [' ', h('button', {onclick: act[1]}, act[0])] : [])); n.classList.add('on'); n.inert = false; clearTimeout(noteT); noteT = setTimeout(app.hush, Math.min(ms, 2e9)); };

app.hush = () => { clearTimeout(noteT); $('#note').classList.remove('on'); $('#note').inert = true; };

// ---- camera panel
const camBtn = $('#cam'), camP = $('#campanel'), saved = () => { try { return JSON.parse(localStorage.forgeAngles || '[]'); } catch { return []; } };
const orbit = () => { const on = rig.auto && rig.az0 == null; rig.az0 = null; rig.auto = !on; };
function drawCam() {
  const pill = (t, on, act) => h('button.pill', {'aria-pressed': on == null ? null : String(on), onclick: () => { act(); drawCam(); }}, t), S = saved();
  camP.replaceChildren(h('div', h('h3', 'Angle'), h('div.row', Object.keys(ANGLES).map(n => pill(n, null, () => rig.angle(n))), S.map((a, i) => pill(`Mine ${i + 1}`, null, () => { rig.look(a[0], a[1]); rig.setLens(a[3]); rig.g.d = a[2] * rig.fit(rig.home.radius); })))),
    h('div.row', pill('Save this angle', null, () => { localStorage.forgeAngles = JSON.stringify([...S, [rig.g.az, rig.g.el, rig.g.d / rig.fit(rig.home.radius), rig.lens]].slice(-3)); }), S.length ? pill('Forget mine', null, () => { localStorage.removeItem('forgeAngles'); }) : null),
    h('div', h('h3', 'Lens'), h('div.row', Object.keys(LENS).map(n => pill(n, rig.lens === n, () => rig.setLens(n))))),
    h('div.row', pill('Slow orbit', rig.auto && rig.az0 == null, orbit), pill('Frame all', null, () => rig.frame()), pill('Reset', null, () => rig.reset())),
    h('p', 'Drag to turn, scroll to zoom, right-drag to slide, double-click to focus. F frames everything, R resets, O orbits, 1 to 4 pick an angle.'));
}
camBtn.onclick = () => { const o = camP.hidden; camP.hidden = !o; camBtn.setAttribute('aria-expanded', o); if (o) drawCam(); };
rig.onUser = () => { if (!localStorage.forgeKnows) { localStorage.forgeKnows = 1; $('#note').classList.remove('on'); } if (!camP.hidden) { camP.hidden = true; camBtn.setAttribute('aria-expanded', false); } };
$('#snd').onclick = e => { const on = sound.toggle(); e.currentTarget.textContent = on ? 'Sound: on' : 'Sound: off'; e.currentTarget.setAttribute('aria-pressed', on); };

// ---- rooms
const nav = $('#rooms'); nav.append(...ROOMS.map(([k, t]) => h('button', {onclick: () => app.go(k), 'data-room': k}, t)));
app.go = (name, opt) => {
  if (!Object.hasOwn(rooms, name) || (name === app.roomName && !opt?.again)) return; app.freeze(); if (app.roomName) app.hush(); app.room?.leave?.(); app.label(null); app.machine?.spotlight(null); canvas.className = '';
  const box = $('#room'); box.replaceChildren(); box.classList.remove('in'); void box.offsetWidth; box.classList.add('in'); app.roomName = name; for (const b of nav.children) b.toggleAttribute('aria-current', b.dataset.room === name), b.dataset.room === name && b.setAttribute('aria-current', 'page');
  document.body.dataset.room = name; rig.shiftGoal = [0, 0]; rig.upGoal.set(0, 0, 1); app.grid = 0; app.room = rooms[name](app, box, opt) || {}; hash(); if (app.down) stopped(); else if (name === 'idea') app.refresh();
};
const hash = () => { const to = `#/${app.machine?.name || ''}/${app.roomName}`; if (location.hash !== to) history[app.ready ? 'pushState' : 'replaceState'](null, '', to); };
const read = () => { let at = location.hash; try { at = decodeURIComponent(at); } catch {} const [, want, room] = at.split('/'); return {info: want ? app.list.find(x => x.name === want.toLowerCase()) : null, want, room: Object.hasOwn(rooms, room || '') ? room : 'look'}; };
addEventListener('popstate', () => { const {info, room} = read(); if (info && info.name !== app.machine?.name) app.open(info.name, {room}); else app.go(room); });      // Back, Forward and a typed address
/** Remember where every piece is, so the next room can take over without a jump. */
app.freeze = () => {
  const m = app.machine; if (!m) return; m.root.updateMatrixWorld(true); const o = m.links.get(m.rootLink).matrixWorld, c = m.centre.clone().sub(new THREE.Vector3(0, 0, m.z)).applyMatrix4(o), dx = Math.hypot(c.x, c.y) > m.R ? new THREE.Vector3(-c.x, -c.y, 0) : new THREE.Vector3(); rig.carry(dx);
  app.blend = {k: 0, links: new Map([...m.links].map(([n, g]) => { const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3(); g.matrixWorld.decompose(p, q, s); return [n, [p.add(dx), q]]; })), items: new Map(m.items.map(i => [i, [i.group.position.clone(), i.group.quaternion.clone()]]))};
};
function mix(dt) {
  const b = app.blend, m = app.machine; if (!b || !m) return; b.k += dt / .75; if (b.k >= 1) { app.blend = null; return; } const k = b.k * b.k * (3 - 2 * b.k); m.root.updateMatrixWorld(true); const inv = m.root.matrixWorld.clone().invert(), p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3();
  for (const [n, g] of m.links) { const f = b.links.get(n); if (!f) continue; g.matrixWorld.decompose(p, q, s); p.lerp(f[0], 1 - k); q.slerp(f[1], 1 - k); g.matrix.compose(p, q, s.set(1, 1, 1)).premultiply(inv); }
  for (const i of m.items) { const f = b.items.get(i); if (f) { i.group.position.lerp(f[0], 1 - k); i.group.quaternion.slerp(f[1], 1 - k); } } m.root.updateMatrixWorld(true);
}

// ---- machines
const nameB = $('#name'), list = $('#list');
const picture = x => x.thumb ? h('img', {src: `/m/${encodeURIComponent(x.name)}/thumb.png?v=${x.thumb}`, alt: '', loading: 'lazy'}) : h('i.nopic');
app.picture = picture;
const menu = open => { list.hidden = !open; nameB.setAttribute('aria-expanded', open); if (open) { list.replaceChildren(...app.list.filter(x => x.name !== 'toy' || app.machine?.name === 'toy').map(x => h('li', {role: 'option', 'aria-selected': String(x.name === app.machine?.name)}, h('button', {onclick: () => { menu(false); app.open(x.name); }}, picture(x), h('div', naming(x.title)[0], h('span', x.name === 'toy' ? 'A test block, not a robot' : x.items ? `${count(x.motors || 0, 'motor')}, ${count(x.items - x.screws, 'part')}, ${count(x.screws, 'screw')}` : 'Not drawn yet')))))); const now = list.querySelector('[aria-selected=true] button') || list.querySelector('button'); now?.focus({preventScroll: true}); now?.scrollIntoView({block: 'center'}); } };
nameB.onclick = () => menu(list.hidden); addEventListener('pointerdown', e => { if (!e.target.closest('#who')) menu(false); if (!e.target.closest('#hud')) rig.onUser(); });
const stopped = () => app.note('The forge server has stopped. Open start.command again.', null, 1e9);
app.refresh = async () => {
  try { app.list = await (await fetch('/api/machines')).json(); if (app.down) { app.down = false; document.body.classList.remove('down'); app.note('The forge is back.'); } }
  catch { if (!app.down) { app.down = true; document.body.classList.add('down'); stopped(); } } return app.list;
};
app.open = async (name, opt = {}) => {
  const info = app.list.find(x => x.name === name) || app.list.find(x => x.items) || app.list[0]; if (!info) return blank();
  const token = app.token = {}; let n = 0; const bar = $('#veilbar i'); stage.fadeTo = app.machine ? .12 : 0; let m;
  try { m = await Machine.load(info, () => { bar.style.width = ++n * 9 + '%'; }); } catch (e) { console.error(e); stage.fadeTo = 1; await app.refresh(); if (app.down) stopped(); else app.note(`${info.title} could not be opened.`); if (app.machine) history.replaceState(null, '', `#/${app.machine.name}/${app.roomName}`); return; }
  if (app.token !== token) return m.dispose(); const room = opt.room || app.roomName || 'look'; app.room?.leave?.(); app.room = null; app.roomName = ''; app.machine?.dispose(); app.blend = null; app.machine = m; stage.scene.add(m.root); mountFace(m);
  document.documentElement.style.setProperty('--a', m.accent); const [short, rest] = naming(m.title); nameB.firstElementChild.textContent = short; document.title = `${m.title}, Forge`;
  const mot = m.joints.filter(j => j.servo).length, scr = m.items.filter(i => i.isScrew).length; const fact = m.empty ? ['Not drawn yet.'] : [m.blurb || rest ? h('span', m.blurb || rest + '.') : null, `${count(mot, 'motor')}, ${count(m.items.length - scr, 'part')}, ${count(scr, 'screw')}, ${grams(m.data.mass_g)}.`].filter(Boolean);
  $('#facts').replaceChildren(...fact); stage.setSize(m.R, m.H); stage.follow(0, 0); rig.up.set(0, 0, 1); rig.setHome(m.centre, m.R); rig.reset(); rig.c.az = rig.g.az - .5; rig.c.el = .34; rig.c.d = rig.g.d * 1.35; rig.c.t.copy(rig.g.t); rig.touched = 0; rig.auto = !calm; rig.az0 = rig.g.az;
  app.go(room, opt); stage.fadeTo = 1; $('#veil').classList.add('off'); app.ready = performance.now(); return m;
};
function mountFace(m) { face.style = m.data.meta?.eyes || 'round'; face.key = ''; app.faces = []; for (const i of m.items) for (const x of [...i.meshes]) if (x.material.userData.look === 'screen') { const out = i.centre.clone().sub(m.centre).setZ(0).normalize(), f = face.mount(x, out.lengthSq() ? out : new THREE.Vector3(1, 0, 0), i); if (f) { i.group.add(f); app.faces.push(f); } } }
function blank() { $('#veil').classList.add('off'); nameB.firstElementChild.textContent = 'Forge'; $('#facts').textContent = 'No machines yet.'; app.go('idea'); stage.fadeTo = 1; }
setInterval(async () => {                                    // a machine being made elsewhere shows up by itself
  if (document.hidden || app.busy) return; const old = app.machine?.info, was = app.list; await app.refresh(); const now = app.list.find(x => x.name === old?.name); if (!now || !old) return;
  if ((now.files['machine.glb'] || 0) > (old.files['machine.glb'] || 0)) { if (app.machine.empty) app.open(now.name); else if (app.told !== now.files['machine.glb']) { app.told = now.files['machine.glb']; app.note(`A newer ${now.title} is ready.`, ['Load it', () => app.open(now.name)], 9000); } }
}, 8000);

// ---- keys
addEventListener('click', e => { const b = e.detail && e.target.closest?.('button'); if (b && b === document.activeElement) b.blur(); });      // after a mouse click Space belongs to the room again, not to the button
addEventListener('keydown', e => {
  if (e.target.matches?.('textarea,input:not([type=range])') || e.metaKey || e.ctrlKey || e.altKey) return; if (e.key === 'Escape') { if (!list.hidden) { menu(false); nameB.focus(); return; } rig.onUser(); }
  if (app.room?.key?.(e, true)) { e.preventDefault(); return; } const k = e.key.toLowerCase(), A = Object.keys(ANGLES)[+k - 1];
  if (k === 'f') rig.frame(); else if (k === 'r') rig.reset(); else if (k === 'o') orbit(); else if (A) { rig.auto = false; rig.angle(A); }
});
addEventListener('keyup', e => app.room?.key?.(e, false)); addEventListener('blur', () => app.room?.blur?.());

// ---- loop
let last = performance.now();
function frame(now) {
  requestAnimationFrame(frame); if (app.still) { last = now; return; } const dt = Math.min((now - last) / 1000, .1); last = now; app.tick(dt);
}
app.tick = dt => {                                           // film/live.mjs calls this itself, one film picture at a time
  app.t += dt; app.frames++; app.dt = dt;
  try { app.room?.update?.(dt, app.t); mix(dt); app.machine?.tint(dt); app.machine?.wires?.update(dt, app.roomName !== 'drive'); face.update(dt, app.t); const g = stage.fu.uGrid; g.value += ((app.grid || 0) - g.value) * (1 - Math.exp(-dt * 4)); rig.update(dt); stage.relight(rig.c.az, dt); app.room?.after?.(dt);
    // tests without a GPU: everything lives at full rate, the picture is drawn only when one is asked for (app.draw)
    if (window.FORGE_LEAN && !app.draw) { stage.fade = stage.fadeTo; stage.scene.updateMatrixWorld(); } else { stage.render(dt, app.t); if (app.draw) app.draw--; } }
  catch (e) { if (app.errors.push(String(e.stack || e)) < 4) console.error(e); }
};
requestAnimationFrame(frame);
document.addEventListener('gesturestart', e => e.preventDefault());

(async () => {
  await Promise.all([app.refresh(), document.fonts.load('700 40px "Archivo Variable"')]); const {info, want, room} = read();
  await app.open(info?.name || app.list.find(x => x.name === 'tuck' && x.items)?.name || app.list.find(x => x.name === 'sesame' && x.items)?.name, {room, arrive: !calm && room === 'look'});          // the first thing you see is the robot putting itself together
   if (want && !info) app.note(`There is no machine called ${want.slice(0, 40)}.`, null, 6000); app.engine(); if (!localStorage.forgeKnows && app.roomName === 'look') setTimeout(() => localStorage.forgeKnows || app.roomName !== 'look' || app.note('Drag to turn it, scroll to come closer, click a part to see what it is.', null, 12000), 1800);
  const s = await fetch('/api/state').then(r => r.json()).catch(() => ({})); if (s.running) app.note('An idea is still being forged.', ['See it', () => app.go('idea')], 7000);
})();
