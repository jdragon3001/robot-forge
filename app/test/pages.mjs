// A picture for every action that adds a part or a wire, on white paper, for the printed guide.   node app/test/pages.mjs spot [7.3 7.4 ...]
import {serve, browser, ROOT} from './harness.mjs'; import fs from 'node:fs';
const [name, ...only] = process.argv.slice(2), dir = `${ROOT}/machines/${name}/build/guide`; fs.mkdirSync(dir, {recursive: true}); if (!only.length) for (const f of fs.readdirSync(dir)) if (/^move_.*jpg$/.test(f)) fs.rmSync(`${dir}/${f}`);
const s = await serve(), B = await browser(s.url, {w: 840, h: 630, reduced: true}); let n = 0;
try {
  await B.open(name + '/build'); const all = await B.p.evaluate(() => { document.body.classList.add('paper'); const f = __forge; f.stage.onPaper(); f.rig.plain = true; f.blend = null; f.machine.wires?.cores.forEach(c => { c.dimmed = -1; }); f.still = true; return f.room.moves.flatMap((s, i) => s.moves.map((v, j) => ({i, j, id: `${s.n}.${j}`, on: v.items.size > 0 || v.cores.length > 0 || v.lit.size > 0}))).filter(x => x.on); });
  for (const x of all) {
    if (only.length && !only.includes(x.id)) continue;
    await B.p.evaluate(({i, j}) => { const f = __forge, r = f.room; r.go(i, j); r.time = 1e3; f.rig.home.radius *= r.moves[i].moves[j].cores.length ? .8 : .6; f.rig.frame(); f.rig.auto = false; for (const t of f.machine.items) t.dim = 2; for (let k = 0; k < 40; k++) { f.rig.shiftGoal = [0, 0]; f.room.update(.1, 1); f.machine.tint(.1); f.machine.wires?.update(.1); f.rig.update(.1); f.stage.relight(f.rig.c.az, .1); } f.stage.fade = 1; f.tick(.016); f.tick(.016); }, x);
    await B.p.screenshot({path: `${dir}/move_${x.id.replace('.', '_')}.jpg`, type: 'jpeg', quality: 82}); n++;
  }
  if (!only.length) { await B.p.evaluate(() => { const f = __forge; f.go('look'); f.rig.plain = true; f.rig.home.radius *= .72; f.rig.frame(); for (let k = 0; k < 60; k++) { f.blend = null; f.rig.auto = false; f.tick(.05); } }); await B.p.screenshot({path: `${dir}/whole.jpg`, type: 'jpeg', quality: 86}); }
  const bad = await B.p.evaluate(() => __forge.errors.slice(0, 3)); if (bad.length || B.errors.length) { console.log('errors', bad, B.errors.slice(0, 3)); process.exitCode = 1; }
} finally { await B.close(); s.stop(); } console.log(`${n} pictures in ${dir}`);
