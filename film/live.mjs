// The film, taken from the app itself: every picture is a fixed step of time, so it is smooth however slow the computer is.
// node film/live.mjs [--draft] [--only name,name] [--out out/film.mp4]      sound: film/sound.py
import {spawn, spawnSync} from 'node:child_process'; import fs from 'node:fs'; import {serve, browser, ROOT} from '../app/test/harness.mjs';
const arg = k => { const i = process.argv.indexOf(k); return i < 0 ? null : process.argv[i + 1] || true; }, draft = process.argv.includes('--draft'), only = arg('--only')?.split(','), out = arg('--out') || (draft ? ROOT + '/.tmp/film/draft.mp4' : ROOT + '/out/film.mp4');
const [w, h] = draft ? [960, 540] : [1920, 1080], FPS = draft ? 15 : 30, tmp = ROOT + '/.tmp/film'; fs.mkdirSync(tmp, {recursive: true});
const bom = JSON.parse(fs.readFileSync(ROOT + '/machines/tuck/build/bom.json')), M = JSON.parse(fs.readFileSync(ROOT + '/machines/tuck/build/machine.json')), idea = JSON.parse(fs.readFileSync(ROOT + '/machines/mochi/brief.json')).idea.split(/(?<=[.!?])\s/)[0];
const motors = M.joints.filter(j => j.servo).length, screws = M.items.filter(i => i.kind === 'screw').length, parts = M.items.length - screws;
// words: [from, to, big, small]; **this** takes the accent colour. go runs once in the page, each runs before every picture with t in seconds.
const S = [
  {name: 'meet', at: 'tuck/look', s: 5, words: [[1.2, 4.8, 'Meet **Tuck.**', 'A pocket tortoise you print and build']], sounds: [[.1, 'swell', 1], [1.6, 'chirp', 1]],
    each: t => { const r = __forge.rig, k = t / 5; r.g.az = .95 - .5 * k; r.g.el = .1 + .1 * k; r.g.d = r.fit(r.home.radius) * (1.16 - .1 * k); r.shiftGoal = [0, .1]; __forge.stage.fade = Math.min(1, t / 1.4); __forge.face.rest(t < 1.5 ? 'sleep' : 'happy'); }},
  {name: 'face', at: 'tuck/look', s: 3.5, words: [[.4, 3.3, `**${motors}** small motors`, `${Math.round(M.mass_g)} grams, walks by itself`]], sounds: [[.5, 'servo', 1], [1.7, 'servo', .8], [2.2, 'chirp', .8]],
    go: () => { const a = __forge, m = a.machine, i = m.items.find(i => i.name === 'head'); a.rig.focus(m.worldOf(i), i.r * 2.25); a.rig.shiftGoal = [0, .15]; }, each: t => { __forge.rig.g.az = .1 + t * .09; __forge.rig.g.el = .08; __forge.face.rest(t < 2.1 ? 'look' : 'happy'); }},
  {name: 'apart', at: 'tuck/look', s: 11, words: [[.5, 3.4, 'Every **part.**', ''], [3.8, 6.8, `**${parts}** parts, **${screws}** screws`, 'Checked: nothing overlaps, every screw can be reached'], [7.3, 10.7, 'Back in **order.**', '']], sounds: [[.4, 'whoosh', 1], ...Array.from({length: 16}, (_, i) => [.7 + i * .16, 'tick', .5]), ...Array.from({length: 14}, (_, i) => [7.7 + i * .17, i % 3 ? 'tick' : 'snap', .7])],
    each: t => { const a = __forge; a.room.e = t > .3 && t < 6.9 ? 1 : 0; a.rig.g.az = .3 + t * .085; a.rig.g.el = .16; a.rig.shiftGoal = [0, .09]; }},
  {name: 'build', at: 'tuck/build', s: 7.5, words: [[.3, 7.2, 'It shows you **how.**', `${M.steps.length} steps, every screw in its place`]], sounds: [[.8, 'snap', .7], [1.6, 'servo', .4], [3.2, 'snap', .7], [4, 'servo', .4], [5.7, 'snap', .7], [6.5, 'servo', .4]],
    go: () => { __forge.room.go(5); __forge.room.time = 1; }, each: t => { const r = __forge.room, k = t < 2.5 ? 5 : t < 5 ? 6 : 8, a = __forge.rig; if (r.k !== k) { r.go(k); } r.time = .9 + (t % 2.5) * (r.T - .9) / 2.6; a.shiftGoal = [0, .1]; a.g.az += .0012; }},
  {name: 'walk', at: 'tuck/drive', s: 6.5, words: [[.5, 6.2, 'It **walks.**', '100 of 100 simulated runs of one metre']], sounds: [...Array.from({length: 14}, (_, i) => [.2 + i * .44, 'servo', .5]), ...Array.from({length: 18}, (_, i) => [.4 + i * .33, 'step', .6])],
    go: () => document.body.dispatchEvent(new KeyboardEvent('keydown', {key: 'w', bubbles: true})), each: t => { const r = __forge.rig; r.shiftGoal = [0, .1]; r.g.az = 1.0 - t * .09; r.g.el = .13; r.g.d = r.fit(r.home.radius) * .84; }},
  {name: 'ball', at: 'tuck/drive', s: 5.5, words: [[.3, 2.4, 'Throw a **ball** at it.', ''], [2.9, 5.2, 'STANDS', 'in the same physics']], sounds: [[1.25, 'thud', 1], [1.4, 'servo', 1], [2.65, 'thud', 1], [2.8, 'servo', 1]],
    go: () => { window.__threw = 0; }, each: t => { const a = __forge, r = a.rig; r.shiftGoal = [0, .1]; r.g.az = .7 + t * .05; r.g.el = .16; r.g.d = r.fit(r.home.radius) * .85; const n = t >= 2.4 ? 2 : t >= 1 ? 1 : 0; if (window.__threw < n) { window.__threw = n; a.room.throwIt(); } }},
  {name: 'parts', at: 'tuck/parts', s: 4.5, ui: true, words: [], sounds: [[.4, 'whoosh', .6]], each: t => { const l = document.querySelector('.ledger'); l.scrollTop = Math.max(0, t - 1.4) ** 1.4 * 120; __forge.rig.g.az = .4 + t * .08; }},
  {name: 'guest', at: 'mochi/look', s: 5.5, words: [[.4, 5.2, 'Or type **your own.**', `“${idea}”`]], sounds: [[.6, 'servo', .8], [2.4, 'servo', .8], [3.6, 'chirp', 1]],
    each: t => { const a = __forge, r = a.rig, m = a.machine; r.g.az = .7 - t * .09; r.g.el = .12; r.g.d = r.fit(r.home.radius) * 1.28; r.shiftGoal = [0, .1]; const J = m.joints.filter(j => j.servo); J.forEach((j, i) => { m.stand[j.name] = i ? .22 * Math.sin(t * 1.5) : .55 * Math.sin(t * 1.15 - .6); }); a.face.rest(t < 3.4 ? 'look' : 'happy'); }},
  {name: 'end', at: 'tuck/look', s: 5, words: [[.4, 4.9, '**Tuck**', `Print it. Build it.   $${bom.share_usd.toFixed(0)} of parts in one robot`]], sounds: [[.1, 'swell', .7], [2.2, 'chirp', 1]],
    each: t => { const a = __forge, r = a.rig; r.g.az = .3 + t * .05; r.g.el = .16; r.shiftGoal = [0, .1]; r.g.d = r.fit(r.home.radius) * (1.14 + t * .02); a.stage.fade = Math.min(1, (5 - t) / 1); a.stage.fadeTo = a.stage.fade; a.face.rest(t < 2.1 ? 'look' : 'happy'); }},
].filter(x => !only || only.includes(x.name));
const s = await serve(), mp4 = tmp + '/silent.mp4', events = [], cuts = []; let T = 0, failed = 0;
const css = `header,#hud,#note,#tag,#leader,#veil,#force{display:none!important}body:not(.ui) #room{display:none!important}body.ui .ledger{top:70px;bottom:60px;zoom:1.12;width:46vw}
#cap{position:fixed;left:0;right:0;bottom:8.5vh;text-align:center;z-index:9;pointer-events:none;text-shadow:0 0 4vh #000,0 0 1vh #000}#cap b{display:block;font-stretch:125%;font-weight:700;font-size:8.4vh;line-height:1.05;letter-spacing:-.03em}#cap b i{font-style:normal;color:var(--a)}#cap span{display:block;color:#c9c3b8;font-size:3.1vh;margin-top:1.4vh}`;
async function shoot(x, n) {                                     // one shot, in its own browser, into its own file
  const file = `${tmp}/shot_${n}.mp4`, B = await browser(s.url, {w, h}), p = B.p, ff = spawn('ffmpeg', ['-v', 'error', '-y', '-f', 'image2pipe', '-framerate', String(FPS), '-c:v', 'mjpeg', '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '17', '-threads', '2', file], {stdio: ['pipe', 'inherit', 'inherit']});
  try {
    await B.open(x.at); await p.addStyleTag({content: css}); await p.evaluate(([ui]) => { document.body.classList.toggle('ui', !!ui); const c = document.createElement('div'); c.id = 'cap'; document.body.append(c); localStorage.forgeKnows = 1; __forge.rig.user(); }, [x.ui]);
    if (x.at.endsWith('drive')) await p.waitForFunction(() => __forge.room.sim, null, {timeout: 60000}); await p.waitForTimeout(900);
    await p.evaluate(([go, each]) => { __forge.still = true; __forge.stage.lock = true; window.__each = eval(each); if (go) eval(go)(); for (let i = 0; i < 90; i++) { __each(0); __forge.tick(1 / 60); } Object.assign(__forge.rig.c, __forge.rig.g, {t: __forge.rig.g.t.clone()}); if (__forge.room.sim) __forge.freeze2 = null; }, [x.go ? String(x.go) : null, String(x.each)]);
    const N = Math.round(x.s * FPS), t0 = Date.now(); let fell = false;
    for (let f = 0; f < N; f++) {
      const t = f / FPS; fell = await p.evaluate(([t, words, sub, fell]) => {
        for (let i = 0; i < sub; i++) { __each(t + i / 60); __forge.tick(1 / 60); } const a = words.find(q => t >= q[0] && t < q[1]), c = document.querySelector('#cap'); const now = fell || (__forge.room.sim?.fell > .1);
        if (a) { const big = a[2] === 'STANDS' ? (now ? 'It can **fall.**' : 'Still **standing.**') : a[2], k = big + a[3]; if (c.dataset.k !== k) { c.dataset.k = k; const b = document.createElement('b'), s = document.createElement('span'); big.split('**').forEach((q, i) => { const e = document.createElement(i % 2 ? 'i' : 'em'); e.style.fontStyle = 'normal'; e.textContent = q; b.append(e); }); s.textContent = a[3]; c.replaceChildren(b, s); } const e = Math.min(1, (t - a[0]) / .45, (a[1] - t) / .3); c.style.opacity = e; c.style.transform = `translateY(${(1 - Math.min(1, (t - a[0]) / .6)) ** 3 * 2.4}vh)`; } else c.style.opacity = 0; return now;
      }, [t, x.words, 60 / FPS, fell]);
      const jpg = await p.screenshot({type: 'jpeg', quality: 96, timeout: 120000}); if (!ff.stdin.write(jpg)) await new Promise(r => ff.stdin.once('drain', r));
    }
    console.log(`${x.name}: ${N} pictures, ${((Date.now() - t0) / N).toFixed(0)} ms each${fell ? ', it fell' : ''}`);
    const E = [...await p.evaluate(() => __forge.errors), ...B.errors]; if (E.length) { failed++; console.log('errors', x.name, E.slice(0, 3)); }
  } finally { ff.stdin.end(); await new Promise(r => ff.once('close', r)); await B.close(); }
}
for (const x of S) { cuts.push(T); for (const [t, k, g] of x.sounds) events.push([T + t, k, g]); T += x.s; }
const todo = S.map((x, n) => [x, n]); try { await Promise.all([0, 1, 2].map(async () => { for (let q; (q = todo.shift());) await shoot(...q); })); } finally { s.stop(); }      // three shots at a time
if (failed) process.exit(1);
fs.writeFileSync(tmp + '/shots.txt', S.map((_, n) => `file 'shot_${n}.mp4'`).join('\n'));
fs.writeFileSync(tmp + '/sound.json', JSON.stringify({s: T, events, cuts})); const run = (c, a) => { const r = spawnSync(c, a, {cwd: ROOT, stdio: 'inherit'}); if (r.status) process.exit(1); };
run(ROOT + '/.venv/bin/python', ['-c', "import json; from film import sound; d = json.load(open('.tmp/film/sound.json')); sound.mix('.tmp/film/sound.wav', d['s'], [tuple(e) for e in d['events']], d['cuts'])"]);
run('ffmpeg', ['-v', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', tmp + '/shots.txt', '-c', 'copy', mp4]); run('ffmpeg', ['-v', 'error', '-y', '-i', mp4, '-i', tmp + '/sound.wav', '-c:v', 'copy', '-c:a', 'aac', '-b:a', '192k', '-shortest', '-movflags', '+faststart', out]); console.log(out, T, 's');
