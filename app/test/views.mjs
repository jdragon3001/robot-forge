// One strip of four pictures with a fixed camera, for before and after: node app/test/views.mjs <name> <out.png>
import {serve, browser} from './harness.mjs'; import {execFileSync} from 'node:child_process'; import fs from 'node:fs'; import os from 'node:os'; import path from 'node:path';
const [name, out] = process.argv.slice(2); if (!out) { console.error('node app/test/views.mjs <name> <out.png>'); process.exit(2); }
const s = await serve(), B = await browser(s.url, {w: 640, h: 560}), dir = fs.mkdtempSync(path.join(os.tmpdir(), 'views-')), files = [];
try {
  await B.open(name + '/look'); await B.p.addStyleTag({content: 'header,#room,#hud,#note,#tag,#leader{display:none!important}'}); await B.p.waitForTimeout(3500);
  for (const [k, az] of [['front', 0], ['corner', .7], ['side', 1.571], ['back', 2.7]]) {
    await B.p.evaluate(az => { const r = __forge.rig; r.auto = false; r.g.az = r.c.az = az; r.g.el = r.c.el = .15; }, az); await B.p.waitForTimeout(700); files.push(path.join(dir, k + '.png')); await B.shot(files.at(-1));
  }
} finally { await B.close(); s.stop(); }
execFileSync('ffmpeg', ['-v', 'error', '-y', ...files.flatMap(f => ['-i', f]), '-filter_complex', 'hstack=4', out]); fs.rmSync(dir, {recursive: true}); console.log(out);
