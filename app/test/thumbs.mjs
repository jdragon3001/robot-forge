// Small pictures for the list of machines: machines/<name>/build/thumb.png. node app/test/thumbs.mjs [name ...]
import {serve, browser, ROOT} from './harness.mjs';
const s = await serve(), B = await browser(s.url, {w: 400, h: 320});
try {
  const names = process.argv.length > 2 ? process.argv.slice(2) : await (await fetch(s.url + 'api/machines')).json().then(l => l.filter(m => m.items).map(m => m.name));
  for (const n of names) {
    await B.open(n + '/look'); await B.p.addStyleTag({content: 'header,#room,#hud,#note,#tag,#leader{display:none!important}'}); await B.p.waitForTimeout(3500);
    await B.p.evaluate(() => { const r = __forge.rig; r.auto = false; r.g.az = r.c.az = .42; r.g.d *= .8; }); await B.p.waitForTimeout(1200); await B.shot(`${ROOT}/machines/${n}/build/thumb.png`); console.log(n);
  }
} finally { await B.close(); s.stop(); }
