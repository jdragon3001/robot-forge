// Pictures of rooms, full size: node app/test/see.mjs <out folder> spot/wiring 'spot/build:7.3' 'spot/wiring:wire=red wire from connector 3 ...' spot/drive:w (holds that key)
import {serve, browser} from './harness.mjs'; import fs from 'node:fs';
const [out, ...what] = process.argv.slice(2), [w, h] = (process.env.SIZE || '1440x900').split('x').map(Number); fs.mkdirSync(out, {recursive: true});
const s = await serve(), B = await browser(s.url, {w, h}); let last = '';
try {
  for (const x of what) {
    const [room, at] = x.split(':'); if (room !== last) await B.open(room); last = room; const wait = +(process.env.WAIT || 2500);
    if (at && room.endsWith('build')) await B.p.evaluate(a => { const [n, j] = a.split('.').map(Number), r = __forge.room; r.go(r.moves.findIndex(s => s.n === n), j || 0); }, at);
    else if (at && room.endsWith('wiring')) await B.p.evaluate(a => { const T = __forge.machine.wiring.table; __forge.room.pickRow(T[+a]); }, at);
    else if (at && room.endsWith('drive')) { await B.p.waitForFunction(() => __forge.room.sim, null, {timeout: 60000}); await B.p.waitForTimeout(2500); for (const k of at.split('')) await B.p.keyboard.down(k); await B.p.waitForTimeout(wait); console.log(await B.p.evaluate(() => { const s = __forge.room.sim, p = s.pos(s.root); return `t ${s.t.toFixed(1)} s at ${p.toArray().map(x => x.toFixed(3))} cmd ${s.cmd.v} ${s.cmd.w} edge ${s.seen}`; })); }
    await B.p.waitForTimeout(room.endsWith('drive') && at ? 100 : wait); const f = `${out}/${x.replace(/[^\w.]+/g, '_')}.png`; await B.shot(f); console.log(f, await B.p.evaluate(() => __forge.errors.slice(0, 2).join(' ')));
  }
} finally { await B.close(); s.stop(); } if (B.errors.length) console.log('errors', [...new Set(B.errors)].slice(0, 5));
