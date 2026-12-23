// Starts the app server on a free port of ours and an installed Chrome, headless, on the real GPU. Always closes both.
import {chromium} from 'playwright-core'; import {spawn} from 'node:child_process'; import path from 'node:path'; import {fileURLToPath} from 'node:url'; import fs from 'node:fs';
export const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
export async function serve({port = 5171, env = {}} = {}) {
  const py = fs.existsSync(ROOT + '/.venv/bin/python') ? ROOT + '/.venv/bin/python' : 'python3'; let p, ok;
  for (; port < 5175; port++) { p = spawn(py, ['app/server.py', '--port', String(port)], {cwd: ROOT, env: {...process.env, ...env}, stdio: ['ignore', 'pipe', 'pipe']}); ok = await new Promise(r => { p.stdout.once('data', () => r(true)); p.once('exit', () => r(false)); }); if (ok) break; }
  if (!ok) throw new Error('no free port from 5171 to 5174'); const stop = () => { p.kill('SIGTERM'); }; process.once('exit', stop); return {url: `http://127.0.0.1:${port}/`, port, stop};
}
export async function browser(url, {w = 1280, h = 800, dpr = 1, reduced = false} = {}) {
  const b = await chromium.launch(process.platform === 'darwin' ? {channel: 'chrome', headless: true, args: ['--use-angle=metal', '--enable-gpu', '--mute-audio']} : {headless: true, args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist', '--mute-audio']}); const c = await b.newContext({viewport: {width: w, height: h}, deviceScaleFactor: dpr, reducedMotion: reduced ? 'reduce' : 'no-preference'}); const p = await c.newPage(), errors = [], lean = process.platform !== 'darwin'; if (lean) await p.addInitScript(() => { window.FORGE_LEAN = true; });
  p.on('console', m => { if (m.type() === 'error') errors.push(m.text()); }); p.on('pageerror', e => errors.push(String(e.stack || e))); p.on('response', r => { if (r.status() >= 400) errors.push(r.status() + ' ' + r.url()); });
  const open = async hash => { await p.goto('about:blank'); await p.goto(url + '#/' + hash); await p.waitForFunction(() => window.__forge?.ready, null, {timeout: 150000}); await p.evaluate(() => { __forge.stage.lock = true; }); }; const shot = async path => { if (lean) { await p.evaluate(() => { __forge.draw = 2; }); await p.waitForFunction(() => !__forge.draw, null, {timeout: 150000}); } await p.evaluate(() => { __forge.still = true; }); try { await p.screenshot({path, timeout: 150000}); } finally { await p.evaluate(() => { __forge.still = false; }); } }; return {b, p, errors, open, shot, close: () => b.close()};
}
