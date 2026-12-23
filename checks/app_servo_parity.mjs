// The browser's servo and gait must give the same numbers as forge/servo.py and forge/train.py, on a rough recorded run.
import {spawnSync} from 'node:child_process'; import {ServoBank, PARTS} from '../app/src/servo.js'; import {gaitTargets, net, readGait, KeyWalker} from '../app/src/walk.js'; import {ROOT} from '../app/test/harness.mjs';
const py = `
import json, sys, dataclasses, numpy as np
sys.path.insert(0, 'forge'); import servo as S, train as T
rng = np.random.default_rng(7); n, N, dt = 8, 6000, .002
def run(ps, v, r):
    b = S.ServoBank(ps, dt, v_source=v, r_source=r); q0 = rng.uniform(-.5, .5, n); b.reset(q0); q, qd = q0.copy(), np.zeros(n); tgt = q0.copy(); rec = dict(params=[dataclasses.asdict(p) for p in ps], v=v, r=r, q0=q0.tolist(), steps=[], out=[])
    for k in range(N):
        if k % 37 == 0: tgt = rng.uniform(-1.9, 1.9, n)
        rec['steps'].append([tgt.tolist(), q.tolist(), qd.tolist()]); tau = b.torque(tgt, q, qd)
        rec['out'].append([tau.tolist(), b.frictionloss.tolist(), b.current.tolist(), b.temperature.tolist(), b.stall_fraction.tolist(), b.v])
        qdd = (tau - np.clip(qd * 50, -1, 1) * b.frictionloss - .002 * qd + (rng.normal(0, .05, n) if k % 11 == 0 else 0)) / 9e-4; qd = np.clip(qd + qdd * dt, -14, 14); q = q + qd * dt
    return rec
out = dict(nominal=run([S.MG90S] * n, 5.0, .15), mixed=run([S.MG90S.sample(rng) for _ in range(6)] + [S.MG92B] * 2, 4.8, .3), base=[dataclasses.asdict(S.MG90S), dataclasses.asdict(S.MG92B)])
legs = dict(swing=np.array([0, 2, 4, 6]), lift=np.array([1, 3, 5, 7]), swing_sign=np.array([1., -1, 1, -1]), lift_sign=np.array([1., 1, -1, -1])); g = []
for _ in range(400):
    p = rng.uniform(T.G_LO, T.G_HI); o = np.array(T.PHASES[['trot', 'walk', 'crawl', 'bound'][rng.integers(4)]], float); ph = rng.uniform(); gain = rng.uniform(-1.4, 1.4, 4) * (rng.uniform() > .1); ne = rng.uniform(-.3, .3, 8)
    g.append([dict(zip(T.GP, p.tolist())), o.tolist(), ph, gain.tolist(), ne.tolist(), T.gait_targets(p[None], o[None], np.array([ph]), gain[None], legs, ne)[0].tolist()])
W = [(rng.normal(size=(18, 64)), rng.normal(size=64)), (rng.normal(size=(64, 64)) * .2, rng.normal(size=64)), (rng.normal(size=(64, 8)) * .1, rng.normal(size=8) * .1)]
c = T.Controller('x', {}, T.G_0, 'trot', .1, W, rng.normal(size=18), rng.uniform(.5, 2, 18)); obs = rng.normal(size=(50, 18))
out.update(gait=g, legs={k: v.tolist() for k, v in legs.items()}, net=dict(layers=[dict(W=w.T.tolist(), b=b.tolist()) for w, b in W], mean=c.mean.tolist(), std=c.std.tolist(), obs=obs.tolist(), act=c.act(obs).tolist()))
json.dump(out, sys.stdout)`;
const r = spawnSync(ROOT + '/.venv/bin/python', ['-c', py], {cwd: ROOT, maxBuffer: 1 << 30, encoding: 'utf8'}); if (r.status) { console.error(r.stderr); process.exit(1); }
const D = JSON.parse(r.stdout); let bad = 0; const say = (n, worst, lim) => { const ok = worst < lim; bad += !ok; console.log(ok ? 'ok  ' : 'FAIL', n.padEnd(44), 'largest difference', worst.toExponential(2)); }, mx = (a, b) => a.reduce((m, x, i) => Math.max(m, Math.abs(x - b[i])), 0);
[PARTS.mg90s, PARTS.mg92b].forEach((p, i) => say(`${p.name} constants`, Math.max(...Object.keys(D.base[i]).filter(k => k !== 'name').map(k => k in p ? Math.abs(p[k] - D.base[i][k]) : Infinity)), 1e-15));
for (const k of ['nominal', 'mixed']) {
  const t = D[k], b = new ServoBank(t.params, .002, {v_source: t.v, r_source: t.r}); b.reset(t.q0); const w = [0, 0, 0, 0, 0, 0]; let peak = 0;
  t.steps.forEach(([tg, q, qd], i) => { const tau = b.torque(tg, q, qd), o = t.out[i], id = [...Array(b.n).keys()]; [mx([...tau], o[0]), mx([...b.frictionloss], o[1]), mx(id.map(j => b.current(j)), o[2]), mx([...b.temperature], o[3]), mx(id.map(j => b.load(j)), o[4]), Math.abs(b.v - o[5])].forEach((x, j) => { w[j] = Math.max(w[j], x); }); peak = Math.max(peak, ...o[0].map(Math.abs)); });
  if (peak < .05) { console.log('FAIL the recorded run is too gentle to prove anything'); bad++; } ['torque N m', 'friction N m', 'current A', 'temperature C', 'load', 'bus V'].forEach((n, j) => say(`${k} bank, ${t.steps.length} steps, ${n}`, w[j], 1e-9));
}
say('gait targets, 400 random gaits', Math.max(...D.gait.map(g => mx(gaitTargets(g[0], g[1], g[2], g[3], D.legs, g[4]), g[5]))), 1e-12);
say('controller network', Math.max(...D.net.obs.map((o, i) => mx(net(D.net.layers, D.net.mean, D.net.std, o), D.net.act[i]))), 1e-12);
const kw = new KeyWalker(readGait({loop: [[['a', 90 + 90 / Math.PI]], [['a', 90 - 90 / Math.PI]]], servo_ms: 20, frame_ms: 80}, [{name: 'a', centre_deg: 90}]), ['a'], [0]), seq = Array.from({length: 12}, () => kw.tick({v: 1, w: 0})[0]); say('key-pose gait timing', mx(seq, [.5, .5, .5, .5, .5, -.5, -.5, -.5, -.5, -.5, .5, .5]), 1e-12);
console.log(bad ? `${bad} differences` : 'browser and Python agree'); process.exit(bad ? 1 : 0);
