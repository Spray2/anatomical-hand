// Longer practice for hard passages: a random search on the corrections of single notes, starting from practice.json.
// Every trial plays the whole piece; a wrong key changes the notes of the finger that touched it, and a change is kept only if
// the whole performance gets better, also with the starts moved by a random +-1 ms (so that luck is not learnt).
// Usage: node tests/piano_practice.mjs <piece> [seconds] [workers] [seed]
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort, workerData } from 'node:worker_threads';

const PUB = fileURLToPath(new URL('../public/', import.meta.url));
if (!isMainThread) {
  const { default: loadMujoco } = await import('../public/vendor/mujoco/mujoco.js');
  const { Player } = await import('../public/piano/player.js'), { Action } = await import('../public/piano/action.js'), { SCORES, toNotes } = await import('../public/piano/scores.js');
  const mj = await loadMujoco();
  for (const d of ['/model', '/model/meshes', '/piano']) mj.FS.mkdir(d);
  for (const f of fs.readdirSync(`${PUB}model/meshes`)) mj.FS.writeFile(`/model/meshes/${f}`, fs.readFileSync(`${PUB}model/meshes/${f}`));
  mj.FS.writeFile('/piano/duo.xml', fs.readFileSync(`${PUB}piano/duo.xml`));
  const model = mj.MjModel.from_xml_path('/piano/duo.xml'), data = new mj.MjData(model), cfg = JSON.parse(fs.readFileSync(`${PUB}piano/keys.json`));
  const player = new Player(mj, model, data, cfg), notes = toNotes(SCORES[workerData.what]);
  Object.assign(player.par, workerData.par);
  const action = new Action(cfg, (k) => { const j = player.id('JOINT', `key${k}`); return { q: model.jnt_qposadr[j], v: model.jnt_dofadr[j] }; });
  parentPort.on('message', ({ id, fix, jitter }) => {
    player.fix = new Map(fix.map(([i, c]) => [i, { ...c, dt: c.dt + (jitter?.[i] ?? 0) }])); player.load(notes); player.reset(); action.reset();
    const strikes = [];
    while (data.time < player.duration) { player.step(); action.step(data.time, model.opt.timestep, data.qpos, data.qvel, (e) => { if (e.type === 'strike') strikes.push({ ...e, who: player.culprit(e.midi) }); }); }
    const r = player.review(strikes, false);
    parentPort.postMessage({ id, hit: r.hit, notes: r.notes, extra: r.extra, f1: r.f1, ms: r.rmsMs, db: r.rmsDb,
      wrong: r.extras.map((s) => ({ midi: s.midi, t: s.t, ...s.who })), rows: r.rows.map(({ n, dt, r: q }) => ({ i: n.i, dt, r: q, miss: n.miss })) });
  });
  parentPort.postMessage('ready');
} else {
  const [what = 'elise', seconds = '100', workers = '4', seed0 = '1', par = '{}'] = process.argv.slice(2), file = `${PUB}piano/practice.json`;
  let seed = Number(seed0) || 1; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647, sgn = () => 2 * rnd() - 1;
  const all = JSON.parse(fs.readFileSync(file)), pool = Array.from({ length: Number(workers) }, () => new Worker(fileURLToPath(import.meta.url), { workerData: { what, par: JSON.parse(par) } }));
  const { SCORES, toNotes } = await import('../public/piano/scores.js'), total = toNotes(SCORES[what]).length;
  await Promise.all(pool.map((w) => new Promise((ok) => w.once('message', ok))));
  const play = (w, fix, jitter) => new Promise((ok) => { w.once('message', ok); w.postMessage({ fix: [...fix], jitter }); });
  const cost = (r) => r.extra + 1.5 * (r.notes - r.hit) + r.ms / 40 + r.db / 8;
  const shake = () => Array.from({ length: total }, () => 0.001 * sgn());
  const judge = async (w, fix, limit = Infinity) => {                // as it is, then shaken performances for as long as it looks good
    const rs = [await play(w, fix)]; let c = cost(rs[0]);
    if (c > limit + 0.5) return { c, rs };
    for (let i = 0; i < 5; i++) {
      rs.push(await play(w, fix, shake())); c = rs.reduce((a, r) => a + cost(r), 0) / rs.length;
      if (i > 0 && c > limit) break;
    }
    return { c, rs };
  };
  const mutate = (fix, r) => {
    const f = new Map([...fix].map(([i, c]) => [i, { ...c }])), get = (i) => { if (!f.has(i)) f.set(i, { dt: 0, kv: 1 }); return f.get(i); };
    const lim = (v, a) => Math.max(-a, Math.min(a, v)), add = (c, k, d, a) => { c[k] = lim((c[k] ?? 0) + d, a); };
    const faults = [...r.wrong.map((x) => ({ x })), ...r.rows.filter((q) => q.dt === null || Math.abs(q.dt) > 0.025 || Math.abs(Math.log2(q.r)) > 0.5).map((q) => ({ q }))];
    for (let n = 1 + (rnd() < 0.4); n > 0 && faults.length; n--) {
      const { x, q } = faults[Math.floor(rnd() * faults.length)];
      if (q) {
        const c = get(q.i);
        if (q.dt !== null && rnd() < 0.7) { c.dt += 0.7 * q.dt * rnd(); c.kv = Math.max(0.5, Math.min(3.5, c.kv * Math.pow(1 / q.r, 0.6 * rnd()))); }
        else { c.kv = Math.max(0.5, Math.min(3.5, c.kv * Math.exp(0.4 * sgn()))); add(c, 'dt', 0.02 * sgn(), 0.08); add(c, 'ay', 0.004 * sgn(), 0.012); add(c, 'ax', 0.004 * sgn(), 0.012); add(c, 'arm', 0.008 * sgn(), 0.02); }
      } else {
        const a = x.held || x.next < 0 || rnd() < 0.5 ? x.prev : x.next, c = get(a < 0 ? Math.max(x.next, 0) : a), side = a === x.prev ? x.side : x.nside, z = rnd();
        if (z < 0.3) add(c, 'ay', -side * 0.004 * rnd(), 0.012); else if (z < 0.5) add(c, 'cut', 0.03 * sgn() + 0.01, 0.08);
        else if (z < 0.65) add(c, 'up', 0.01 * sgn(), 0.02); else if (z < 0.78) add(c, 'arm', 0.01 * sgn(), 0.02);
        else if (z < 0.9) add(c, 'come', 0.02 * sgn(), 0.05);
        else { add(c, 'dt', 0.015 * sgn(), 0.08); c.kv = Math.max(0.5, Math.min(3.5, c.kv * Math.exp(0.3 * sgn()))); }
      }
    }
    return f;
  };
  const start = Date.now(), say = (r) => `${r.hit}/${r.notes}+${r.extra}`;
  let best = { fix: new Map(all[what]?.fix ?? []) }, trials = 0; Object.assign(best, await judge(pool[0], best.fix));
  console.log(`start: ${best.rs.map(say).join(' ')}, cost ${best.c.toFixed(2)}`);
  await Promise.all(pool.map(async (w) => {
    while (Date.now() - start < 1000 * Number(seconds)) {
      const fix = mutate(best.fix, best.rs[Math.floor(rnd() * best.rs.length)]), r = await judge(w, fix, best.c); trials++;
      if (r.rs.length > 5 && r.c < best.c) { best = { fix, ...r }; console.log(`${trials}: ${r.rs.map(say).join(' ')}, ${r.rs[0].ms.toFixed(0)} ms, ${r.rs[0].db.toFixed(1)} dB, cost ${r.c.toFixed(2)}`); }
    }
  }));
  if (!process.env.DRY) { all[what] = { run: `practice, ${trials} trials`, fix: [...best.fix] }; fs.writeFileSync(file, JSON.stringify(all)); }
  console.log(`${trials} trials; wrong keys left: ${best.rs[0].wrong.map((x) => `${x.midi}@${x.t.toFixed(2)} ${x.hand}${x.finger}`).join(', ') || 'none'}`);
  process.exit(0);
}
