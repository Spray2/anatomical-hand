// Which finger for which note: learnt from the errors these hands make, instead of guessed (public/piano/arrange.js, fingerByRisk).
// gather: plays the start of each MIDI file with several fingerings, the usual one and random ones, good and bad, and writes down for
// every note the facts of FACTS and the errors it cost. fit: the weight of each fact, never negative, so that the sum is the number of
// errors to expect (least squares; checked on pieces left out of the fit).
// Usage: node tools/piano_fingers.mjs gather <folder of MIDI files> [--only list.txt] [--seconds 8] [--times 4] [--seed 1] [--out fingers.jsonl]
//        node tools/piano_fingers.mjs fit <file.jsonl ...>
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort } from 'node:worker_threads';
import { FACTS, fingerByRisk } from '../public/piano/arrange.js';
const PUB = fileURLToPath(new URL('../public/', import.meta.url));
const GUESS = [0.02, 0.02, 0.05, 0.1, 0.1, 0.1, 0.05, 0.1, 0.1, 0.1, 0.4, 0.05, 0.3, 0.05, 0.05, 0.15, 0.05, 0.1, 0.02, 0.02, 0.02, 0.02, 0.02, 0.05, 0.05, 0.05, 0.05];   // only to make random fingerings that are not absurd

if (!isMainThread) {
  const { default: loadMujoco } = await import('../public/vendor/mujoco/mujoco.js'), { createStage } = await import('../public/piano/stage.js'), { prepare } = await import('../public/piano/pieces.js'), { parseMidi } = await import('../public/piano/midi.js'), { HAND } = await import('../public/piano/player.js');
  const stage = await createStage(await loadMujoco(), (f) => fs.readFileSync(PUB + f)), course = JSON.parse(fs.readFileSync(`${PUB}piano/course.json`)), key = Object.fromEntries(stage.cfg.keys.map((k) => [k.midi, k]));
  const y = (m) => 1000 * key[m].y, black = (m) => key[m].black;
  parentPort.on('message', async ({ file, name, seconds, turn, seed }) => {
    let s = seed; const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647, gauss = () => Math.sqrt(-2 * Math.log(rnd())) * Math.cos(2 * Math.PI * rnd());
    const p = parseMidi(new Uint8Array(fs.readFileSync(file)).buffer), t0 = Math.min(...p.tracks.flatMap((k) => k.notes.map((n) => n.t))); let a = prepare(p, stage.cfg, { max: t0 + seconds });
    if (a.fastest > 8) { const speed = Math.max(0.3, Math.floor(80 / a.fastest) / 10); a = prepare(p, stage.cfg, { max: t0 + seconds * speed, speed }); }   // as the page does
    const notes = a.notes.map((n, i) => ({ ...n, i })), facts = [], size = 0.6 * rnd();
    for (const h of 'RL') {
      const mine = notes.filter((n) => n.hand === h);
      if (turn) fingerByRisk(mine, h, y, black, HAND, { risk: GUESS.map((g) => g * Math.exp(0.8 * gauss())), noise: () => size * rnd() });
      if (mine.length) fingerByRisk(mine, h, y, black, HAND, { play: true, log: (n, x) => (facts[n.i] = [...x].map((v) => Math.round(v * 1e3) / 1e3)) });
    }
    const r = await stage.perform({ notes, fix: stage.sight(notes, course), jitter: notes.map(() => 0.001 * (2 * rnd() - 1)) }), wrong = r.rows.map((q) => (q.dt === null ? 1 : 0));
    for (const w of r.wrong) { const i = w.prev >= 0 ? w.prev : w.next; if (i >= 0) wrong[i]++; }
    parentPort.postMessage({ name, turn, n: r.notes, errors: r.notes - r.hit + r.extra, facts, wrong });
  });
  parentPort.postMessage(null);
} else {
  const args = process.argv.slice(2), opt = (k, d) => { const i = args.indexOf(`--${k}`); if (i < 0) return d; const v = args.splice(i, 2)[1]; return typeof d === 'number' ? Number(v) : v; };
  const only = opt('only', ''), seconds = opt('seconds', 8), times = opt('times', 4), seed = opt('seed', 1), out = opt('out', '/tmp/fingers.jsonl'), [mode, ...rest] = args;
  if (mode === 'gather') {
    const names = only ? fs.readFileSync(only, 'utf8').split('\n').filter(Boolean) : fs.readdirSync(rest[0]).filter((f) => /\.midi?$/i.test(f)), jobs = [], all = [];
    for (let turn = 0; turn < times; turn++) names.forEach((name, i) => jobs.push({ file: `${rest[0]}/${name}`, name, seconds, turn, seed: 7919 * seed + 104729 * turn + 31 * i + 1 }));
    let left = jobs.length;
    await new Promise((ok, no) => { for (let i = 0; i < 4; i++) { const w = new Worker(fileURLToPath(import.meta.url)); w.on('error', no); w.on('message', (m) => { if (m) { all.push(m); left--; } const j = jobs.shift(); if (j) w.postMessage(j); else w.unref(); if (!left) ok(); }); } });
    fs.writeFileSync(out, all.map((r) => JSON.stringify(r)).join('\n') + '\n');
    for (let turn = 0; turn < times; turn++) { const q = all.filter((r) => r.turn === turn); console.log(`fingering ${turn}: ${(100 * q.reduce((s, r) => s + r.errors, 0) / q.reduce((s, r) => s + r.n, 0)).toFixed(1)} errors per 100 notes`); }
    process.exit(0);
  } else {
    const data = rest.flatMap((f) => fs.readFileSync(f, 'utf8').split('\n').filter(Boolean).map((l) => JSON.parse(l))), names = [...new Set(data.map((r) => r.name))], n = FACTS.length;
    const fit = (rs) => {
      const A = Array.from({ length: n }, () => new Float64Array(n)), b = new Float64Array(n), w = new Float64Array(n);
      for (const r of rs) r.facts.forEach((x, i) => { const e = Math.min(2, r.wrong[i]); for (let j = 0; j < n; j++) if (x[j]) { b[j] += x[j] * e; for (let k = 0; k < n; k++) A[j][k] += x[j] * x[k]; } });
      for (let j = 0; j < n; j++) A[j][j] += 5; for (let it = 0; it < 2000; it++) for (let j = 0; j < n; j++) { let g = b[j]; for (let k = 0; k < n; k++) if (k !== j) g -= A[j][k] * w[k]; w[j] = Math.max(0, g / A[j][j]); }
      return w;
    };
    // a hard passage has many errors whatever the fingers: only the differences between fingerings of the same note count
    for (const name of names) { const rs = data.filter((r) => r.name === name); rs[0].facts.forEach((_, i) => { const x = new Float64Array(n); let e = 0; for (const r of rs) { r.facts[i].forEach((v, j) => (x[j] += v / rs.length)); e += Math.min(2, r.wrong[i]) / rs.length; } for (const r of rs) { r.facts[i] = r.facts[i].map((v, j) => v - x[j]); r.wrong[i] = Math.min(2, r.wrong[i]) - e; } }); }
    let mean = 0, m = 0, sse = 0, sst = 0; for (const r of data) for (const e of r.wrong) { mean += Math.min(2, e); m++; } mean /= m;
    for (let k = 0; k < 6; k++) { const test = new Set(names.filter((_, i) => i % 6 === k)), w = fit(data.filter((r) => !test.has(r.name))); for (const r of data) if (test.has(r.name)) r.facts.forEach((x, i) => { const e = Math.min(2, r.wrong[i]); sse += (e - x.reduce((s, v, j) => s + v * w[j], 0)) ** 2; sst += (e - mean) ** 2; }); }
    const w = fit(data); FACTS.forEach((f, j) => console.log(f.padEnd(20), w[j].toFixed(3)));
    console.log(`${m} notes; differences between fingerings explained on pieces left out: ${(100 * (1 - sse / sst)).toFixed(1)} % of the variance`); console.log(`risk: [${[...w].map((x) => Math.round(x * 1000) / 1000).join(', ')}]`);
  }
}
