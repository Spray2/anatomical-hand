// The piano course: trains the small network of public/piano/course.js on exercises made up by exercises.js.
// Every exercise is played twice with the network's corrections plus and minus the same random change; what went better around a
// note tells the network which way to move for notes in the same situation (antithetic evolution strategies, one estimate per
// note; Salimans et al. 2017, arXiv 1703.03864). Rhythm, loudness and landing errors are measured, so they are learnt directly.
// Usage: node tools/piano_course.mjs train <minutes> [--from file] [--out file] [--seed 1] [--lr 0.003] [--sigma 1] [--batch 8]
//        node tools/piano_course.mjs gather <minutes> [--from file] [--out file.jsonl] [--batch 5]: performances for tools/piano_learn.mjs
//        node tools/piano_course.mjs practise <folder of MIDI files> [--only list.txt] [--out file.jsonl] [--rounds 2] [--seconds 10]: every try, for the same purpose
//        node tools/piano_course.mjs exam [weights file] [--times 4]        no file: at sight without the course
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort } from 'node:worker_threads';
import { context, Net, toFix, GENES, UNIT } from '../public/piano/course.js';
const PUB = fileURLToPath(new URL('../public/', import.meta.url)), OUT = GENES.length;
const TRY = [0, 0.4, 0.5, 0.5, 0.7, 0.7, 0.7, 0.7];                  // size of the random changes, per correction (times --sigma); rhythm is only learnt from its measured error

if (!isMainThread) {
  const { default: loadMujoco } = await import('../public/vendor/mujoco/mujoco.js'), { createStage } = await import('../public/piano/stage.js');
  const stage = await createStage(await loadMujoco(), (f) => fs.readFileSync(PUB + f));
  Object.assign(stage.player.par, JSON.parse(process.env.PAR ?? '{}'));                       // trials of the controller
  // weights -> corrections, eps: change of each output of each note
  parentPort.on('message', async ({ id, notes, weights, hidden, eps, jitter, fix }) => {
    stage.player.fix = new Map(); stage.player.load(notes); const X = context(stage.player), net = weights && new Net(X[0].length, hidden, weights);
    const ys = X.map((x, i) => { const y = net ? net.forward(x).y : new Float64Array(OUT); if (eps) for (let k = 0; k < OUT; k++) y[k] += eps[i][k]; return y; });
    const r = await stage.perform({ notes, fix: fix ?? (net || eps ? toFix(ys, notes) : []), jitter }); parentPort.postMessage({ id, X, ys, r });
  });
  parentPort.postMessage('ready');
} else {
  const { exercise, KINDS } = await import('../public/piano/exercises.js'), { arrange } = await import('../public/piano/arrange.js'), { SCORES, PLAIN, toNotes, plainTracks } = await import('../public/piano/scores.js'), { parseMidi } = await import('../public/piano/midi.js');
  const args = process.argv.slice(2), opt = (k, d) => { const i = args.indexOf(`--${k}`); if (i < 0) return d; const v = args.splice(i, 2)[1]; return typeof d === 'number' ? Number(v) : v; };
  const seed0 = opt('seed', 1), lr = opt('lr', 0.003), sigma = opt('sigma', 1), batch = opt('batch', 8), from = opt('from', ''), out = opt('out', '/tmp/course.json'), times = opt('times', 4), lanes = opt('lanes', 4), midi = opt('midi', ''), from2 = opt('from2', 0);
  const [mode = 'exam', arg] = args, cfg = JSON.parse(fs.readFileSync(`${PUB}piano/keys.json`)); let seed = seed0 * 7919; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647, gauss = () => Math.sqrt(-2 * Math.log(rnd())) * Math.cos(2 * Math.PI * rnd());
  const shake = (notes) => notes.map(() => 0.001 * (2 * rnd() - 1));
  const pool = Array.from({ length: lanes }, () => new Worker(fileURLToPath(import.meta.url))), idle = [], wait = [], open = new Map(); let ids = 0;
  await Promise.all(pool.map((w) => new Promise((ok) => w.once('message', ok))));
  const feed = () => { while (idle.length && wait.length) { const w = idle.pop(), j = wait.shift(); open.set(j.msg.id, j.ok); w.postMessage(j.msg); } };
  for (const w of pool) { idle.push(w); w.on('message', (m) => { open.get(m.id)(m); open.delete(m.id); idle.push(w); feed(); }); w.on('error', (e) => { throw e; }); }
  const play = (msg) => new Promise((ok) => { wait.push({ msg: { id: ids++, ...msg }, ok }); feed(); });

  // what a performance cost, note by note: wrong keys are charged to the notes of the finger that touched them
  const costs = (r) => {
    const c = new Float64Array(r.notes); for (const q of r.rows) c[q.i] += q.dt === null ? 1.5 : 0.15 * Math.min(1, (q.dt / 0.025) ** 2) + 0.1 * Math.min(1, (20 * Math.log10(q.r) / 6) ** 2);
    for (const x of r.wrong) { const both = x.prev >= 0 && x.next >= 0 && !x.held; if (x.prev >= 0) c[x.prev] += both ? 0.6 : 1; if (x.next >= 0 && (both || x.prev < 0)) c[x.next] += both ? 0.6 : 1; }
    return c;
  };
  const around = (notes, c) => notes.map((n, i) => { let s = c[i]; notes.forEach((m, j) => { if (j !== i && m.hand === n.hand && Math.abs(m.t - n.t) < 0.4) s += 0.5 * c[j] * (1 - Math.abs(m.t - n.t) / 0.4 * 0.5); }); return s; });
  const load = (f) => { const { hidden, weights } = JSON.parse(fs.readFileSync(f)); return { hidden, weights }; };

  // the exam: pieces and exercises that are never used for training
  const EXAM = { ode: toNotes(SCORES.ode), elise: toNotes(SCORES.elise), minuet: arrange(plainTracks(PLAIN.minuet), cfg).notes, prelude: arrange(plainTracks(PLAIN.prelude), cfg).notes };
  // --midi file: its first 20 s; with --from2 seconds also the 20 s from there
  if (midi) { const f = parseMidi(new Uint8Array(fs.readFileSync(midi)).buffer).tracks; EXAM.midi = arrange(f, cfg, { max: 20 }).notes; if (from2) EXAM.midi2 = arrange(f.map((k) => ({ notes: k.notes.filter((n) => n.t >= from2) })).filter((k) => k.notes.length), cfg, { max: 20 }).notes; }
  const tests = [...new Set(KINDS)].flatMap((k, j) => [0, 1, 2].map((i) => ({ k, notes: arrange(exercise(1e6 + 10 * j + i, k).tracks, cfg).notes })));
  const line = (name, rs) => { const n = rs.reduce((a, r) => a + r.notes, 0), miss = rs.reduce((a, r) => a + r.notes - r.hit, 0), ex = rs.reduce((a, r) => a + r.extra, 0), m = (g) => rs.reduce((a, r) => a + g(r), 0) / rs.length; return `${name.padEnd(22)} missing ${(miss / rs.length).toFixed(1).padStart(4)} extra ${(ex / rs.length).toFixed(1).padStart(4)}  errors ${(100 * (miss + ex) / n).toFixed(1).padStart(5)} %  ${m((r) => r.ms).toFixed(0)} ms ${m((r) => r.db).toFixed(1)} dB`; };
  const exam = async (net, { n = times, exercises = true, pieces = true } = {}) => {
    const all = [], ex = [];
    if (pieces) all.push(...await Promise.all(Object.entries(EXAM).map(async ([name, notes]) => [name, (await Promise.all(Array.from({ length: n }, (_, k) => play({ notes, ...net, jitter: k ? shake(notes) : null })))).map((m) => m.r)])));
    if (exercises) for (const { k, r } of await Promise.all(tests.map(async ({ k, notes }) => ({ k, r: (await play({ notes, ...net })).r })))) { const e = ex.find((x) => x[0] === k); if (e) e[1].push(r); else ex.push([k, [r]]); }
    for (const [name, rs] of [...all, ...ex]) console.log(line(name, rs));
    if (pieces) console.log(line('PIECES', all.flatMap((x) => x[1]))); if (exercises) console.log(line('EXERCISES', ex.flatMap((x) => x[1])));
  };

  if (mode === 'exam') await exam(arg ? load(arg) : {});
  else if (mode === 'practise') {
    // every MIDI file of a folder (or those named in --only file): the first --seconds, practised for --rounds; every performance is written down, better or worse
    const { study } = await import('../public/piano/study.js'), { prepare } = await import('../public/piano/pieces.js'), r4 = (x) => Math.round(x * 1e4) / 1e4, net = load(from || `${PUB}piano/course.json`);
    const only = opt('only', ''), secs = opt('seconds', 10), rounds = opt('rounds', 2), file = fs.createWriteStream(out, { flags: 'a' }), list = (only ? fs.readFileSync(only, 'utf8').split('\n').filter(Boolean) : fs.readdirSync(arg).filter((f) => /\.midi?$/i.test(f)).sort());
    const one = async () => {
      while (list.length) {
        const f = list.shift();
        try {
          const p = parseMidi(new Uint8Array(fs.readFileSync(`${arg}/${f}`)).buffer), t0 = Math.min(...p.tracks.flatMap((k) => k.notes.map((n) => n.t))); let a = prepare(p, cfg, { max: t0 + secs }), speed = 1;
          if (a.fastest > 8) { speed = Math.max(0.3, Math.floor(80 / a.fastest) / 10); a = prepare(p, cfg, { max: t0 + secs * speed, speed }); }       // as the page does
          const { notes } = a, first = await play({ notes, ...net }), fix = toFix(first.ys, notes), log = []; let last = null;
          const perform = async (fx, jitter) => { const { r } = await play({ notes, fix: fx, jitter }); log.push({ fix: fx.map(([i, c]) => [i, ...GENES.map((g) => r4(c[g] ?? (g === 'kv' ? 1 : 0)))]), hit: r.rows.map((q) => (q.dt === null ? 0 : 1)), dt: r.rows.map((q) => (q.dt === null ? null : r4(q.dt))), miss: r.rows.map((q) => (q.miss ?? []).map(r4)), wrong: r.wrong.map((x) => [x.midi, r4(x.t), x.prev, x.next, x.held ? 1 : 0, x.side ?? 0, x.nside ?? 0]) }); return r; };
          let before = null; await study({ notes, fix, play: perform, lanes: 4, rounds, seconds: 1e9, onRound: (s) => { before ??= s; last = s; } });
          file.write(JSON.stringify({ f, speed, notes: notes.map((n) => [n.hand, n.midi, n.finger, r4(n.t), r4(n.dur), r4(n.v)]), x: first.X.map((x) => [...x].map(r4)), log, best: last.fix.map(([i, c]) => [i, ...GENES.map((g) => r4(c[g] ?? (g === 'kv' ? 1 : 0)))]) }) + '\n');
          console.log(`${f.padEnd(34)} x${speed} ${String(notes.length).padStart(3)} notes, left out ${a.left.length}: wrong ${before.wrong.toFixed(1)} -> ${last.wrong.toFixed(1)}`);
        } catch (e) { console.log(`${f}: ${e.message}`); }
      }
    };
    await Promise.all([one(), one()]); await new Promise((ok) => file.end(ok));
  }
  else if (mode === 'gather') {
    // many exercises, each played once as the course says and then with changes of every size: one line per performance, for tools/piano_learn.mjs
    const start = Date.now(), net = load(from || `${PUB}piano/course.json`), file = fs.createWriteStream(out, { flags: 'a' }), r3 = (x) => Math.round(x * 1e3) / 1e3; let no = 1e4 * seed0, plays = 0, wrong = 0, N = 0;
    const one = async () => {
      while (Date.now() - start < 60000 * Number(arg)) {
        const e = no++, notes = arrange(exercise(e).tracks, cfg).notes;
        await Promise.all(Array.from({ length: batch }, async (_, k) => {
          const size = k ? sigma * [0.5, 1, 1.6][k % 3] : 0, few = k % 2 ? 1 : 0.35, eps = notes.map(() => TRY.map((s) => (rnd() < few ? s * size * gauss() : 0)));      // all notes a little, or few of them
          const { X, ys, r } = await play({ notes, ...net, eps, jitter: shake(notes) }), w = notes.map(() => [0, 0]); for (const x of r.wrong) { if (x.prev >= 0) w[x.prev][0]++; if (x.next >= 0) w[x.next][1]++; }
          if (!k) { wrong += r.notes - r.hit + r.extra; N += r.notes; } plays++;
          file.write(JSON.stringify({ e, k, wrong: r.wrong.map((x) => [x.prev, x.next, x.held ? 1 : 0, x.side ?? 0, x.nside ?? 0]), notes: notes.map((n, i) => [n.hand === 'R' ? 1 : 0, r3(n.t), r3(n.dur), n.finger, n.midi]), x: X.map((x) => [...x].map(r3)), y: ys.map((y) => [...y].map(r3)), dt: r.rows.map((q) => (q.dt === null ? null : r3(q.dt * 1000))), r: r.rows.map((q) => (q.r ? r3(q.r) : null)) }) + '\n');
        }));
      }
    };
    await Promise.all(Array.from({ length: lanes }, one)); await new Promise((ok) => file.end(ok)); console.log(`${no - 1e4 * seed0} exercises, ${plays} performances; as the course says: ${(100 * wrong / N).toFixed(1)} errors per 100 notes (${N} notes)`);
  }
  else {
    const start = Date.now(), minutes = Number(arg); let net, m, v, step = 0, no = 1e4 * seed0, avg = null;
    if (from) { const f = load(from); net = new Net((await play({ notes: EXAM.elise })).X[0].length, f.hidden, f.weights); } else { const X = (await play({ notes: EXAM.elise })).X; net = new Net(X[0].length, 32); console.log(`${X[0].length} inputs, ${net.size} weights`); }
    const mean = Float64Array.from(net.w), save = () => fs.writeFileSync(out, JSON.stringify({ hidden: net.hid, exercises: no - 1e4 * seed0, weights: [...mean].map((x) => Math.round(x * 1e5) / 1e5) }));   // the mean of the last weights is steadier than the last ones
    m = new Float64Array(net.size); v = new Float64Array(net.size);
    const memory = [];                                                // measured rhythm, loudness and landing point: worth learning from more than once
    while (Date.now() - start < 60000 * minutes) {
      const set = Array.from({ length: batch / 2 }, () => arrange(exercise(no++).tracks, cfg).notes), weights = net.w;
      const pairs = await Promise.all(set.map(async (notes) => {
        const eps = notes.map(() => TRY.map((s) => s * sigma * gauss())), jitter = shake(notes);
        const [a, b] = await Promise.all([1, -1].map((s) => play({ notes, weights, hidden: net.hid, eps: eps.map((e) => e.map((x) => s * x)), jitter }))); return { notes, eps, a, b };
      }));
      const g = new Float64Array(net.size); let N = 0, wrong = 0, cost = 0;
      for (const { notes, eps, a, b } of pairs) {
        const ca = costs(a.r), cb = costs(b.r), sa = around(notes, ca), sb = around(notes, cb); wrong += (a.r.notes - a.r.hit + a.r.extra + b.r.notes - b.r.hit + b.r.extra) / 2; cost += (ca.reduce((x, y) => x + y, 0) + cb.reduce((x, y) => x + y, 0)) / 2; N += notes.length;
        notes.forEach((n, i) => {
          const d = Math.max(-2, Math.min(2, (sa[i] - sb[i]) / 2)), { h } = net.forward(a.X[i]), gy = eps[i].map((e, k) => (TRY[k] ? d * e / (TRY[k] * sigma) ** 2 : 0)); net.backward(a.X[i], h, gy, g);
          for (const p of [a, b]) { const q = p.r.rows[i]; if (q.dt === null) continue; const c = (x) => Math.max(-2.5, Math.min(2.5, x)); memory.push({ x: a.X[i], dt: p.ys[i][0] + c(0.8 * q.dt / UNIT[0]), kv: p.ys[i][1] + c(-0.7 * Math.log(q.r) / UNIT[1]), ...(q.miss && { ax: p.ys[i][2] - 0.3 * c(q.miss[0] / UNIT[2]), ay: p.ys[i][3] - 0.6 * c((n.hand === 'L' ? -1 : 1) * q.miss[1] / UNIT[3]) }) }); }
        });
      }
      while (memory.length > 6000) memory.shift();
      for (let i = 0; i < net.size; i++) g[i] /= N;
      for (let k = 0; k < 400; k++) { const { x, dt, kv, ax, ay } = memory[Math.floor(rnd() * memory.length)], { h, y } = net.forward(x), cl = (z) => Math.max(-1, Math.min(1, z)); net.backward(x, h, [0.5 * cl(y[0] - dt) / 400, 0.5 * cl(y[1] - kv) / 400, ax === undefined ? 0 : 0.3 * cl(y[2] - ax) / 400, ay === undefined ? 0 : 0.5 * cl(y[3] - ay) / 400, 0, 0, 0, 0], g); }
      step++; const rate = lr * Math.min(1, step / 10);
      for (let i = 0; i < net.size; i++) { m[i] = 0.9 * m[i] + 0.1 * g[i]; v[i] = 0.99 * v[i] + 0.01 * g[i] * g[i]; net.w[i] -= rate * (m[i] / (1 - 0.9 ** step) / (Math.sqrt(v[i] / (1 - 0.99 ** step)) + 1e-6) + 1e-3 * net.w[i]); mean[i] += Math.max(0.04, 1 / (step + 1)) * (net.w[i] - mean[i]); }
      const e = 100 * wrong / N; avg = avg === null ? e : 0.93 * avg + 0.07 * e;
      if (step % 10 === 0) { console.log(`step ${step}, ${((Date.now() - start) / 60000).toFixed(1)} min: errors with noise ${avg.toFixed(1)} %, cost per note ${(cost / N).toFixed(3)}`); save(); }
    }
    save(); console.log(`${step} steps, ${no - 1e4 * seed0} exercises`);
  }
  process.exit(0);
}
