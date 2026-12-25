// Studies a piece as the page does (public/piano/study.js), in Node: automatic hands and fingers, then practice.
// Usage: node tests/piano_study.mjs <minuet|prelude|ode|elise|file.mid> [seconds] [--speed 1] [--max 30] [--lanes 4] [--seed 1]
//          [--sight] [--check 8] [--save] [--auto] [--fresh] [--uncourse] [--plain] [--hand 3]
//   --sight: only at first sight, no practice; --check n: then n performances with new random +-1 ms shifts;
//   --fresh: forget the saved corrections; --uncourse: do not start from the course (course.json); --plain: no expression; --hand 1: the first measures of the hand (HANDS in player.js); --save: corrections into public/piano/practice.json; ode and elise use the hands and fingers of scores.js (--auto: found here)
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { Worker, isMainThread, parentPort } from 'node:worker_threads';
const PUB = fileURLToPath(new URL('../public/', import.meta.url));

if (!isMainThread) {
  const { default: loadMujoco } = await import('../public/vendor/mujoco/mujoco.js'), { createStage } = await import('../public/piano/stage.js');
  const stage = await createStage(await loadMujoco(), (f) => fs.readFileSync(PUB + f));
  parentPort.on('message', async ({ id, job }) => parentPort.postMessage({ id, r: job.course ? stage.sight(job.notes, job.course, job.set) : await stage.perform(job) }));
  parentPort.postMessage('ready');
} else {
  const { HAND } = await import('../public/piano/player.js'), { BUILTIN, prepare } = await import('../public/piano/pieces.js');
  const { parseMidi } = await import('../public/piano/midi.js'), { study, mistakes, mark } = await import('../public/piano/study.js');
  const args = process.argv.slice(2), opt = (k, d) => { const i = args.indexOf(`--${k}`); return i < 0 ? d : Number(args.splice(i, 2)[1]); };
  const speed = opt('speed', 1), max = opt('max', Infinity), lanes = opt('lanes', 4), seed = opt('seed', 1), check = opt('check', 0), hand = opt('hand', HAND);
  const flag = (k) => args.includes(`--${k}`), [what = 'minuet', seconds = '300'] = args.filter((a) => !a.startsWith('--')), cfg = JSON.parse(fs.readFileSync(`${PUB}piano/keys.json`));
  let p = BUILTIN[what]; if (!p) p = { title: what, ...parseMidi(new Uint8Array(fs.readFileSync(what)).buffer) };
  if (flag('auto') && p.notes) p = { title: p.title, tracks: ['R', 'L'].map((h) => ({ notes: p.notes.filter((n) => n.hand === h).map((n) => ({ ...n, vel: Math.log10(n.v / 0.4) })) })) };
  const a = prepare(p, cfg, { speed, max, expression: !flag('plain') && hand > 1, hand }), { notes } = a; console.log(`${notes.length} notes, ${a.key}, ${a.left.length} left out`);
  const pool = Array.from({ length: lanes }, () => new Worker(fileURLToPath(import.meta.url))), wait = []; let ids = 0; const open = new Map();
  await Promise.all(pool.map((w) => new Promise((ok) => w.once('message', ok))));
  const next = (w) => { const j = wait.shift(); if (!j) { w.idle = true; return; } w.idle = false; open.set(j.id, j.ok); w.postMessage({ id: j.id, job: j.job }); };
  for (const w of pool) { w.idle = true; w.on('message', ({ id, r }) => { open.get(id)(r); open.delete(id); next(w); }); w.on('error', (e) => { throw e; }); }
  const ask = (job) => new Promise((ok) => { const id = ids++; wait.push({ id, job: { notes, set: hand, ...job }, ok }); const w = pool.find((x) => x.idle); if (w) next(w); }), play = (fix, jitter) => ask({ fix, jitter });
  const say = (r) => `${r.hit}/${r.notes}+${r.extra} ${r.ms.toFixed(0)}ms ${r.db.toFixed(1)}dB mark ${mark(r).toFixed(1)}`;
  const file = `${PUB}piano/practice.json`, all = JSON.parse(fs.readFileSync(file)); const taught = fs.existsSync(`${PUB}piano/course.json`) && !flag('uncourse') ? await ask({ course: JSON.parse(fs.readFileSync(`${PUB}piano/course.json`)) }) : [];
  let fix = !flag('fresh') && all[what]?.id === a.id ? all[what].fix : taught;
  if (flag('sight')) console.log(`at sight: ${say(await play(taught, null))}`);
  else {
    fix = await study({ notes, fix, play, lanes, seconds: Number(seconds), seed, onRound: (s) => console.log(`round ${s.round}, ${s.seconds.toFixed(0)} s, ${s.plays} performances: mistakes ${s.wrong.toFixed(2)}, clean ${s.clean}/${s.of}, ${s.ms.toFixed(0)} ms, ${s.db.toFixed(1)} dB, mark ${s.mark.toFixed(1)}, cost ${s.cost.toFixed(2)}`) });
    console.log(`as written: ${say(await play(fix, null))}`);
    if (flag('save')) { all[what] = { run: `study.js, ${seconds} s`, id: a.id, fix }; fs.writeFileSync(file, JSON.stringify(all)); }
  }
  if (check) { const rs = await Promise.all(Array.from({ length: check }, () => play(fix, notes.map(() => 0.001 * (2 * Math.random() - 1))))); console.log(`new shifts: ${rs.map((r) => `${r.hit}/${r.notes}+${r.extra}`).join(' ')}; clean ${rs.filter((r) => !mistakes(r)).length}/${check}`); }
  process.exit(0);
}
