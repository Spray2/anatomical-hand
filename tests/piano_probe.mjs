// Piano study without a browser: plays a score with the WebAssembly MuJoCo of the page and compares it with the notes asked.
// Usage: node tests/piano_probe.mjs [ode|elise|dyn|five] [runs] [notes per second, for five] [--save] [-v]
//   runs: each run corrects the next one (player.review); --save stores the best corrections in public/piano/practice.json
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import loadMujoco from '../public/vendor/mujoco/mujoco.js';
import { Player } from '../public/piano/player.js';
import { Action } from '../public/piano/action.js';
import { SCORES, toNotes, fiveFinger, dynamics } from '../public/piano/scores.js';

const PUB = fileURLToPath(new URL('../public/', import.meta.url)), args = process.argv.slice(2), flags = args.filter((a) => a.startsWith('-'));
const [what = 'ode', runs = '3', rate = '5'] = args.filter((a) => !a.startsWith('-'));
const mj = await loadMujoco();
for (const d of ['/model', '/model/meshes', '/piano']) mj.FS.mkdir(d);
for (const f of fs.readdirSync(`${PUB}model/meshes`)) mj.FS.writeFile(`/model/meshes/${f}`, fs.readFileSync(`${PUB}model/meshes/${f}`));
mj.FS.writeFile('/piano/duo.xml', fs.readFileSync(`${PUB}piano/duo.xml`));
const model = mj.MjModel.from_xml_path('/piano/duo.xml'), data = new mj.MjData(model), cfg = JSON.parse(fs.readFileSync(`${PUB}piano/keys.json`));
const player = new Player(mj, model, data, cfg);
const action = new Action(cfg, (k) => { const j = player.id('JOINT', `key${k}`); return { q: model.jnt_qposadr[j], v: model.jnt_dofadr[j] }; });
const score = what === 'five' ? fiveFinger(Number(rate)) : what === 'dyn' ? dynamics([0, 0.25, 0.5, 0.75, 1]) : SCORES[what];
const notes = toNotes(score); let best = null;
for (let run = 0; run < Number(runs); run++) {
  const used = JSON.parse(JSON.stringify([...player.fix])), strikes = [], t0 = performance.now();
  player.load(notes); player.reset(); action.reset();
  while (data.time < player.duration) { player.step(); action.step(data.time, model.opt.timestep, data.qpos, data.qvel, (e) => e.type === 'strike' && strikes.push(e)); }
  const speed = player.duration * 1000 / (performance.now() - t0), r = player.review(strikes), merit = r.f1 - r.rmsMs / 2000 - r.rmsDb / 200;
  console.log(`run ${run}: ${r.hit}/${r.notes} notes, ${r.extra} extra, ${action.silent} silent, F1 ${r.f1.toFixed(3)}, timing ${r.rmsMs.toFixed(1)} ms, hammer speed ${r.rmsDb.toFixed(1)} dB, ${speed.toFixed(2)}x real time`);
  if (!best || merit > best.merit) best = { merit, run, used, r };
}
console.log(`best run: ${best.run}`);
if (flags.includes('-v')) for (const { n, s, dt } of best.r.rows) console.log(n.hand, n.midi, `finger ${n.finger}`, `t ${n.t.toFixed(2)}`, s ? `${(1000 * dt).toFixed(0)} ms, ${n.v.toFixed(2)} -> ${s.v.toFixed(2)} m/s` : 'missed');
if (flags.includes('--save')) {
  const file = `${PUB}piano/practice.json`, all = fs.existsSync(file) ? JSON.parse(fs.readFileSync(file)) : {};
  all[what] = { run: best.run, fix: best.used.map(([i, c]) => [i, Object.fromEntries(Object.entries(c).map(([k, v]) => [k, +v.toFixed(5)]))]) };
  fs.writeFileSync(file, JSON.stringify(all));
}
