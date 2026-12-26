// The physical stage: two hands, 88 keys, one MuJoCo model. Shared by the page's worker (worker.js) and the Node tests.
import { Player, HAND } from './player.js?v=10';
import { context, Net, sight as recite } from './course.js?v=1';
import { Action } from './action.js?v=1';

// read(path): bytes of a file, relative to public/ ('piano/duo.xml', 'model/meshes/...')
export async function loadModel(mj, read) {
  const bytes = await read('piano/duo.xml'), xml = new TextDecoder().decode(bytes), files = [...new Set([...xml.matchAll(/file="..\/model\/([^"]+)"/g)].map((m) => m[1]))];
  for (const d of ['/model', '/model/meshes', '/piano']) mj.FS.mkdir(d);
  await Promise.all(files.map(async (f) => mj.FS.writeFile(`/model/${f}`, await read(`model/${f}`))));
  mj.FS.writeFile('/piano/duo.xml', bytes);
  const model = mj.MjModel.from_xml_path('/piano/duo.xml');
  return { model, data: new mj.MjData(model), cfg: JSON.parse(new TextDecoder().decode(await read('piano/keys.json'))) };
}

export async function createStage(mj, read) {
  const { model, data, cfg } = await loadModel(mj, read), player = new Player(mj, model, data, cfg), nmus = 2 * player.nmus;
  const action = new Action(cfg, (k) => { const j = player.id('JOINT', `key${k}`); return { q: model.jnt_qposadr[j], v: model.jnt_dofadr[j] }; });
  const frame = (t) => ({ t, seat: player.seatNow, q: Float32Array.from(data.qpos), a: Float32Array.from(data.ctrl.slice(0, nmus)) });
  // Plays notes with the corrections fix ([[note index, correction], ...]).
  //   set: the measures of the hand (HANDS in player.js) that the corrections were found with;
  //   jitter: seconds added to the start of each note; fps + onChunk({ t, frames, events }): the performance while it happens;
  //   pause(): awaited every 50 ms of computing, returns true to give up (result null)
  async function perform({ notes, fix = [], jitter = null, fps = 0, onChunk = null, pause = null, set = HAND }) {
    player.par.hand = set;
    player.fix = new Map(fix); if (jitter) jitter.forEach((d, i) => { const c = player.fix.get(i) ?? { dt: 0, kv: 1 }; player.fix.set(i, { ...c, dt: c.dt + d }); }); player.load(notes); player.reset(); action.reset();
    const strikes = [], dt = model.opt.timestep, T = player.duration; let frames = [], events = [], next = 0, wall = performance.now();
    while (data.time < T) {
      player.step();
      action.step(data.time, dt, data.qpos, data.qvel, (e) => { if (onChunk) events.push(e); if (e.type === 'strike') strikes.push({ ...e, who: player.culprit(e.midi) }); });
      if (fps && data.time >= next) { frames.push(frame(next)); next += 1 / fps; }
      if (pause && performance.now() - wall > 50) {
        if (onChunk) { onChunk({ t: data.time, frames, events }); frames = []; events = []; }
        if (await pause()) return null;
        wall = performance.now();
      }
    }
    if (onChunk) onChunk({ t: data.time, frames, events });
    const r = player.review(strikes, false);
    return { notes: r.notes, hit: r.hit, extra: r.extra, f1: r.f1, ms: r.rmsMs, db: r.rmsDb, duration: T, lead: player.lead,
      wrong: r.extras.map((s) => ({ midi: s.midi, t: s.t, v: s.v, ...s.who })), rows: r.rows.map(({ n, dt: d, r: q }) => ({ i: n.i, dt: d, r: q, miss: n.miss ? Array.from(n.miss) : null })) };
  }
  // the posture in which the hands wait for the first notes
  const still = (notes, set = HAND) => { player.par.hand = set; player.fix = new Map(); player.load(notes); player.reset(); return frame(0); };
  // corrections for a piece never studied: what the piano course taught (course.json)
  const sight = (notes, { hidden, weights }, set = HAND) => { player.par.hand = set; player.fix = new Map(); player.load(notes); const X = context(player); return recite(new Net(X[0].length, hidden, weights), X, notes); };
  return { model, data, cfg, player, action, perform, still, sight };
}
