// One stage in its own thread. In: { id, job } plays a job of stage.perform(); 'stop' gives up what is running.
// Out: { ready }, { id, chunk } while playing (only with fps), { id, r } at the end (r is null when stopped), { id, still }, { id, sight }.
import loadMujoco from '../vendor/mujoco/mujoco.js';
import { createStage } from './stage.js?v=3';

const PUB = new URL('../', import.meta.url);
const read = async (f) => { const r = await fetch(new URL(f, PUB), f.endsWith('.xml') || f.endsWith('.json') ? { cache: 'no-cache' } : {}); if (!r.ok) throw new Error(`manca ${f}`); return new Uint8Array(await r.arrayBuffer()); };
let stop = false, stage, running = Promise.resolve();
const gate = new MessageChannel(); let open; gate.port1.onmessage = () => open();          // a turn of the event loop without the 4 ms of setTimeout
const pause = async () => { await new Promise((ok) => { open = ok; gate.port2.postMessage(0); }); return stop; };

self.onmessage = ({ data: m }) => {
  if (m === 'stop') { stop = true; return; }
  running = running.then(async () => {
    try {
      stop = false;
      if (m.still) return postMessage({ id: m.id, still: stage.still(m.still, m.hand) });
      if (m.sight) return postMessage({ id: m.id, sight: stage.sight(m.sight, m.course) });
      const onChunk = m.job.fps ? (chunk) => postMessage({ id: m.id, chunk: chunk }) : null;
      postMessage({ id: m.id, r: await stage.perform({ ...m.job, onChunk, pause }) });
    } catch (e) { postMessage({ id: m.id, error: e.message }); }
  });
};
try { stage = await createStage(await loadMujoco(), read); postMessage({ ready: true }); } catch (e) { postMessage({ error: e.message }); }
