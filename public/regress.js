// Page-level regression run: the same scenarios used by hand while building the model, run back to back with the
// renderer stopped, returning one JSON summary. tests/regress.py loads index.html?regress=post in a headless browser
// and compares the result with tests/baseline.json; in a normal tab, open index.html?regress and read
// window.__regress (or the status line) when it ends. All the simulation goes through window.__app.
//  fingers   16 realistic postures per long finger (fixed seed), held 2 s, from the relaxed hand and from a fist
//            (1.5 s of fist first); a posture is missed when any of its 4 joints ends more than 15 deg off
//  gestures  the 7 gestures from rest, 2 s each: mean / max joint error, and the activation solve (KKT, iterations)
//  dumbbell  the lift sequence with 1-4 kg
//  trauma    fall, hammer (0.6 kg at 3 and 9 m/s, 5 kg at 4 m/s), ball: the message, the injured structures, NaN
//  errors    uncaught errors and console.error calls during the run
const yieldNow = () => new Promise((r) => { const c = new MessageChannel(); c.port1.onmessage = r; c.port2.postMessage(0); });
const D = Math.PI / 180;

export async function run({ report = null } = {}) {
  for (let i = 0; i < 240 && !document.body.dataset.ready; i++) await new Promise((r) => setTimeout(r, 250));
  const status = document.getElementById('status');
  const say = (s) => { if (status) status.textContent = `Regressione: ${s}`; };
  const errors = [];
  if (document.body.dataset.ready !== '1') {
    const res = { ok: false, errors: [`page not ready: ${document.body.dataset.ready ?? 'timeout'} ${status?.textContent ?? ''}`] };
    window.__regress = res; if (report) await post(report, res); return res;
  }
  const onErr = (e) => errors.push(String(e.error?.stack || e.message || e));
  const onRej = (e) => errors.push(String(e.reason?.stack || e.reason));
  addEventListener('error', onErr); addEventListener('unhandledrejection', onRej);
  const cerr = console.error; console.error = (...a) => { errors.push(a.map(String).join(' ')); cerr.apply(console, a); };

  const a = window.__app, m = a.model, q = a.data.qpos, G = a.GESTURES;
  const t0 = performance.now();
  a.renderer.setAnimationLoop(null); const wasRunning = a.st.running; a.st.running = false;
  const res = { ok: true, version: 1, structure: { nu: m.nu, ntendon: m.ntendon, njnt: m.njnt, muscles: a.mus.length } };
  try {
    // ---- fingers
    res.fingers = {};
    for (const start of ['relax', 'fist']) {
      const rec = {};
      for (const f of [2, 3, 4, 5]) {
        say(`dita da ${start === 'relax' ? 'rilassata' : 'pugno'}, dito ${f}`);
        let seed = 101 + f; const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
        const goals = Array.from({ length: 16 }, () => { const mcp = Math.round(-20 + rnd() * 105), pip = Math.round(rnd() * 85);
          return [mcp, Math.round(-12 + rnd() * 24), pip, Math.max(0, Math.min(85, Math.round(0.7 * pip + (rnd() - 0.5) * 20)))]; });
        const TJ = [`mcp${f}_flexion`, `mcp${f}_abduction`, `pm${f}_flexion`, `md${f}_flexion`];
        rec[f] = [];
        for (const g of goals) {
          G.tmp = ['tmp', { ...G.relax[1], ...Object.fromEntries(TJ.map((n, k) => [n, g[k]])) }];
          a.resetAll(); a.st.lowerGoal = -0.12;
          if (start === 'fist') { a.setGesture('fist'); a.run(1.5); }
          a.setGesture('tmp'); a.run(2);
          rec[f].push({ g, got: TJ.map((n) => Math.round(q[m.jnt_qposadr[a.jointId(n)]] / D)) });
          await yieldNow();
        }
      }
      delete G.tmp;
      res.fingers[start] = summariseFingers(rec);
    }
    // ---- gestures
    res.gestures = {};
    for (const k of ['fist', 'grasp', 'point', 'pinch', 'open', 'thumbup', 'relax']) {
      say(`gesto ${k}`);
      a.healAll(); a.resetAll(); a.setGesture(k); const r = a.run(2);
      res.gestures[k] = { err_mean: r.err_mean_deg, err_max: r.err_max_deg, worst: r.worst, kkt: +a.kkt().toExponential(2), iters: a.SOLVER.iters };
      await yieldNow();
    }
    // ---- dumbbell
    res.dumbbell = {};
    for (const kg of [1, 2, 3, 4]) {
      say(`manubrio ${kg} kg`);
      a.healAll(); a.resetAll(); a.setObjectMass(kg); a.startSequence();
      let n = 0, maxLift = 0;
      while (a.st.seq && n < 80) { a.run(0.25); maxLift = Math.max(maxLift, a.st.objLift); n++; }
      res.dumbbell[`${kg}kg`] = { lift_cm: +(a.st.objLift * 100).toFixed(1), max_lift_cm: +(maxLift * 100).toFixed(1), msg: a.st.seqMsg ?? '' };
      await yieldNow();
    }
    a.setObjectMass(a.ids.objMass0);             // resetAll keeps the mass, and a 4 kg dumbbell on the table changes the fall
    // ---- trauma
    res.trauma = {};
    for (const key of ['fall', 'hammer', 'hammer9ms', 'hammer5kg', 'ball']) {
      const kind = key.replace(/5kg|9ms/, ''), kg0 = a.st.hammerMass, v0 = a.st.hammerSpeed;
      say(`trauma ${key}`);
      a.healAll(); a.resetAll();
      if (key === 'hammer5kg') a.st.hammerMass = 5;
      a.st.hammerSpeed = { hammer9ms: 9, hammer5kg: 4 }[key] ?? 3;     // 3 m/s: at 4 the light hammer sits on the bruise threshold
      a.startTrauma(kind);
      let n = 0; while ((a.st.trauma || a.st.after) && n < 60) { a.run(0.25); n++; }
      const inj = a.INJ();
      a.st.hammerMass = kg0; a.st.hammerSpeed = v0;
      res.trauma[key] = { injured: inj.filter((x) => x.injured).map((x) => x.id).sort(),
                           top: inj.filter((x) => x.peak > 0).sort((p, q) => q.peak / q.limit - p.peak / p.limit).slice(0, 3)
                             .map((x) => [x.id, +(x.peak / x.limit).toFixed(3)]),
                           near: inj.filter((x) => !x.injured && x.peak > 0.8 * x.limit).map((x) => x.id).sort(),
                           msg: a.st.traumaMsg ?? '', nan: [...q].some((v) => !isFinite(v)) };
      await yieldNow();
    }
    // ---- blood network on its own (a fresh Blood on the same vessels, no physics, no gravity)
    say('sangue');
    res.blood = await bloodChecks(a.st.net);
    // ---- muscle fatigue and blood (fatigue.js on its own, then the cuff seen by the muscles in the page)
    say('fatica');
    res.fatigue = await fatigueChecks(a);
    // ---- webcam lifecycle (fake camera: a canvas stream; no MediaPipe model is loaded in any of these)
    say('webcam');
    res.webcam = await webcamChecks(a);
  } catch (e) {
    res.ok = false; errors.push(String(e.stack || e));
  } finally {
    delete G.tmp;
    a.healAll(); a.resetAll(); a.st.running = wasRunning;
    let last = performance.now();                // the page's own loop, rebuilt: tick(dt) with dt capped at 50 ms
    a.renderer.setAnimationLoop((t) => { const dt = Math.min(Math.max((t - last) / 1000, 0), 0.05); last = t; a.tick(dt); });
    removeEventListener('error', onErr); removeEventListener('unhandledrejection', onRej); console.error = cerr;
  }
  res.errors = errors;
  res.wall_s = Math.round((performance.now() - t0) / 1000);
  window.__regress = res;
  say(`finita in ${res.wall_s} s${errors.length ? `, ${errors.length} errori` : ''} (window.__regress)`);
  if (report) await post(report, res);
  return res;
}

// Muscle fatigue (3CC-r) with recovery fed by blood: endurance at 50 % and 10 % of maximum with and without flow,
// recovery in 3 min after exhaustion with flow / occluded / hyperaemic flow, no drift at rest, ischaemic nerve block,
// and in the page the forearm and palm supply under a 250 mmHg cuff and after release. regress.py checks fixed ranges
async function fatigueChecks(a) {
  const { Fatigue } = await import('./fatigue.js?v=1');
  const dt = 0.004, out = {};
  const endure = (tl, s, tmax) => { const f = new Fatigue(1); for (let t = 0; t < tmax; t += dt) { f.step([tl], [s], 1, dt); if (f.avail(0) < tl) return t; } return tmax; };
  out.e50 = [endure(0.5, 1, 1200), endure(0.5, 0, 1200)];
  out.e10 = [endure(0.1, 1, 7200), endure(0.1, 0, 7200)];
  await yieldNow();
  const rec = (s) => { const f = new Fatigue(1); while (f.avail(0) >= 0.5) f.step([0.5], [1], 1, dt); const a0 = f.avail(0);
    for (let k = 0; k < 180 / dt; k++) f.step([0], [s], 1, dt); return f.avail(0) - a0; };
  out.recovery = { flow: rec(1), occluded: rec(0), hyperaemia: rec(2) };
  { const f = new Fatigue(1); for (let k = 0; k < 600 / dt; k++) f.step([0.01], [1], 1, dt); out.rest_avail = f.avail(0); }
  { const f = new Fatigue(1), n = {}; for (let m = 1; m <= 50; m++) { for (let k = 0; k < 600; k++) f.step([0], [0], 0, 0.1); if (m === 25 || m === 50) n[`m${m}`] = f.nerve; }
    for (let k = 0; k < 6000; k++) f.step([0], [1], 1, 0.1); n.back10 = f.nerve; out.nerve = n; }
  await yieldNow();
  // in the page: what the muscles get under the cuff and after release (8 s each)
  a.healAll(); a.resetAll(); a.setGesture('relax'); a.run(3);
  a.st.cuff.tourniquet = 250; a.run(8); const on = { ...a.st.sup };
  a.st.cuff.tourniquet = 0; a.run(8); const off = { ...a.st.sup };
  out.page = { cuff: on, released: off };
  out.nan = [...Object.values(on), ...Object.values(off)].some((v) => !isFinite(v));
  return out;
}

// The review found the capillary volume and the hyperaemia debt building up (rest drift to 113 % of the flow, the pulp
// at 185 % of its blood after 4 refill presses). Numbers only; regress.py checks them against fixed ranges
async function bloodChecks(net) {
  const { Blood } = await import('./blood.js?v=5');
  const DT = 0.004, beat = 60 / 72, nb = Math.round(beat / DT);
  const b = new Blood(net); b.init();
  for (let k = 0; k < 750; k++) b.step(DT);
  const V = new Float64Array(b.beds.length), Q = new Float64Array(b.beds.length);
  for (let k = 0; k < nb; k++) { b.step(DT); for (const bd of b.beds) { V[bd.k] += bd.V / nb; Q[bd.k] += bd.q / nb; } }
  for (const bd of b.beds) { bd.Vrest = V[bd.k]; bd.Q0 = Q[bd.k]; }
  const meanFlow = () => { let q = 0; for (let k = 0; k < nb; k++) { b.step(DT); q += b.handFlow() / nb; } return q; };
  const run = async (T) => { const t1 = b.t + T; let n = 0; while (b.t < t1) { b.step(DT); if (++n % 2500 === 0) await yieldNow(); } };
  const out = {}, q0 = meanFlow();
  await run(120);
  out.rest = { flow_pct: +(100 * meanFlow() / q0).toFixed(2), max_dilation: +Math.max(...b.beds.map((x) => b.vasodil(x.k))).toFixed(3) };
  const bd = b.beds.find((x) => x.region === 'pulp2'); const mins = [], refill = [], after = [];
  for (let c = 0; c < 3; c++) {
    b.pext[bd.node] = 150; let vmin = 9; for (let k = 0; k < 1250; k++) { b.step(DT); vmin = Math.min(vmin, bd.V / bd.Vrest); }
    b.pext[bd.node] = 0; let t90 = null; for (let k = 0; k < 5000; k++) { b.step(DT); if (t90 === null && bd.V / bd.Vrest >= 0.9) t90 = k * DT; }
    mins.push(+(100 * vmin).toFixed(1)); refill.push(t90 === null ? null : +t90.toFixed(2)); after.push(+(100 * bd.V / bd.Vrest).toFixed(0));
    await yieldNow();
  }
  out.crt = { min_pct: mins, refill_s: refill, after_20s_pct: after };
  await run(300);                                           // let the presses' hyperaemia fade
  const qb = meanFlow(), byName = (n) => net.nodes.findIndex((x) => x.name === n);
  const link = (p, c) => b.links.findIndex((L) => L.edge !== undefined && ((L.a === byName(p) && L.b === byName(c)) || (L.a === byName(c) && L.b === byName(p))));
  const ls = [link('ra0', 'ra1'), link('ua0', 'ua1'), link('ce0', 'ce1'), link('ba0', 'ba1')];
  const t0 = b.t; let n = 0;
  while (b.t < t0 + 120) { for (const li of ls) b.links[li].pext = 250; b.step(DT); if (++n % 2500 === 0) await yieldNow(); }
  for (const li of ls) b.links[li].pext = 0;
  let peak = 0, back = null; const tr = b.t;
  while (b.t < tr + 400) { const r = meanFlow() / qb; peak = Math.max(peak, r); if (back === null && b.t - tr > 5 && r < 1.1) back = b.t - tr; if (++n % 30 === 0) await yieldNow(); }
  out.hyperaemia = { peak_x: +peak.toFixed(2), back_within_10pct_s: back === null ? null : Math.round(back) };
  out.nan = [...b.p].some((v) => !isFinite(v));
  return out;
}

// The review found two ways to leave the camera on: a stop while getUserMedia was still pending, and a worker error.
// Each check returns {ok, detail}; ok needs no live camera track and no leftover <video> afterwards
async function webcamChecks(a) {
  const tw = a.twin(), md = navigator.mediaDevices, gum0 = md?.getUserMedia, wu0 = tw.workerUrl, streams = [], timers = [];
  const out = {};
  if (!md) return { skipped: { ok: true, detail: 'no navigator.mediaDevices' } };
  md.getUserMedia = () => new Promise((res) => setTimeout(() => {
    const cv = document.createElement('canvas'); cv.width = 64; cv.height = 48; const g = cv.getContext('2d');
    timers.push(setInterval(() => g.fillRect(0, 0, 64, 48), 50));
    const s = cv.captureStream(20); streams.push(s); res(s);
  }, 300));
  const live = () => streams.flatMap((s) => s.getTracks()).filter((t) => t.readyState === 'live').length;
  const videos = () => document.querySelectorAll('video').length;
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
  const waitFor = async (f, ms) => { const t = performance.now(); while (!f() && performance.now() - t < ms) await sleep(50); return f(); };
  const v0 = videos();
  const check = (name, extra = true) => {
    const d = { state: tw.state, live: live(), videos: videos() - v0, worker: !!tw.worker, parked: !!a.st.twinParked };
    out[name] = { ok: extra && d.live === 0 && d.videos === 0 && !d.worker && !d.parked,
                  detail: `state ${d.state}, live tracks ${d.live}, videos ${d.videos}, worker ${d.worker}, dumbbell parked ${d.parked}${tw.msg && d.state === 'error' ? ` (${tw.msg})` : ''}` };
  };
  try {
    let p = a.startTwin('camera'); await sleep(50); a.stopTwin(); await p; await sleep(100);
    check('stop_during_start', tw.state === 'off');
    p = a.startTwin('camera'); await sleep(50); a.setGesture('relax'); await p; await sleep(100);
    check('gesture_during_start', tw.state === 'off');
    tw.workerUrl = './regress-no-such-worker.js';
    await a.startTwin('camera'); await waitFor(() => tw.state === 'error', 10000);
    check('worker_error', tw.state === 'error');
    tw.workerUrl = wu0;
    await a.startTwin('camera');
    streams.at(-1)?.getVideoTracks()[0]?.dispatchEvent(new Event('ended')); await sleep(100);
    check('camera_ended', tw.state === 'error');
  } finally {
    tw.workerUrl = wu0; md.getUserMedia = gum0; timers.forEach(clearInterval);
    a.stopTwin(); streams.forEach((s) => s.getTracks().forEach((t) => t.stop()));
  }
  return out;
}

function summariseFingers(rec) {
  const out = {};
  for (const f of [2, 3, 4, 5]) {
    const r = rec[f];
    const missed = r.filter((x) => x.got.some((v, k) => Math.abs(v - x.g[k]) > 15));
    const hooks = r.filter((x) => x.g[0] < 30 && x.g[2] > 40);
    out[`f${f}`] = {
      missed: missed.length, hooks_missed: hooks.filter((x) => missed.includes(x)).length, hooks: hooks.length,
      err_mean: [0, 1, 2, 3].map((k) => +(r.reduce((s, x) => s + Math.abs(x.got[k] - x.g[k]), 0) / r.length).toFixed(1)),
      missed_list: missed.map((x) => `${x.g.join('/')} > ${x.got.join('/')}`),
    };
  }
  return out;
}

async function post(url, body) {
  try { await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }); }
  catch (e) { console.warn('regress: could not post the result', e); }
}
