// The page: choose a piece or open a MIDI file, let the hands study it, watch and hear them play it live.
// The physics runs in workers (worker.js -> stage.js); this thread draws, keeps time on the audio clock and sounds the string
// model (worklet.js). The performance is computed while it is played: playback starts as soon as the computing, at the speed
// just measured, will stay ahead until the end; if it falls behind, picture and sound wait together.
// window.__piano: state for checks and for filming.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import loadMujoco from '../vendor/mujoco/mujoco.js';
import { loadModel } from './stage.js?v=6';
import { BUILTIN, prepare, canExpress, studiesOf, label, borrow } from './pieces.js?v=5';
import { HAND } from './player.js?v=10';
import { parseMidi } from './midi.js?v=2';
import { study, mistakes, mark } from './study.js?v=1';

const $ = (id) => document.getElementById(id), num = (v, d = 0) => v.toFixed(d).replace('.', ',');
const FPS = 60, LEAD = 1.0, SHOULDER = 0.19;                        // LEAD: silence before the first note (Player.load); SHOULDER: as in player.js
const FASTEST = 8;                                                   // onsets/s in one hand that the five-finger test plays without mistakes
let mj, model, data, cfg, nmus, saved = {}, course = null;

const app = $('app'), renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.toneMapping = THREE.AgXToneMapping; renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
app.prepend(renderer.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x14171c);
scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture; scene.environmentIntensity = 0.45;
const sun = new THREE.DirectionalLight(0xfff1dd, 2.4); sun.position.set(-0.5, 1.1, 0.35); sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -0.7, right: 0.7, top: 0.5, bottom: -0.5, near: 0.1, far: 3 }); sun.shadow.normalBias = 0.002; scene.add(sun);
const camera = new THREE.PerspectiveCamera(30, 1, 0.01, 20);
const controls = new OrbitControls(camera, renderer.domElement); controls.enableDamping = true;
const root = new THREE.Group(); scene.add(root);                    // piano frame (x into the piano, y left, z up) -> three
root.matrixAutoUpdate = false; root.matrix.set(0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1);
const V = (x, y, z) => new THREE.Vector3(-y, z, -x);
const VIEWS = { insieme: ['Insieme', [-0.50, 0.06, 0.50], [0, 0.06, 0]], sopra: ['Dall’alto', [-0.06, 0.02, 0.85], [-0.02, 0.02, 0]], destra: ['Mano destra', [-0.30, -0.24, 0.20], [0, -0.10, 0.02]], sinistra: ['Mano sinistra', [-0.30, 0.34, 0.20], [0, 0.20, 0.02]], lato: ['Di lato', [0.02, -0.62, 0.14], [0, 0.05, 0.02]] };
// the camera follows the part of the keyboard used by the piece (hands: middle of each hand, m)
let viewName = 'insieme'; const centre = { R: -0.10, L: 0.20 };
function view(name = viewName) {
  viewName = name; const [, from, to] = VIEWS[name], mid = (centre.R + centre.L) / 2 - 0.05;
  const shift = name === 'destra' ? centre.R + 0.10 : name === 'sinistra' ? centre.L - 0.20 : mid;
  camera.position.copy(V(from[0], from[1] + shift, from[2])); controls.target.copy(V(to[0], to[1] + shift, to[2])); controls.update();
  for (const b of $('views').children) b.setAttribute('aria-pressed', b.dataset.view === name);
}
for (const [k, [title]] of Object.entries(VIEWS)) { const b = document.createElement('button'); b.textContent = title; b.dataset.view = k; b.onclick = () => view(k); $('views').append(b); }
function resize() { const w = app.clientWidth, h = app.clientHeight; renderer.setSize(w, h); camera.aspect = w / h; camera.fov = camera.aspect < 1 ? 60 : 30; camera.updateProjectionMatrix(); drawRoll(); }

const nodes = []; let tendons, maxSeg = 0;
const name = (k, i) => mj.mj_id2name(model, mj.mjtObj['mjOBJ_' + k].value, i) ?? '';
function build() {
  const cache = new Map(), bone = new THREE.MeshStandardMaterial({ color: 0xe8dcc4, roughness: 0.55 });
  const pad = new THREE.MeshStandardMaterial({ color: 0xd99a84, roughness: 0.6, transparent: true, opacity: 0.6 });
  const white = new THREE.MeshStandardMaterial({ color: 0xf1eee6, roughness: 0.3 }), black = new THREE.MeshStandardMaterial({ color: 0x17181b, roughness: 0.35 });
  for (let i = 0; i < model.ngeom; i++) {
    const n = name('GEOM', i), t = model.geom_type[i], s = model.geom_size.slice(3 * i, 3 * i + 3); let g, mat;
    if (n.startsWith('key')) { g = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]); mat = (model.geom_rgba[4 * i] > 0.5 ? white : black).clone(); }
    else if (n.includes('_pad_')) { g = new THREE.SphereGeometry(1, 20, 14); g.scale(s[0], s[1], s[2]); mat = pad; }
    else if (t === 7 && model.geom_group[i] === 0) {
      const m = model.geom_dataid[i]; mat = bone;
      if (!cache.has(m)) {
        const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m], fa = model.mesh_faceadr[m], fn = model.mesh_facenum[m]; g = new THREE.BufferGeometry();
        g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(model.mesh_vert.slice(3 * va, 3 * (va + vn))), 3));
        g.setIndex(new THREE.BufferAttribute(Uint32Array.from(model.mesh_face.slice(3 * fa, 3 * (fa + fn))), 1)); g.computeVertexNormals(); cache.set(m, g);
      }
      g = cache.get(m);
    } else continue;
    const node = new THREE.Mesh(g, mat); node.matrixAutoUpdate = false; node.castShadow = node.receiveShadow = true; root.add(node);
    nodes.push({ i, node, midi: n.startsWith('key') ? Number(n.slice(3)) : 0 });
  }
  maxSeg = 2 * model.nwrap;
  tendons = new THREE.InstancedMesh(new THREE.CylinderGeometry(1, 1, 1, 6), new THREE.MeshStandardMaterial({ roughness: 0.45 }), maxSeg);
  tendons.setColorAt(0, new THREE.Color()); tendons.frustumCulled = false; tendons.castShadow = true; root.add(tendons);
}
// one frame of the performance: joint angles and activations are enough, the rest is recomputed when drawing
function draw(f, glow = {}) {
  data.qpos.set(f.q); mj.mj_kinematics(model, data); mj.mj_comPos(model, data); mj.mj_tendon(model, data);
  const xp = data.geom_xpos, xm = data.geom_xmat;
  for (const { i, node, midi } of nodes) {
    const p = 3 * i, r = 9 * i; node.matrix.set(xm[r], xm[r + 1], xm[r + 2], xp[p], xm[r + 3], xm[r + 4], xm[r + 5], xp[p + 1], xm[r + 6], xm[r + 7], xm[r + 8], xp[p + 2], 0, 0, 0, 1);
    if (midi) node.material.emissive.setRGB(0.9 * (glow[midi] ?? 0), 0.22 * (glow[midi] ?? 0), 0);
  }
  const W = data.wrap_xpos, obj = data.wrap_obj, adr = data.ten_wrapadr, cnt = data.ten_wrapnum, a = new THREE.Vector3(), b = new THREE.Vector3(), m4 = new THREE.Matrix4(), qt = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), col = new THREE.Color(), rest = new THREE.Color(0x8a5450), hot = new THREE.Color(0xff3a16);
  let n = 0;
  for (let k = 0; k < 2 * nmus; k++) {
    const t = model.actuator_trnid[2 * k], act = f.a[k];
    for (let w = adr[t]; w < adr[t] + cnt[t] - 1 && n < maxSeg; w++) {
      if (obj[w] === -2 || obj[w + 1] === -2) continue;                                  // pulley: the branches are separate
      a.fromArray(W, 3 * w); b.fromArray(W, 3 * w + 3); const L = a.distanceTo(b); if (L < 1e-5) continue;
      qt.setFromUnitVectors(up, b.clone().sub(a).divideScalar(L)); const r = 0.0009 + 0.0009 * act;
      m4.compose(a.add(b).multiplyScalar(0.5), qt, new THREE.Vector3(r, L, r)); tendons.setMatrixAt(n, m4); tendons.setColorAt(n++, col.lerpColors(rest, hot, act));
    }
  }
  tendons.count = n; tendons.instanceMatrix.needsUpdate = true; tendons.instanceColor.needsUpdate = true;
  renderer.render(scene, camera);
}

// ---------------------------------------------------------------- workers
class Lane {                                                         // one worker, one job at a time
  constructor() {
    this.w = new Worker(new URL('./worker.js?v=7', import.meta.url), { type: 'module' }); this.calls = new Map(); this.ids = 0;
    this.ready = new Promise((ok, no) => {
      this.w.onmessage = ({ data: m }) => {
        if (m.ready) return ok(this);
        const c = this.calls.get(m.id); if (!c) return m.error && no(new Error(m.error));
        if (m.chunk) return c.onChunk?.(m.chunk);
        this.calls.delete(m.id); m.error ? c.no(new Error(m.error)) : c.ok(m.still ?? m.sight ?? m.r);
      };
      this.w.onerror = (e) => { const err = new Error(e.message || 'il calcolo si è interrotto'); no(err); for (const c of this.calls.values()) c.no(err); this.calls.clear(); };
    });
  }
  call(msg, onChunk) { return new Promise((ok, no) => { const id = this.ids++; this.calls.set(id, { ok, no, onChunk }); this.w.postMessage({ id, ...msg }); }); }
  stop() { this.w.postMessage('stop'); }
  end() { this.w.terminate(); for (const c of this.calls.values()) c.ok(null); this.calls.clear(); }
}
let first;                                                           // the worker that performs

// ---------------------------------------------------------------- pieces
const STORE = 'anatomical-hand.piano', mine = { pieces: {}, fix: {} };
try { const s = JSON.parse(localStorage.getItem(STORE) ?? '{}'); Object.assign(mine.pieces, s.pieces); Object.assign(mine.fix, s.fix); } catch { /* unreadable: start empty */ }
const NONE = []; let full = false;
const keep = () => { try { localStorage.setItem(STORE, JSON.stringify(mine)); full = false; } catch { full = true; } };
const pieces = BUILTIN;
let piece = null, take = null;                                       // the notes of the chosen piece at the chosen speed and length; the performance
const chosen = () => pieces[$('score').value] ?? mine.pieces[$('score').value];
const settings = (expression) => ({ speed: Number($('speed').value) / 100, max: Number($('max').value) || Infinity, expression, hand: HAND });
const studied = (id) => mine.fix[id]?.fix ?? Object.values(saved).find((s) => s.id === id)?.fix ?? null;
let versions = {};                                                   // main: as the hands play now; old: a study made with an earlier set of HANDS
function version(p, set) {
  let a = prepare(p, cfg, set), fix = studied(a.id);
  if (!fix) {                                                        // a shorter part may have been studied at this speed
    const part = studiesOf(p, cfg, mine.fix).filter((s) => s.set.hand === set.hand && s.set.speed === set.speed && !!s.set.expression === set.expression && s.set.max < set.max).sort((x, y) => y.set.max - x.set.max)[0];
    if (part) { a = borrow(a, part); fix = studied(a.id); if (fix) a.known = null; }
  }
  return { ...a, title: p.title, T: Math.max(...a.notes.map((n) => n.t + n.dur)) + LEAD + 1, set, fix: fix ?? a.borrowed ?? null, partial: !fix && a.borrowed ? a.known : null, course: null };
}
function choose() {
  const p = chosen(), set = settings($('express').checked && canExpress(p)); versions = { main: version(p, set) }; take = null;
  for (let hand = HAND - 1; hand >= 1 && !versions.old; hand--) { const old = version(p, { ...set, expression: set.expression && hand > 1, hand }); if (old.fix) versions.old = old; }
  const o = $('ready').options; o[0].disabled = !versions.main.fix; o[1].disabled = o[1].hidden = !versions.old; $('ready').value = versions.main.fix ? 'study' : versions.old ? 'old' : 'course';
  piece = $('ready').value === 'old' ? versions.old : versions.main; const a = piece;
  for (const h of 'RL') { const ys = a.notes.filter((n) => n.hand === h).map((n) => cfg.keys.find((k) => k.midi === n.midi).y); if (ys.length) centre[h] = ys.reduce((x, y) => x + y, 0) / ys.length; }
  $('express').disabled = !canExpress(p);
  const out = [`${a.notes.length} note, ${num(piece.T - LEAD - 1)} s`, [a.key, p.metre].filter(Boolean).join(', ')].filter(Boolean);
  if (a.phrases) out.push(a.phrases === 1 ? 'una frase' : `${a.phrases} frasi`);
  if (a.left.length) out.push(a.left.length === 1 ? '1 nota tolta: l’accordo è più largo della mano' : `${a.left.length} note tolte: accordi più larghi della mano`);
  if (a.fastest > FASTEST) out.push(`fino a ${num(a.fastest)} attacchi al secondo in una mano, più di quanto riesca a suonare bene (${FASTEST}): prova a rallentare`);
  out.push(piece.partial ? `studiate ${piece.partial.size} note su ${a.notes.length}` : piece.fix ? 'già studiato' : 'mai studiato'); if (full) out.push('memoria del browser piena: lo studio non resta salvato');
  $('info').textContent = out.join(' · ');
}
function list(selected) {
  const s = $('score'); s.replaceChildren(...Object.entries(pieces).map(([k, p]) => new Option(p.title, k)));
  const own = Object.entries(mine.pieces); if (own.length) { const g = document.createElement('optgroup'); g.label = 'I tuoi file'; g.append(...own.map(([k, p]) => new Option(p.title, k))); s.append(g); }
  if (selected) s.value = selected;
}
async function pick() {                                              // after any change of piece, speed or length
  halt(); choose(); view(); const p = versions.main; still = await first.call({ still: piece.notes, hand: piece.hand }); if (course) p.course = await first.call({ sight: p.notes, course });
  if (p.partial && p.course) p.fix = [...p.fix, ...p.course.filter(([i]) => !p.partial.has(i))];      // the rest as the course taught
  shownSeat = null; drawRoll();
}
// a piece comes back as it was last studied; a new one with what suits these hands: not too fast, only the start when it is long
function recall() {
  const p = chosen(), last = studiesOf(p, cfg, mine.fix)[0];
  if (last) { $('speed').value = Math.round(100 * last.set.speed); $('max').value = Number.isFinite(last.set.max) ? last.set.max : 0; $('express').checked = !!last.set.expression; return `Ho ritrovato lo studio: ${$('max').selectedOptions[0].text}, velocità ${$('speed').value} %, voto ${num(last.mark, 1)}.${Number($('max').value) ? ' Con «tutto» la parte studiata vale anche nel brano intero.' : ''}`; }
  $('express').checked = true; $('speed').value = 100; $('max').value = 0;
  if (!pieces[$('score').value]) { const a = prepare(p, cfg); if (a.fastest > FASTEST) $('speed').value = Math.max(30, Math.floor(10 * FASTEST / a.fastest) * 10); if (a.notes.at(-1).t > 60) $('max').value = 20; }
  return '';
}
async function openMidi(file) {
  try {
    const { title, tracks, beats, per, metre } = parseMidi(await file.arrayBuffer()), id = `midi-${Date.now().toString(36)}`, r3 = (v) => Math.round(v * 1e4) / 1e4;
    const name = (title && !/^(untitled|track|piano|control)/i.test(title) ? title : file.name.replace(/\.midi?$/i, '')).slice(0, 80);
    const p = { title: name, per, metre, beats: beats.map((b) => ({ t: r3(b.t), i: b.i })), tracks: tracks.map((k) => ({ notes: k.notes.map((n) => ({ midi: n.midi, t: r3(n.t), dur: r3(n.dur), vel: r3(n.vel) })) })) }, a = prepare(p, cfg);
    if (!a.notes.length) throw new Error('nessuna nota adatta alla tastiera');
    const same = Object.entries(mine.pieces).find(([, q]) => JSON.stringify(q.tracks) === JSON.stringify(p.tracks))?.[0];     // opened before
    if (same) p.title = mine.pieces[same].title; mine.pieces[same ?? id] = p; keep(); list(same ?? id);
    const back = recall(); await pick(); $('msg').textContent = back || `«${name}» è pronto. Puoi farlo suonare a prima vista o farlo studiare prima.`;
  } catch (e) { $('msg').textContent = `File non aperto: ${e.message}.`; }
}

// ---------------------------------------------------------------- live playback
let ctx, voice, live = null, still = null, shownSeat = null, busy = false;
async function audio() {
  if (!ctx) { ctx = new AudioContext(); await ctx.audioWorklet.addModule('./worklet.js?v=1'); voice = new AudioWorkletNode(ctx, 'piano', { numberOfInputs: 0, outputChannelCount: [2] }); const c = ctx.createDynamicsCompressor(); voice.connect(c).connect(ctx.destination); }
  await ctx.resume();
}
// The picture follows the sound that is heard. After the audio clock come: the latency the browser declares; CHAIN, measured on one
// PC (2026-12-26): 6 ms of the compressor's look-ahead and about 4 ms of output buffer; and what the browser cannot see (remote
// desktop, Bluetooth), set by ear with the slider and kept in this browser, apart from the studies.
const CHAIN = 0.010, DELAY = 'anatomical-hand.piano.delay'; let extra = 0;      // s
function setDelay(ms) { ms = Math.max(0, Math.min(600, Number(ms) || 0)); extra = ms / 1000; $('delay').value = ms; $('delayms').textContent = `${ms} ms`; }
const sent = () => (live?.t0 === null || !live ? live?.from ?? 0 : ctx.currentTime - live.t0);      // what is being sent to the audio output
const now = () => (live?.t0 === null || !live ? live?.from ?? 0 : sent() - (ctx.outputLatency || 0) - CHAIN - extra);      // what is heard
const send = (events) => voice.port.postMessage(events.map((e) => ({ ...e, at: live.t0 + e.t })));
function begin(from) { live.from = from; live.t0 = ctx.currentTime + 0.12 - from; voice.port.postMessage('stop'); send(take.events.filter((e) => e.t >= from)); }
function buttons() {
  $('play').textContent = live && !live.paused ? 'Pausa' : live ? 'Riprendi' : 'Suona'; $('play').disabled = busy; $('stop').disabled = !live && !busy; $('stop').textContent = busy ? 'Basta così' : 'Ferma';
  for (const k of ['score', 'load', 'speed', 'max', 'study']) $(k).disabled = busy || !!live; $('ready').disabled = busy || !!live; $('express').disabled = busy || !!live || !piece || !canExpress(chosen());
}
function halt() { if (live && !take?.r) { first.stop(); take = null; } voice?.port.postMessage('stop'); live = null; buttons(); }
const verdict = (r) => `Voto ${num(mark(r), 1)} · ${r.hit} note giuste su ${r.notes}${r.extra ? `, ${r.extra} di troppo` : ''} · scarto di tempo ${num(r.ms)} ms`;
async function play() {
  if (live) { live.paused = !live.paused; live.wait = false; await (live.paused ? ctx.suspend() : ctx.resume()); return buttons(); }
  await audio(); const fix = { study: piece.fix, old: piece.fix, course: piece.course }[$('ready').value] ?? NONE;
  live = { t0: null, from: 0, paused: false, wait: false }; const me = live; buttons();
  if (take?.r && take.fix === fix) { begin(0); return; }
  const mineTake = (take = { fix, frames: [], events: [], t: 0, r: null }), wall = performance.now(); $('msg').textContent = 'Le mani si preparano…';
  const onChunk = (c) => {
    if (live !== me) return;
    mineTake.frames.push(...c.frames); mineTake.events.push(...c.events); mineTake.t = c.t;
    if (me.t0 !== null) return send(c.events);
    const rate = c.t / ((performance.now() - wall) / 1000); mineTake.rate = rate;            // simulated seconds per second
    if (c.t > 1.2 && c.t >= piece.T * (1 - 0.85 * rate) || c.t >= piece.T) { begin(0); $('msg').textContent = `Dal vivo: ${piece.title}`; }
    else $('msg').textContent = `Le mani si preparano… ${num(Math.min(99, 100 * c.t / Math.max(1.2, piece.T * (1 - 0.85 * rate))))} %`;
  };
  try {
    const r = await first.call({ job: { notes: piece.notes, fix, set: piece.hand, fps: FPS } }, onChunk); if (live !== me || !r) return;
    mineTake.r = r; if (me.t0 === null) begin(0);
  } catch (e) { halt(); $('msg').textContent = `Errore: ${e.message}`; }
}
const jump = (t) => { if (take && live?.t0 !== null && live) begin(Math.max(0, Math.min(t, take.t - 0.2))); };

// ---------------------------------------------------------------- practice
async function practise() {
  piece = versions.main;
  busy = true; let ended = false; const lanes = [first]; buttons();
  const n = Math.max(1, Math.min(8, (navigator.hardwareConcurrency || 4) - 1)), t0 = performance.now(); let before = null, last = null;
  $('msg').textContent = `Preparo ${n} copie delle mani per studiare insieme…`;
  $('stop').onclick = () => { ended = true; $('stop').disabled = true; for (const l of lanes) l.stop(); };
  try {
    for (let i = 1; i < n; i++) lanes.push(new Lane()); await Promise.all(lanes.map((l) => l.ready));
    const idle = [...lanes], wait = [];
    const run = async (job) => { if (ended) return null; if (!idle.length) await new Promise((ok) => wait.push(ok)); const l = idle.pop(); try { return ended ? null : await l.call({ job }); } finally { idle.push(l); wait.shift()?.(); } };
    const clock = setInterval(() => { if (!ended) $('msg').textContent = `${last ? `Giro ${last.round}: voto ${num(before.mark, 1)} → ${num(last.mark, 1)}, errori per esecuzione ${num(before.wrong, 1)} → ${num(last.wrong, 1)}` : 'Prima lettura del brano'} · studia da ${Math.floor((performance.now() - t0) / 60000)} min ${Math.floor((performance.now() - t0) / 1000) % 60} s`; }, 500);
    try {
      await study({ notes: piece.notes, fix: piece.fix ?? piece.course ?? [], lanes: n < 3 ? 3 : n, seconds: Infinity, seed: 1 + Math.floor(Math.random() * 1e6), stopped: () => ended,
        play: (fix, jitter) => run({ notes: piece.notes, fix, jitter }),
        onRound: (s) => { before ??= s; last = s; piece.fix = s.fix; if (s.fix.length) { mine.fix[piece.id] = { fix: s.fix, mark: s.mark, at: Date.now(), set: { ...piece.set, max: Number.isFinite(piece.set.max) ? piece.set.max : 0 } }; keep(); } } });
    } finally { clearInterval(clock); }
    take = null; if (last) piece.partial = null; if (piece.fix) { $('ready').options[0].disabled = false; $('ready').value = 'study'; }
    $('msg').textContent = last ? `Studio finito: voto ${num(before.mark, 1)} → ${num(last.mark, 1)}, errori per esecuzione ${num(before.wrong, 1)} → ${num(last.wrong, 1)}. Premi Suona per ascoltarlo.` : 'Studio interrotto prima della prima lettura.';
    $('info').textContent = `${last?.plays ?? 0} esecuzioni di prova${full ? ' · memoria del browser piena: lo studio non resta salvato' : ' · lo studio resta salvato in questo browser'}`;
  } catch (e) { $('msg').textContent = `Studio interrotto: ${e.message}`; }
  for (const l of lanes.slice(1)) l.end();
  busy = false; $('stop').onclick = halt; buttons();
}

// ---------------------------------------------------------------- the score as bars: right hand, left hand, wrong notes
const roll = $('roll'), css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim(), INK = Object.fromEntries(['right', 'left', 'wrong', 'dim', 'line', 'ink'].map((k) => [k, css(`--${k}`)]));
const WINDOW = 16; let rollT = 0;                                    // s shown at once
function drawRoll(t = 0) {
  if (!piece) return; const r = Math.min(devicePixelRatio, 2), w = roll.clientWidth, h = roll.clientHeight, g = roll.getContext('2d');
  if (roll.width !== Math.round(w * r) || roll.height !== Math.round(h * r)) { roll.width = Math.round(w * r); roll.height = Math.round(h * r); }
  g.setTransform(r, 0, 0, r, 0, 0); g.clearRect(0, 0, w, h);
  const span = Math.min(WINDOW, piece.T), from = Math.max(0, Math.min(piece.T - span, t - span * 0.3)); rollT = from;
  const ms = piece.notes.map((n) => n.midi), lo = Math.min(...ms) - 2, hi = Math.max(...ms) + 2, X = (s) => (s - from) / span * w, Y = (m) => h - (m - lo + 0.5) / (hi - lo + 1) * h, bar = Math.max(3, Math.min(9, h / (hi - lo + 1) * 0.9));
  const done = take?.r && new Map(take.r.rows.map((q) => [q.i, q]));
  piece.notes.forEach((n, i) => {
    const x = X(n.t + LEAD), len = Math.max(3, n.dur / span * w - 1); if (x > w || x + len < 0) return;
    const missing = done && done.get(i)?.dt === null; g.fillStyle = g.strokeStyle = n.hand === 'R' ? INK.right : INK.left; g.globalAlpha = n.t + LEAD <= t ? 1 : 0.55;
    if (missing) g.strokeRect(x + 0.5, Y(n.midi) - bar / 2 + 0.5, len - 1, bar - 1); else g.fillRect(x, Y(n.midi) - bar / 2, len, bar);
  });
  g.globalAlpha = 1; g.fillStyle = INK.wrong; for (const x of take?.r?.wrong ?? []) { g.beginPath(); g.arc(X(x.t), Math.max(4, Math.min(h - 4, Y(x.midi))), 3.5, 0, 7); g.fill(); }
  if (take && !take.r) { g.fillStyle = INK.line; g.fillRect(X(0), h - 2, X(take.t) - X(0), 2); }
  if (live) { g.fillStyle = INK.ink; g.fillRect(X(t) - 1, 0, 2, h); }
  roll.setAttribute('aria-valuemax', num(piece.T)); roll.setAttribute('aria-valuenow', num(t)); roll.setAttribute('aria-valuetext', `${num(t)} secondi`);
}
roll.onclick = (e) => { const b = roll.getBoundingClientRect(); jump(rollT + (e.clientX - b.left) / b.width * Math.min(WINDOW, piece.T)); };
roll.onkeydown = (e) => { const d = { ArrowLeft: -2, ArrowRight: 2 }[e.key]; if (d) { e.preventDefault(); jump(now() + d); } };

// ---------------------------------------------------------------- frames
function seatAt(seat) {
  if (seat === shownSeat) return; shownSeat = seat;
  for (const [s, sg] of [['R', 1], ['L', -1]]) model.body_pos[3 * mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY.value, `${s}_upperarm`) + 1] = seat - sg * SHOULDER;
}
function show(t) {
  const f = take?.frames[Math.max(0, Math.min(take.frames.length - 1, Math.round(t * FPS)))];
  if (!f) { seatAt(still.seat); return draw(still); }
  const glow = {}; for (const e of take.events) { if (e.t > t) break; glow[e.midi] = e.type === 'strike' ? 1 : 0; }
  seatAt(f.seat); draw(f, glow);
}
async function pace(t) {                                             // the computing must stay ahead of the sound, not of the picture
  if (!live || live.paused || take.r) return;
  if (!live.wait && take.t - t < 0.25) { live.wait = true; await ctx.suspend(); $('msg').textContent = 'Un attimo: il calcolo raggiunge le mani…'; }
  else if (live.wait && take.t - t > 2) { live.wait = false; await ctx.resume(); $('msg').textContent = `Dal vivo: ${piece.title}`; }
}
let hold = false, count = 0;
function loop() {
  if (hold || !still || (busy && count++ % 6)) return;           // while studying the processor is for the hands controls.update();
  if (live && live.t0 !== null && take) {
    const t = now(); show(t); drawRoll(t); pace(sent());
    if (live.wait && take.r) { live.wait = false; if (!live.paused) ctx.resume(); }
    if (take.r && t > take.r.duration + 0.5) { halt(); $('msg').textContent = verdict(take.r); drawRoll(piece.T); }
  } else show(take?.r ? 1e9 : 0);
}

try {
  mj = await loadMujoco(); first = new Lane();
  const read = async (f) => { const r = await fetch(`../${f}`, /\.(xml|json)$/.test(f) ? { cache: 'no-cache' } : {}); if (!r.ok) throw new Error(`manca ${f}`); return new Uint8Array(await r.arrayBuffer()); };
  ({ model, data, cfg } = await loadModel(mj, read)); nmus = (model.nu - 8) / 2; const json = async (f) => JSON.parse(new TextDecoder().decode(await read(f)));
  saved = await json('piano/practice.json'); course = await json('piano/course.json');
  for (let v = 30; v <= 120; v += 10) $('speed').add(new Option(`${v} %`, v, v === 100, v === 100));
  if (Object.values(mine.fix).some((f) => !f.set)) { label(Object.values(mine.pieces), cfg, mine.fix); for (const f of Object.values(mine.fix)) f.set ??= { speed: 0, max: 0 }; keep(); }   // speed 0: not found, do not look again
  list('elise'); build(); await first.ready; await pick(); addEventListener('resize', resize); resize();
  try { setDelay(localStorage.getItem(DELAY)); } catch { /* storage not readable: no extra delay */ }
  $('delay').oninput = () => { setDelay($('delay').value); try { localStorage.setItem(DELAY, $('delay').value); } catch { /* full: valid until the page closes */ } };
  $('play').onclick = play; $('stop').onclick = halt; $('study').onclick = practise; $('load').onclick = () => $('file').click();
  $('file').onchange = (e) => { const f = e.target.files[0]; e.target.value = ''; if (f) openMidi(f); };
  $('score').onchange = () => { $('msg').textContent = recall() || 'Pronto.'; pick(); };
  $('speed').onchange = $('max').onchange = $('express').onchange = () => { $('msg').textContent = 'Pronto.'; pick(); };
  $('ready').onchange = () => { take = null; piece = $('ready').value === 'old' ? versions.old : versions.main; drawRoll(); };
  addEventListener('dragover', (e) => { e.preventDefault(); if (!busy && !live) document.body.classList.add('drop'); });
  addEventListener('dragleave', (e) => { if (!e.relatedTarget) document.body.classList.remove('drop'); });
  addEventListener('drop', (e) => { e.preventDefault(); document.body.classList.remove('drop'); const f = e.dataTransfer.files[0]; if (f && !busy && !live) openMidi(f); });
  $('msg').textContent = 'Pronto. Premi Suona, oppure apri un tuo file MIDI.';
  window.__piano = { show, now, get take() { return take; }, get live() { return live; }, get piece() { return piece; }, freeze: (v = true) => (hold = v), view, camera, controls, V, mistakes };
  renderer.setAnimationLoop(loop);
} catch (e) { $('msg').textContent = `Errore: ${e.message}`; throw e; }
