// Page of the piano study: computes a performance with the physics (player.js + action.js), then plays it back with the
// drawing and the string model (sound.js) on the audio clock. Computing first keeps the sound free of gaps: two hands,
// 88 keys and the muscle controller run at about real time.
// window.__piano: compute(name), show(t), take: used for checks and for filming.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import loadMujoco from '../vendor/mujoco/mujoco.js';
import { Player } from './player.js?v=2';
import { Action } from './action.js?v=1';
import { SCORES, toNotes, fiveFinger } from './scores.js?v=2';

const $ = (id) => document.getElementById(id), num = (v, d = 0) => v.toFixed(d).replace('.', ',');
const FPS = 60, LIST = { ...SCORES, five: fiveFinger(5) };
let mj, model, data, player, action, practice, take = null, playing = null;

const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.toneMapping = THREE.AgXToneMapping; renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
$('app').appendChild(renderer.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x14171c);
scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture; scene.environmentIntensity = 0.45;
const sun = new THREE.DirectionalLight(0xfff1dd, 2.4); sun.position.set(-0.5, 1.1, 0.35); sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -0.7, right: 0.7, top: 0.5, bottom: -0.5, near: 0.1, far: 3 }); sun.shadow.normalBias = 0.002; scene.add(sun);
const camera = new THREE.PerspectiveCamera(30, 1, 0.01, 20);
const controls = new OrbitControls(camera, renderer.domElement); controls.enableDamping = true;
const root = new THREE.Group(); scene.add(root);                    // piano frame (x into the piano, y left, z up) -> three
root.matrixAutoUpdate = false; root.matrix.set(0, -1, 0, 0, 0, 0, 1, 0, -1, 0, 0, 0, 0, 0, 0, 1);
const V = (x, y, z) => new THREE.Vector3(-y, z, -x);
function view() { camera.position.copy(V(-0.50, 0.06, 0.50)); controls.target.copy(V(0.0, 0.06, 0.0)); controls.update(); }
function resize() { renderer.setSize(innerWidth, innerHeight); camera.aspect = innerWidth / innerHeight; camera.fov = camera.aspect < 1 ? 60 : 30; camera.updateProjectionMatrix(); }
addEventListener('resize', resize); resize(); view();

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
    else if (t === 7 && model.geom_group[i] === 0 && !/humerus/.test(n)) {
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
function draw(f) {
  data.qpos.set(f.q); mj.mj_kinematics(model, data); mj.mj_comPos(model, data); mj.mj_tendon(model, data);
  const xp = data.geom_xpos, xm = data.geom_xmat;
  for (const { i, node, midi } of nodes) {
    const p = 3 * i, r = 9 * i; node.matrix.set(xm[r], xm[r + 1], xm[r + 2], xp[p], xm[r + 3], xm[r + 4], xm[r + 5], xp[p + 1], xm[r + 6], xm[r + 7], xm[r + 8], xp[p + 2], 0, 0, 0, 1);
    if (midi) node.material.emissive.setRGB(0.9 * (f.glow[midi] ?? 0), 0.22 * (f.glow[midi] ?? 0), 0);
  }
  const W = data.wrap_xpos, obj = data.wrap_obj, adr = data.ten_wrapadr, cnt = data.ten_wrapnum, a = new THREE.Vector3(), b = new THREE.Vector3(), m4 = new THREE.Matrix4(), qt = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), col = new THREE.Color(), rest = new THREE.Color(0x8a5450), hot = new THREE.Color(0xff3a16);
  let n = 0;
  for (let k = 0; k < model.nu - 6; k++) {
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
async function compute(key, practised = true, progress = () => {}) {
  player.fix = new Map(practised ? practice[key]?.fix ?? [] : []);
  player.load(toNotes(LIST[key])); player.reset(); action.reset();
  const frames = [], events = [], glow = {}, dt = model.opt.timestep, T = player.duration; let next = 0, wall = performance.now();
  while (data.time < T) {
    player.step(); action.step(data.time, dt, data.qpos, data.qvel, (e) => { events.push(e); glow[e.midi] = e.type === 'strike' ? 1 : 0; });
    if (data.time >= next) { next += 1 / FPS; frames.push({ q: Float64Array.from(data.qpos), a: Float32Array.from(data.ctrl.slice(0, model.nu - 6)), glow: { ...glow } }); }
    if (performance.now() - wall > 60) { progress(data.time / T); await new Promise((r) => setTimeout(r)); wall = performance.now(); }
  }
  const r = player.review(events.filter((e) => e.type === 'strike'), false);
  return (take = { key, frames, events, T, review: { notes: r.notes, hit: r.hit, extra: r.extra, f1: r.f1, rmsMs: r.rmsMs, rmsDb: r.rmsDb } });
}
const show = (t) => draw(take.frames[Math.max(0, Math.min(take.frames.length - 1, Math.round(t * FPS)))]);

let ctx, voice;
async function sound(events) {
  if (!ctx) { ctx = new AudioContext(); await ctx.audioWorklet.addModule('./worklet.js?v=1'); voice = new AudioWorkletNode(ctx, 'piano', { numberOfInputs: 0, outputChannelCount: [2] }); const c = ctx.createDynamicsCompressor(); voice.connect(c).connect(ctx.destination); }
  await ctx.resume(); const t0 = ctx.currentTime + 0.15; voice.port.postMessage(events.map((e) => ({ ...e, at: t0 + e.t }))); return t0;
}
function stop() { voice?.port.postMessage('stop'); playing = null; $('play').textContent = 'Suona'; }
$('play').onclick = async () => {
  if (playing) return stop();
  const key = $('score').value, pr = $('practised').checked; $('play').disabled = true;
  try {
    if (!take || take.key !== key || take.pr !== pr) { await compute(key, pr, (u) => ($('msg').textContent = `Le mani suonano nella simulazione: ${num(100 * u)} %`)); take.pr = pr; }
    const r = take.review; $('msg').textContent = `${r.hit} note su ${r.notes}, ${r.extra} di troppo · scarto di tempo ${num(r.rmsMs)} ms · di intensità ${num(r.rmsDb, 1)} dB`;
    playing = { t0: await sound(take.events) }; $('play').textContent = 'Ferma';
  } catch (e) { $('msg').textContent = `Errore: ${e.message}`; throw e; } finally { $('play').disabled = false; }
};
$('score').onchange = () => { if (playing) stop(); };

try {
  mj = await loadMujoco();
  const get = (u) => fetch(u, { cache: 'no-cache' }).then((r) => { if (!r.ok) throw new Error(`manca ${u}`); return r; });
  const xml = await get('./duo.xml').then((r) => r.text()), files = [...new Set([...xml.matchAll(/file="..\/model\/([^"]+)"/g)].map((m) => m[1]))];
  mj.FS.mkdir('/model'); mj.FS.mkdir('/model/meshes'); mj.FS.mkdir('/piano');
  await Promise.all(files.map(async (f) => mj.FS.writeFile(`/model/${f}`, new Uint8Array(await get(`../model/${f}`).then((r) => r.arrayBuffer())))));
  mj.FS.writeFile('/piano/duo.xml', xml);
  model = mj.MjModel.from_xml_path('/piano/duo.xml'); data = new mj.MjData(model);
  const cfg = await get('./keys.json').then((r) => r.json()); practice = await get('./practice.json').then((r) => r.json());
  player = new Player(mj, model, data, cfg);
  action = new Action(cfg, (k) => { const j = player.id('JOINT', `key${k}`); return { q: model.jnt_qposadr[j], v: model.jnt_dofadr[j] }; });
  for (const [k, s] of Object.entries(LIST)) $('score').add(new Option(s.title, k));
  build(); player.load(toNotes(LIST.ode)); player.reset();
  const still = { q: Float64Array.from(data.qpos), a: new Float32Array(model.nu - 6), glow: {} };
  $('play').disabled = false; $('msg').textContent = 'Pronto. La prima volta il brano va calcolato: circa la sua durata.';
  let hold = false; window.__piano = { compute, show, get take() { return take; }, freeze: () => (hold = true), camera, controls, V };
  draw(still);
  renderer.setAnimationLoop(() => {
    if (hold || $('play').disabled) return;                        // while computing, data belongs to the simulation
    controls.update();
    if (playing) { const t = ctx.currentTime - playing.t0; show(t); if (t > take.T + 0.5) stop(); } else draw(take ? take.frames.at(-1) : still);
  });
} catch (e) { $('msg').textContent = `Errore: ${e.message}`; throw e; }
