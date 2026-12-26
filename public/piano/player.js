// Two muscle-driven hands that read a score. Every CTRL seconds, for each hand:
//   score -> path of each fingertip (hover, keystroke, hold, release) -> joint angles (damped least squares on the
//   finger's 4 joints) -> joint torques (PD on the inertia + stiffness + the force the key needs) -> muscle activations
//   (the same box-constrained problem as the main page: min |R a - tau|^2 + lambda |a|^2, 0 <= a <= 1).
// The hands touch the keys only through contacts; nothing here moves a key or starts a sound.
// practice(): after a run the measured onsets and hammer speeds correct the next one, note by note (iterative learning).
import { RATIO, BLOW, LETOFF } from './action.js';

const CTRL = 0.004;
const LIFT = -0.05;              // m, height of the arm against duo.xml: every finger reaches the key bottom (static reach test)
const BACK = -0.010;               // m, the hand a little back: long fingers stay clear of the black keys
const S_LET = (BLOW - LETOFF) / RATIO;
const FJ = { 1: ['cmc_flexion', 'cmc_abduction', 'mp_flexion_r', 'ip_flexion_r'],
  2: ['mcp2_flexion_r', 'mcp2_abduction_r', 'pm2_flexion_r', 'md2_flexion_r'], 3: ['mcp3_flexion_r', 'mcp3_abduction_r', 'pm3_flexion_r', 'md3_flexion'],
  4: ['mcp4_flexion_r', 'mcp4_abduction_r', 'pm4_flexion', 'md4_flexion_r'], 5: ['mcp5_flexion_r', 'mcp5_abduction_r', 'pm5_flexion_r', 'md5_flexion_r'] };
const TIP = { 1: 'distal_thumb_r', 2: 'distph2_r', 3: 'distph3_r', 4: 'distph4_r', 5: 'distph5_r' };
const CAP = { 1: 'distal_thumb_coll_r', 2: 'distph2_coll_r', 3: 'distph3_coll_r', 4: 'distph4_coll_r', 5: '5distph_coll_r' };
const WRIST = ['pro_sup_r', 'deviation_r', 'flexion_r'];
// curved playing posture (rad), the pull of the null space
// Where each finger plays, measured from the middle of the hand toward the thumb. nat: natural place, in keys. reach: mm within which it
// presses its key and no other: [white, black], every 6 mm on every kind of key (NOTES.md, "Corso"). The thumb lies across the keys:
// closer than about 52 mm its side also presses the next white key. out: m, how much further out than the middle of the key it aims.
// Set 1 is the first one, from a static reach test that did not look at the neighbours: kept for pieces studied with it.
// Set 2: windows measured again with the neighbours. Set 3: the thumb's last bone lies along the key instead of across it (45 degrees: its
// pulp, 34 mm long, reached the next key), held there by more sideways force; when the hand is further in for a black key, the thumb plays white keys further in too.
//   along: weight of that direction against the place of the tip; firmT, sideT: stiffness of the thumb's joints and sideways force at its tip,
//   times the other fingers'; deep: m, how far in it may play a white key; inT: m, how much further in the arm goes for a thumb on a black key.
// Set 4, from studying 60 pieces (NOTES.md, "Sessanta brani"): the hand stays put when black and white keys come together, and is ready before it lands.
//   mixT: s, two notes of a hand this close count as together; front, frontT: m, how far in fingers and thumb then play a black key (near its
//   front edge) instead of its middle; inMix: as inT, then; deepF: as deep, for the fingers; shape: s before the keystroke when the finger
//   stops taking its place in the hand (while the arm is still travelling) and aims at the key itself; quick: m, fingers lifted
//   higher, up to this much, before notes that follow another of the hand by less than 0.25 s (pianists lift more at fast tempi: Dalla Bella
//   & Palmer 2011, PMC3121738). All found by trial (ESTIMATES).
// Set 5, for speed: with the hand still these fingers play 8 notes a second clean, so the hand now stays in one position as long as it can.
//   nat, reach: measured again with the thumb along the key (every 4 mm, 6 kinds of key), 4 mm of margin: the thumb reaches 40-80 mm, not 58-70.
//   snap, relMin, tail: a finger that plays again soon leaves its key at once: in snap of the time it has (at least relMin s), tail s after let-off.
//   risk: errors to expect per note for each of FACTS in arrange.js (tools/piano_fingers.mjs, 60 pieces with 4 fingerings each, comparing
//   different fingers on the same note; the weights of the single fingers cut by about half: with the hand still they do not show); shift: errors that avoiding a change of position is worth (ESTIMATE).
// Set 6: scales take the fingers of the method books (scales.js; books: errors it may cost, per note, before other fingers are chosen) and the thumb
//   passes under the hand (under: mm, 8 beyond the middle of the hand; it plays clean to 16, NOTES.md, "Scale"). pass: settings around a pass only.
//   smooth: the arm glides along instead of hopping from place to place; slip: s in which a finger that has let go may trail behind the hand;
//   lax: the less, the more it keeps its curved posture meanwhile; wab: weight of its sideways pull while it is in the air (the interossei
//   that pull it sideways also push it down, and it dragged on the next key); tuck: m above the keys at which the thumb crosses, below the
//   fingers. calm: when the music leaves time the arm takes up to 1.5 times as long for a move, and starts it before the last note is over (legato:
//   the part of that note that is kept): in quick jumps the little finger lagged behind, curled up, and came late to its key. Thumb on black keys:
//   77 mm at most (84 in set 5: in wide chords it did not reach them); inWide: m the hand goes further in for one more than 50 mm out, full at 70
//   (Für Elise, left hand E E G sharp: the thumb stopped 33 mm short of the key). All found by trial (ESTIMATES).
export const HAND = 6;               // the set in use for new pieces
export const HANDS = {
  1: { nat: { 1: 2, 2: 1, 3: 0, 4: -1, 5: -1.45 }, reach: Object.fromEntries(Object.entries({ 1: [20, 54], 2: [2, 29], 3: [-12, 14], 4: [-28, -4], 5: [-35, -12] }).map(([f, r]) => [f, [r, r]])), out: 0, par: { smooth: 10 } },
  2: { nat: { 1: 2.6, 2: 1, 3: 0, 4: -1, 5: -1.45 }, reach: { 1: [[58, 70], [26, 72]], 2: [[-4, 20], [-6, 26]], 3: [[-14, 10], [-18, 14]], 4: [[-24, 4], [-27, 8]], 5: [[-35, -8], [-38, -6]] }, out: 0.002, par: { early: 0, smooth: 3 } },
  3: { nat: { 1: 2.6, 2: 1, 3: 0, 4: -1, 5: -1.45 }, reach: { 1: [[58, 70], [26, 72]], 2: [[-4, 20], [-6, 26]], 3: [[-14, 10], [-18, 14]], 4: [[-24, 4], [-27, 8]], 5: [[-35, -8], [-38, -6]] }, out: 0.002, par: { early: 0, smooth: 3, along: 3, firmT: 3, sideT: 5, deep: 0.044, inT: 0.02, inMix: 0.02 } },
  4: { nat: { 1: 2.6, 2: 1, 3: 0, 4: -1, 5: -1.45 }, reach: { 1: [[58, 70], [26, 72]], 2: [[-4, 20], [-6, 26]], 3: [[-14, 10], [-18, 14]], 4: [[-24, 4], [-27, 8]], 5: [[-35, -8], [-38, -6]] }, out: 0.002, par: { early: 0, smooth: 3, along: 3, firmT: 3, sideT: 5, deep: 0.044, inT: 0.02, inMix: 0, deepF: 0.044, front: 0.062, shape: 0.03, quick: 0.006 } },
  5: { nat: { 1: 2.1, 2: 1, 3: 0, 4: -1, 5: -1.6 }, reach: { 1: [[40, 80], [40, 84]], 2: [[-4, 24], [-4, 34]], 3: [[-24, 12], [-22, 12]], 4: [[-26, 4], [-34, 4]], 5: [[-40, -6], [-46, -6]] }, out: 0.002, shift: 0.15, risk: [0.02, 0.02, 0.12, 0.06, 0, 0.04, 0, 0.05, 0.12, 0.015, 0.043, 0, 0.057, 0.06, 0.1, 0.005, 0, 0.244, 0.018, 0, 0.054, 0.031, 0.023, 0, 0, 0, 0], par: { early: 0, smooth: 3, along: 3, firmT: 3, sideT: 5, deep: 0.044, inT: 0.02, inMix: 0, deepF: 0.044, front: 0.062, shape: 0.03, quick: 0.006, snap: 0.3, tail: 0.005, relMin: 0.02 } },
  6: { nat: { 1: 2.1, 2: 1, 3: 0, 4: -1, 5: -1.6 }, reach: { 1: [[40, 80], [40, 77]], 2: [[-4, 24], [-4, 34]], 3: [[-24, 12], [-22, 12]], 4: [[-26, 4], [-34, 4]], 5: [[-40, -6], [-46, -6]] }, out: 0.002, shift: 0.15, books: 1, under: -8, risk: [0.02, 0.02, 0.12, 0.06, 0, 0.04, 0, 0.05, 0.12, 0.015, 0.043, 0, 0.057, 0.06, 0.1, 0.005, 0, 0.244, 0.018, 0, 0.054, 0.031, 0.023, 0, 0, 0, 0], par: { early: 0, smooth: 3, along: 3, firmT: 3, sideT: 5, deep: 0.044, inT: 0.02, inMix: 0, deepF: 0.044, front: 0.062, shape: 0.03, quick: 0.006, snap: 0.3, tail: 0.005, relMin: 0.02, calm: 1.5, inWide: 0.012 }, pass: { smooth: 30, slip: 0.08, lax: 4, tuck: 0.006, wab: 0.4 } } };
const POSE = { 1: [-0.1, 0.35, -0.1, -0.15], 2: [0.5, 0.05, 0.7, 0.35], 3: [0.5, 0, 0.75, 0.35], 4: [0.5, 0, 0.75, 0.35], 5: [0.45, -0.05, 0.6, 0.3] };
const ELBOW_Y = -0.0074;            // m, right elbow from the hand's middle line in duo.xml's neutral posture
const SHOULDER = 0.19;             // m from the middle of the body to the shoulder, as in tools/compose_piano.py
const ACROSS = 0.13, OUT = 0.28;    // m, how far a hand goes from in front of its shoulder: toward the other side and outward (static reach test: 0.155 and 0.31)
const SEAT = 0.12;                 // m between the middle of the body and a hand playing alone, ESTIMATE
const PX = { 1: 0.018, 2: 0.042, 3: 0.045, 4: 0.042, 5: 0.030 };  // m from the key front: where each finger plays on white keys
const PXB = { 1: 0.062, 2: 0.080, 3: 0.082, 4: 0.080, 5: 0.072 }; // on black keys
const ease = (u) => (u <= 0 ? 0 : u >= 1 ? 1 : u * u * (3 - 2 * u));

// Where the thumb passes under 2, 3 or 4, or they pass over it: single notes, the thumb on the far side of the other finger, at most three
// semitones away (four or five in broken chords: there the hand has to move, the thumb does not reach). pass: this thumb may play under the hand; run: the notes around it, played with the settings of `pass` in HANDS.
function markPasses(mine, H) {
  const single = mine.map((n, i) => !(i && n.t - mine[i - 1].t < 0.03) && !(mine[i + 1] && mine[i + 1].t - n.t < 0.03));
  for (const n of mine) n.pass = n.run = false;
  for (let i = 1; i < mine.length; i++) {
    const a = mine[i - 1], b = mine[i], [th, o] = a.finger === 1 ? [a, b] : [b, a], d = (H.s === 'R' ? 1 : -1) * (th.midi - o.midi);
    if (!single[i] || !single[i - 1] || b.t - a.t > 1 || th.finger !== 1 || o.finger < 2 || o.finger > 4 || d < 1 || d > 5) continue;
    th.pass = d < 4 && !th.k.black; for (let j = Math.max(0, i - 4); j < Math.min(mine.length, i + 4); j++) if (Math.abs(mine[j].t - b.t) < 2) mine[j].run = true;
  }
}

export class Player {
  constructor(mj, model, data, cfg) {
    Object.assign(this, { mj, model, data, cfg });
    this.key = Object.fromEntries(cfg.keys.map((k) => [k.midi, k]));
    this.id = (k, n) => { const i = mj.mj_name2id(model, mj.mjtObj['mjOBJ_' + k].value, n); if (i < 0) throw new Error('manca ' + n); return i; };
    this.kin = new mj.MjData(model);                              // scratch: kinematics of the wanted posture
    this.jac = new mj.DoubleBuffer(3 * model.nv); this.mul = new mj.DoubleBuffer(model.nv);
    this.acc = new Array(model.nv).fill(0);
    const nmus = this.nmus = (model.nu - 8) / 2;                  // muscles per hand; then 4 arm motors each
    this.kinArm = new mj.MjData(model);                           // scratch: wanted posture of the arms
    this.jacR = new mj.DoubleBuffer(3 * model.nv);
    mj.mj_forward(model, data);
    this.hands = ['R', 'L'].map((s, h) => this.buildHand(s, h, nmus));
    this.par = { kp: 1200, kt: 0.15, kd: 0.03, hover: 0.018, rel: 0.08, hold: 0.6, lam: 2e-5, pull: 0.5, kx: 350, bx: 3, fmax: 6, room: 1, smooth: 10, arc: 0.4, clear: 1, idle: 0.012, early: -0.015, stay: 0.02, away: 0.003, aim: 0.6, off: 0.24, gap: 0, xin: 0.008, xroom: 0.012, kpa: 600, kta: 200, kda: 0.05, ki: 1000, ahead: 0.002, att: 0.01, kw: 4, move: 0.08, lead: 0.006, arc0: 0.02, ff: 1, ffa: 0.7, lax: 20, set: 0.2, keep: 0.5, within: 1, margin: 4, slip: 0, mlead: 0.005, free: 0.03, wq: [1, 1, 1], side: 0.02, hand: HAND, wab: 1, tuck: 0, inWide: 0, calm: 1, legato: 0.75, along: 0, firmT: 1, sideT: 1, inT: 0, deep: 0, deepF: 0, front: 0, frontT: 0.062, shape: 0, quick: 0, snap: 0, relMin: 0.03, tail: 0.03, inMix: 0, mixT: 0.35,  drop: 0.003, firm: 2, back: 0.4 };
    this.now = this.par; this.notes = []; this.fix = new Map(); this.best = new Map(); this.time0 = 0;
  }
  buildHand(s, h, nmus) {
    const m = this.model, J = [], add = (n, kt) => { const j = this.id('JOINT', `${s}_${n}`); J.push({ q: m.jnt_qposadr[j], d: m.jnt_dofadr[j], lo: m.jnt_range[2 * j], hi: m.jnt_range[2 * j + 1], kt }); return J.length - 1; };
    const wrist = WRIST.map((n, i) => add(n, i ? 14 : 6));
    const fingers = [1, 2, 3, 4, 5].map((f) => ({ f, J: FJ[f].map((n) => add(n, f === 1 ? 1.6 : 1.2)), site: this.id('SITE', `${s}_tip_${TIP[f]}`), notes: [], pad: this.id('GEOM', `${s}_pad_${TIP[f]}`), cap: this.id('GEOM', `${s}_${CAP[f]}`), low: 0.006 }));
    const gp = m.actuator_gainprm, bp = m.actuator_biasprm, lr = m.actuator_lengthrange, a0 = m.actuator_acc0;
    const mus = Array.from({ length: nmus }, (_, i) => { const a = h * nmus + i; return { a, lr: [lr[2 * a], lr[2 * a + 1]], g: Array.from(gp.slice(10 * a, 10 * a + 10)), b: Array.from(bp.slice(10 * a, 10 * a + 10)), acc0: a0[a] }; });
    // shoulder and elbow motors; with the 3 wrist joints, 7 joints that carry the palm where armAt() wants it
    const motors = ['sh_flex', 'sh_abd', 'sh_rot', 'elbow'].map((n) => { const j = this.id('JOINT', `${s}_${n}`), a = this.id('ACTUATOR', `${s}_${n}`); return { q: m.jnt_qposadr[j], d: m.jnt_dofadr[j], lo: m.jnt_range[2 * j], hi: m.jnt_range[2 * j + 1], a, max: [m.actuator_ctrlrange[2 * a], m.actuator_ctrlrange[2 * a + 1]], qd: 0, prev: 0, w: 0, sat: 0 }; });
    const palm = this.id('BODY', `${s}_capitate_r`), P0 = Array.from(this.data.xpos.slice(3 * palm, 3 * palm + 3)), R0 = Array.from(this.data.xmat.slice(9 * palm, 9 * palm + 9));
    const shoulder = this.id('BODY', `${s}_upperarm`);
    P0[1] -= this.model.body_pos[3 * shoulder + 1] - (s === 'R' ? 1 : -1) * ELBOW_Y;   // hand centred on y = 0, as armAt() counts
    const row = new Int16Array(m.nv).fill(-1); J.forEach((x, i) => (row[x.d] = i));
    const n = nmus;
    return { s, sg: s === 'R' ? 1 : -1, J, wrist, fingers, mus, motors, shoulder, palm, P0, R0, row, qd: new Float64Array(J.length), qdPrev: new Float64Array(J.length), act: new Float64Array(n),
      H: new Float64Array(n * n), f: new Float64Array(n), C: Array.from({ length: n }, () => new Float64Array(J.length)), way: [], lift: LIFT };
  }
  // ---------------------------------------------------------------- the score becomes fingertip and arm paths
  load(notes, lead = 1.0) {
    const { nat, reach, out, par, pass, under } = HANDS[this.par.hand], P = this.now = { ...this.par, ...par }, Q = this.passing = { ...P, ...pass };
    this.lead = lead; this.notes = notes.map((n, i) => ({ ...n, i, t: n.t + lead }));
    for (const H of this.hands) {
      for (const F of H.fingers) F.notes = [];
      const mine = this.notes.filter((n) => n.hand === H.s);
      for (const n of mine) {
        const c = this.fix.get(n.i) ?? { dt: 0, kv: 1 };
        const vh = Math.sqrt(n.v * n.v + 2 * 9.81 * LETOFF), k = this.key[n.midi];
        n.vk = Math.min((vh / RATIO) * c.kv, 1.6);                     // key speed wanted at let-off
        n.T = Math.min(2 * S_LET / n.vk, 0.12);                        // constant acceleration from rest: s = v T / 2
        n.t0 = n.t - n.T - c.dt; n.t1 = Math.max(n.t + n.dur, n.t0 + n.T + 0.04); n.k = k; n.ax = c.ax ?? 0; n.ay = (c.ay ?? 0) + (c.by ?? 0) + (n.finger === 1 && !k.black ? H.sg * out : 0); n.cut = c.cut ?? 0; n.up = c.up ?? 0; n.arm = c.arm ?? 0; n.come = c.come ?? 0; n.miss = null;
        H.fingers[n.finger - 1].notes.push(n);
      }
      // arm: at each onset the hand sits where its playing fingers are over their keys (five-finger span)
      H.way = [];
      for (const n of mine) { n.rest = n.t - mine.reduce((a, m) => (m.t < n.t - 0.02 ? Math.max(a, m.t) : a), -9); n.mix = mine.some((m) => m.k.black !== n.k.black && Math.abs(m.t - n.t) < P.mixT); n.px = !n.k.black ? PX[n.finger] + BACK : n.mix && P.front ? Math.min(PXB[n.finger], n.finger === 1 ? P.frontT : P.front) : PXB[n.finger]; }
      if (pass) markPasses(mine, H);
      for (const n of mine) {
        let w = H.way.at(-1);
        if (!w || n.t - w.t > 0.02) H.way.push(w = { t: n.t, t0: n.t0, ys: [], ns: [], black: 0 });
        const y = n.k.y - H.sg * nat[n.finger] * 0.0235; w.ys.push(y); if (n.finger === 5) w.ys.push(y, y);   // the little finger decides
        const off = H.sg * nat[n.finger] * 0.0235, ends = (n.pass ? [under, 80] : reach[n.finger][n.k.black ? 1 : 0]).map((r) => n.k.y - off - P.room * (H.sg * r / 1000 - off));
        w.lo = Math.max(w.lo ?? -9, Math.min(...ends)); w.hi = Math.min(w.hi ?? 9, Math.max(...ends));
        w.t0 = Math.min(w.t0, n.t0); w.ns.push(n); w.black = Math.max(w.black, n.k.black ? n.px - PX[n.finger] + (n.finger === 1 ? (n.mix ? P.inMix : P.inT) : 0) : 0);   // how far in the arm must go: the thumb is short
      }
      for (const w of H.way) { const shift = w.ns.reduce((a, n) => a + n.arm, 0) / w.ns.length; w.y = w.ys.reduce((a, b) => a + b, 0) / w.ys.length + shift; w.lo += shift; w.hi += shift; if (P.hand > 1 && w.lo > w.hi) w.y = (w.lo + w.hi) / 2; w.x = BACK + Math.max(0, w.black - P.xin); }
      // the fingers can stretch sideways a little, so the arm need not chase every note: the shortest path within that room
      const c = H.way.map((w) => w.y), cx = H.way.map((w) => w.x);
      for (let it = 0; it < 60; it++) H.way.forEach((w, i) => {
        const a = H.way[i - 1], b = H.way[i + 1], sm = w.ns[0].run ? Q.smooth : P.smooth, ka = a ? sm * 0.1 / (w.t - a.t) : 0, kb = b ? sm * 0.1 / (b.t - w.t) : 0;
        const y = (c[i] + ka * (a?.y ?? 0) + kb * (b?.y ?? 0)) / (1 + ka + kb), x = (cx[i] + ka * (a?.x ?? 0) + kb * (b?.x ?? 0)) / (1 + ka + kb);
        w.y = w.lo < w.hi ? Math.max(w.lo, Math.min(w.hi, y)) : c[i]; w.x = Math.max(cx[i] - P.xroom, Math.min(cx[i] + P.xroom, x));
      });
      for (const w of H.way) for (const n of w.ns) { n.off = H.sg * (n.k.y + n.ay - w.y) * 1000; n.wx = w.x; n.wy = w.y; }
      // a thumb stretched far out does not get to the front of a black key: the hand goes in for it
      if (P.inWide) for (const w of H.way) w.x += P.inWide * Math.max(0, ...w.ns.map((n) => (n.finger === 1 && n.k.black && n.mix ? Math.min(1, (n.off - 50) / 20) : 0)));
      for (const w of H.way) for (const n of w.ns) n.wx = w.x;
      // when the hand is further in for a black key, the thumb plays white keys further in too (it cannot pull back that far), short of the black ones
      for (const w of H.way) for (const n of w.ns) if (!n.k.black) n.px = Math.max(n.px, Math.min(PX[n.finger] + w.x, n.finger === 1 ? P.deep : P.deepF));
      H.runs = []; for (const n of mine) if (n.run) { const r = H.runs.at(-1); if (r && n.t - r[1] < 0.8) r[1] = n.t + 0.3; else H.runs.push([n.t - 0.3, n.t + 0.3]); }
      if (!H.way.length) H.way.push({ t: 0, t0: 0, y: H.sg * -0.2, x: BACK });
      // between onsets the arm moves just in time, and the keys are let go before it does (no pedal, no dragging)
      for (let i = 1; i < H.way.length; i++) {
        const a = H.way[i - 1], b = H.way[i], dist = Math.hypot(b.y - a.y, b.x - a.x);
        b.arrive = b.t0 - Math.max(P.early, Math.min(0.05, 0.3 * (b.t0 - a.t - 0.15) + P.early)) - Math.max(...b.ns.map((n) => n.come));   // unhurried: arrive before the stroke; in a rush: during it
        b.leave = Math.max(a.t + P.stay, b.arrive - (P.move + 0.8 * dist));
        if (P.calm > 1) { const free = Math.max(...H.way.slice(0, i).flatMap((w) => w.ns.map((n) => n.t0 + n.T + P.legato * (Math.min(n.t1, b.leave - P.free) - n.t0 - n.T)))) + P.free; b.leave = Math.max(Math.min(b.leave, free), b.arrive - P.calm * (P.move + 0.8 * dist)); }   // time to spare: a calmer move
        if (dist > 0.004) for (const w of H.way.slice(0, i)) for (const n of w.ns) n.t1 = Math.min(n.t1, Math.max(b.leave - P.free, n.t0 + n.T + 0.03));
      }
      for (const n of mine) n.t1 = Math.max(n.t0 + n.T + 0.015, n.t1 - n.cut);    // practised: let this key go earlier
      for (const F of H.fingers) {
        F.notes.sort((a, b) => a.t0 - b.t0);
        for (let i = 1; i < F.notes.length; i++) { const a = F.notes[i - 1], b = F.notes[i]; a.t1 = Math.min(a.t1, Math.max(b.t0 - (a.midi === b.midi ? 0.15 : P.off), a.t0 + a.T + P.tail)); a.rel = P.snap ? Math.max(P.relMin, Math.min(P.rel, P.snap * (b.t0 - a.t1))) : P.rel; }
      }
    }
    // the player sits in front of what is played: shoulders centred on the two hands (one hand: a little to its inner side)
    const mid = this.hands.filter((H) => H.way.some((w) => w.ns)).map((H) => H.way.reduce((a, w) => a + w.y, 0) / H.way.length + H.sg * SEAT);
    this.seat = mid.length ? Math.max(-0.3, Math.min(0.3, mid.reduce((a, b) => a + b, 0) / mid.length)) : 0;
    // and leans when a hand would have to go too far across the body or too far out: slowly, around the hands' path
    const every = 0.05, n = Math.ceil((this.duration + 1) / every), want = Array.from({ length: n }, (_, i) => {
      const [r, l] = this.hands.map((H) => (H.way[0].ns ? this.armAt(H, i * every).y : null)); let lo = -9, hi = 9;
      if (r !== null) { lo = Math.max(lo, r + SHOULDER - ACROSS); hi = Math.min(hi, r + SHOULDER + OUT); }
      if (l !== null) { hi = Math.min(hi, l - SHOULDER + ACROSS); lo = Math.max(lo, l - SHOULDER - OUT); }
      return lo > hi ? (lo + hi) / 2 : Math.max(lo, Math.min(hi, this.seat));
    });
    const wide = 0.7 / every, far = want.map((x, i) => { let b = x; for (let j = Math.max(0, i - 8); j < Math.min(n, i + 9); j++) if (Math.abs(want[j] - this.seat) > Math.abs(b - this.seat)) b = want[j]; return b; });
    this.lean = far.map((_, i) => { let a = 0, b = 0; for (let j = Math.max(0, Math.round(i - wide)); j <= Math.min(n - 1, i + wide); j++) { const w = 1 + Math.cos(Math.PI * (j - i) / wide); a += w * far[j]; b += w; } return P.hand < 2 || far.every((x) => x === this.seat) ? this.seat : a / b; });
    this.leanEvery = every; this.sit(0);
  }
  sit(t) {                                                         // where the middle of the body is now
    const u = Math.min(this.lean.length - 1.001, Math.max(0, t / this.leanEvery)), i = Math.floor(u); this.seatNow = this.lean[i] + (u - i) * (this.lean[i + 1] - this.lean[i]);
    for (const H of this.hands) this.model.body_pos[3 * H.shoulder + 1] = this.seatNow - H.sg * SHOULDER;
  }
  armAt(H, t) {
    const W = H.way; let i = 1; while (i < W.length && W[i].leave < t) i++;
    if (i === 1 || W.length === 1) return W[0];
    const a = W[i - 2], b = W[i - 1], u = ease((t - b.leave) / Math.max(b.arrive - b.leave, 0.03));
    return { y: a.y + (b.y - a.y) * u, x: a.x + (b.x - a.x) * u, z: 4 * u * (1 - u) * Math.min(this.now.arc * Math.max(0, Math.abs(b.y - a.y) - this.now.arc0), 0.03) };
  }
  overBlack(x, y) { return x + 0.012 > 0.052 && this.cfg.keys.some((k) => k.black && Math.abs(k.y - y) < 0.012); }
  // loud notes: the arm rises a little before the stroke and falls with it, up to P.drop metres each way
  strokeAt(H, t) {
    const P = this.now; let z = 0; if (!P.drop) return 0;
    for (const w of H.way) for (const n of w.ns ?? []) {
      const s = t - n.t0, k = Math.min(1, Math.max(0, n.v - 1) / 3); if (!k || s < -0.14 || s > n.T + P.back) continue;
      const u = k * (s < 0 ? ease((s + 0.14) / 0.14) : s < n.T ? 1 - 2 * (s / n.T) ** 2 : -1 + ease((s - n.T) / P.back)); if (Math.abs(u) > Math.abs(z)) z = u;
    }
    return z * P.drop;
  }
  // wanted fingertip position (world), and force on the key (N)
  tipAt(H, F, t, arm) {
    const N = F.notes, P = H.P, back = arm.x; let i = 0; while (i < N.length && N[i].t1 < t) i++;
    const n = N[i], prev = N[i - 1], spot = ({ k, ax, ay, px }) => ({ x: px + ax, y: k.y + ay, top: k.top, x0: px, y0: k.y });
    const o = { x: PX[F.f] + back, y: arm.y + H.sg * HANDS[P.hand].nat[F.f] * 0.0235, top: 0, fz: 0 };   // idle place in the hand
    o.top = back > 0.005 || (P.clear && this.overBlack(o.x, o.y)) ? 0.012 : 0;
    const go = (s, u) => { o.x += (s.x - o.x) * u; o.y += (s.y - o.y) * u; o.top += (s.top - o.top) * u; };
    const near = n && (!prev || n.t0 - prev.t1 < 0.8);              // the next key comes soon: straight to it, no detour
    // on the way to the next key the finger already has the place in the hand that it needs there, instead of chasing the key from afar
    const ahead = n && P.shape && t < n.t0 ? 1 - ease((t - n.t0 + P.shape) / P.shape) : 0;
    if (n) { const s = spot(n); s.x += ahead * (arm.x - n.wx); s.y += ahead * (arm.y - n.wy); go(s, near ? 1 : ease((t - n.t0 + 0.45) / 0.35)); }
    if (n && t >= n.t0) {                                            // keystroke: constant acceleration to let-off, then hold
      const a = n.vk / n.T, tt = t - n.t0;
      if (tt < n.T) { o.z = o.top - 0.5 * a * tt * tt; o.fz = this.cfg.mEff * a + 0.5; } else { o.z = o.top - this.cfg.dip - 0.001; o.fz = P.hold + P.firm * Math.min(1, Math.max(0, n.v - 1) / 3) * Math.exp((n.T - tt) / 0.06); }   // after a loud note the finger stays firm for a moment, or it bounces
      if (!n.miss && tt >= 0.5 * n.T) { const p = 3 * F.site, X = this.data.site_xpos, s = spot(n); n.miss = [X[p] - s.x0, X[p + 1] - s.y0]; }   // where the finger landed
      return o;
    }
    let h = P.hover;                                       // height over the key: up after the last note, down before the next
    if (n) { h += n.up + P.quick * Math.max(0, 1 - n.rest / 0.25); h += (P.gap - h) * ease((t - n.t0 + 0.08) / 0.07); }
    if (prev) {
      const s = spot(prev), end = near ? Math.max(Math.min(n.t0 - 0.06, prev.t1 + 0.28), prev.t1 + 0.06) : prev.t1 + 0.28, u = ease((t - prev.t1 - P.side) / Math.max(0.03, end - prev.t1 - P.side));
      go(s, 1 - u); h = -this.cfg.dip + (h + this.cfg.dip) * ease((t - prev.t1) / (prev.rel ?? P.rel));
    }
    if (P.within) {                                                  // never aim out of the hand's reach while the arm is on its way: the finger would swing back like a whip
      const r = HANDS[P.hand].reach[F.f][1], off = H.sg * (o.y - arm.y) * 1000, held = prev && t < prev.t1 + P.slip;
      const last = n?.off;                                    // (its next key is always allowed: that is where the arm will be)
      if (!held) o.y = arm.y + H.sg * Math.max(Math.min(r[0] - P.margin, n ? last : 99), Math.min(Math.max(r[1] + P.margin, n ? last : -99), off)) / 1000;
    }
    // a finger that has just played, or waits, is relaxed: it goes up in its natural shape, wherever that is along the key.
    // Pulling it back at once asked for a claw (knuckle back, tip curled), and the flexors dropped it onto the keys
    o.loose = P.lax ? (n ? ease((n.t0 - t - P.set) / 0.08) : 1) * (prev ? ease((t - prev.t1) / 0.03) : 1) : 0;
    o.fly = (prev && t < prev.t1 ? 0 : 1) * (n ? ease((n.t0 - t - 0.03) / 0.04) : 1);
    o.z = o.top + h + (arm.z ?? 0) * (prev && t < prev.t1 ? 0 : 1);
    if (!n || n.t0 - t > 0.3) o.z += P.idle * (prev ? ease((t - prev.t1) / 0.15) : 1) * (n ? ease((n.t0 - t - 0.3) / 0.1) : 1);
    if (F.f === 1 && P.tuck && F.notes.some((n) => n.pass && Math.abs(n.t - t) < 0.8)) {                                       // under the hand the thumb stays low over the white keys: higher up it would go through the fingers above it
      const low = o.top + P.tuck, u = ease((50 - H.sg * (o.y - arm.y) * 1000) / 15); if (o.z > low) o.z += (low - o.z) * u;
    }
    return o;
  }
  // ---------------------------------------------------------------- one control tick
  control(t) {
    const { mj, model: m, data: d, kin, now: P } = this, nv = m.nv;
    this.sit(t);
    const xs = d.site_xpos, kq = kin.qpos, q = d.qpos, v = d.qvel, ctrl = d.ctrl;
    for (const H of this.hands) {                                    // posture wanted: the arm on its path
      const arm = (H.arm = this.armAt(H, t)); H.P = H.runs.some((r) => t > r[0] && t < r[1]) ? this.passing : P;
      const next = this.armAt(H, t + P.ahead), ref = [next.x, next.y, H.lift + (next.z ?? 0) + this.strokeAt(H, t + P.ahead)];   // the arm answers late: it is told early
      H.ref = ref;
      for (const c of H.motors) kq[c.q] = q[c.q];
      for (const r of H.wrist) kq[H.J[r].q] = q[H.J[r].q];
      for (const F of H.fingers) { F.goal = this.tipAt(H, F, t, arm); }
    }
    this.solveArms(); this.solve(); this.solve();
    this.acc.fill(0);
    const kp = P.kp, kd = 2 * Math.sqrt(kp);
    for (const H of this.hands) H.J.forEach((J, r) => {
      if (r > 2) H.qd[r] = kin.qpos[J.q];
      const w = Math.max(-25, Math.min(25, (H.qd[r] - H.qdPrev[r]) / CTRL)); J.w = this.fresh ? 0 : w; H.qdPrev[r] = H.qd[r];
      J.ff = this.fresh || r > 2 ? 0 : (1 - P.ffa) * J.ff + P.ffa * Math.max(-300, Math.min(300, (J.w - J.wPrev) / CTRL)); J.wPrev = J.w;
      this.acc[J.d] = P.ff * J.ff + kp * (H.qd[r] - q[J.q]) + kd * (J.w - v[J.d]);
    });
    const ka = P.kpa, da = 2 * Math.sqrt(ka);
    for (const H of this.hands) for (const c of H.motors) {
      c.w = this.fresh ? 0 : Math.max(-12, Math.min(12, (c.qd - c.prev) / CTRL)); c.prev = c.qd;
      c.ff = this.fresh ? 0 : (1 - P.ffa) * c.ff + P.ffa * Math.max(-150, Math.min(150, (c.w - c.wPrev) / CTRL)); c.wPrev = c.w;   // rad/s2, wanted acceleration
      this.acc[c.d] = P.ff * c.ff + ka * (c.qd - q[c.q]) + da * (c.w - v[c.d]);
    }
    this.fresh = false;
    mj.mj_mulM(m, d, this.mul, this.acc);
    const Ma = this.mul.GetView(), bias = d.qfrc_bias, pas = d.qfrc_passive;
    for (const H of this.hands) {
      const tau = new Float64Array(H.J.length), tm = H.motors.map((c) => Ma[c.d] + bias[c.d] - pas[c.d] + P.kta * (c.qd - q[c.q] + P.kda * (c.w - v[c.d])) + (c.int = Math.max(-6, Math.min(6, c.int + P.ki * CTRL * (c.qd - q[c.q])))));   // N·m; the slow term takes up the weight on the keys
      H.J.forEach((J, r) => { tau[r] = Ma[J.d] + bias[J.d] - pas[J.d] + (r > 2 ? (r < 7 ? P.firmT : 1) * P.kt : P.kw) * J.kt * (H.qd[r] - q[J.q] + P.kd * (J.w - v[J.d])); });
      // fingertip spring toward its path (N/m), plus the force the key needs: tau = J' F, wrist included for the latter
      for (const F of H.fingers) {
        mj.mj_jacSite(m, d, this.jac, null, F.site); const V = this.jac.GetView(), p = 3 * F.site, g = F.goal, low = this.lowest(F, d);
        const e = [g.x - xs[p], g.y - xs[p + 1], g.z - (xs[p + 2] - low)], f = [0, 0, 0];
        for (let k = 0; k < 3; k++) {
          let vk = 0; for (const J of H.J) vk += V[k * nv + J.d] * v[J.d]; for (const c of H.motors) vk += V[k * nv + c.d] * v[c.d];
          const w = F.prevGoal ? Math.max(-1, Math.min(1, ([g.x, g.y, g.z][k] - F.prevGoal[k]) / CTRL)) : 0;
          f[k] = Math.max(-P.fmax, Math.min(P.fmax, P.kx * e[k] + P.bx * (w - vk)));
        }
        F.prevGoal = [g.x, g.y, g.z];
        for (const r of F.J) tau[r] += V[H.J[r].d] * f[0] * 0.5 * (1 - (g.loose ?? 0)) + V[nv + H.J[r].d] * f[1] * (F.f === 1 ? P.sideT : 1) + V[2 * nv + H.J[r].d] * f[2];
        if (g.fz) for (const r of [...H.wrist, ...F.J]) tau[r] -= V[2 * nv + H.J[r].d] * g.fz;
        if (g.fz) H.motors.forEach((c, i) => { tm[i] -= V[2 * nv + c.d] * g.fz; });
      }
      // the motors lag like muscles: ask for more than needed for a moment, never beyond their strength
      H.motors.forEach((c, i) => {
        const now = d.act[m.actuator_actadr[c.a]], u = now + (tm[i] - now) / (1 - Math.exp(-P.lead / m.actuator_dynprm[10 * c.a]));
        ctrl[c.a] = Math.max(c.max[0], Math.min(c.max[1], u)); c.load = Math.max(c.load ?? 0, Math.abs(now) / Math.max(...c.max));
      });
      this.muscles(H, tau);
      // muscles switch on in about 10 ms and off in about 40 (Millard 2013, as in MuJoCo): push the command past the wanted
      // activation so that it is reached within P.mlead seconds, as far as the 0-1 range of a nerve command allows
      for (let i = 0; i < H.mus.length; i++) {
        const k = H.mus[i].a, now = d.act[m.actuator_actadr[k]], want = H.act[i], h = 0.5 + 1.5 * now;
        const tc = want > now ? m.actuator_dynprm[10 * k] * h : m.actuator_dynprm[10 * k + 1] / h;
        ctrl[k] = P.mlead ? Math.max(0, Math.min(1, now + (want - now) / (1 - Math.exp(-P.mlead / tc)))) : want;
      }
    }
  }
  // one step of both arms toward the wanted place and attitude of the palm: damped least squares on the 7 joints
  solveArms() {
    const { mj, model: m, kinArm: K } = this, nv = m.nv; mj.mj_kinematics(m, K); mj.mj_comPos(m, K);
    const X = K.xpos.slice(), M = K.xmat.slice(), kq = K.qpos;
    for (const H of this.hands) {
      const J = [...H.motors, ...H.wrist.map((r) => H.J[r])], b = H.palm, n = 7;
      mj.mj_jacBody(m, K, this.jac, this.jacR, b); const Jp = this.jac.GetView(), Jr = this.jacR.GetView();
      const e = [0, 1, 2].map((k) => H.P0[k] + H.ref[k] - X[3 * b + k]);
      const col = (A, o, c) => [A[o + c], A[o + 3 + c], A[o + 6 + c]], er = [0, 0, 0];     // attitude error: half the sum of axis x wanted axis
      for (let c = 0; c < 3; c++) { const a = col(M, 9 * b, c), w = col(H.R0, 0, c); er[0] += (a[1] * w[2] - a[2] * w[1]) / 2; er[1] += (a[2] * w[0] - a[0] * w[2]) / 2; er[2] += (a[0] * w[1] - a[1] * w[0]) / 2; }
      const A = Array.from({ length: n }, () => new Float64Array(n + 1)), wr = this.par.att, lam = 1e-4;
      for (let i = 0; i < n; i++) {
        for (let k = 0; k < 3; k++) { const p = Jp[k * nv + J[i].d], r = Jr[k * nv + J[i].d]; for (let j = 0; j < n; j++) A[i][j] += p * Jp[k * nv + J[j].d] + wr * r * Jr[k * nv + J[j].d]; A[i][n] += p * e[k] + wr * r * er[k]; }
        A[i][i] += lam; A[i][n] -= lam * 0.1 * kq[J[i].q];                              // weak pull to the middle posture
      }
      for (let i = 0; i < n; i++) for (let r = i + 1; r < n; r++) { const u = A[r][i] / A[i][i]; for (let c = i; c <= n; c++) A[r][c] -= u * A[i][c]; }
      for (let i = n - 1; i >= 0; i--) { for (let c = i + 1; c < n; c++) A[i][n] -= A[i][c] * A[c][n]; A[i][n] /= A[i][i]; }
      J.forEach((x, i) => { kq[x.q] = Math.max(x.lo, Math.min(x.hi, kq[x.q] + Math.max(-0.2, Math.min(0.2, A[i][n])))); });
      H.motors.forEach((c) => (c.qd = kq[c.q])); H.wrist.forEach((r) => (H.qd[r] = kq[H.J[r].q]));
      H.armErr = Math.hypot(...e);
    }
  }
  solve() {                                                        // one step of every finger toward its goal
    const { mj, model: m, kin } = this; mj.mj_kinematics(m, kin); mj.mj_comPos(m, kin);
    const sx = kin.site_xpos.slice(), kq = kin.qpos;
    for (const H of this.hands) for (const F of H.fingers) { F.low = this.lowest(F, kin); this.ik(H, F, sx, kq); }
  }
  // how far the finger's lowest point is below its site: pulp ellipsoid or bone capsule, whichever is lower
  lowest(F, d) {
    const S = this.model.geom_size, M = d.geom_xmat, X = d.geom_xpos, z = d.site_xpos[3 * F.site + 2], p = F.pad, c = F.cap;
    const pad = X[3 * p + 2] - Math.hypot(S[3 * p] * M[9 * p + 6], S[3 * p + 1] * M[9 * p + 7], S[3 * p + 2] * M[9 * p + 8]);
    const cap = X[3 * c + 2] - Math.abs(M[9 * c + 8]) * S[3 * c + 1] - S[3 * c];
    return z - Math.min(pad, cap);
  }
  ik(H, F, sx, kq) {
    const { mj, model: m, kin } = this, nv = m.nv, p = 3 * F.site, g = F.goal;
    const turn = F.f === 1 && this.now.along > 0; mj.mj_jacSite(m, kin, this.jac, turn ? this.jacR : null, F.site); const V = this.jac.GetView();
    const e = [g.x - sx[p], g.y - sx[p + 1], g.z + F.low - sx[p + 2]], n = F.J.length;
    const A = Array.from({ length: n }, () => new Float64Array(n + 1)), lz = g.loose ?? 0, lam = H.P.lam * (1 + (H.P.lax - 1) * lz), W = [0.3 * (1 - lz), 1, 1], pose = POSE[F.f];
    for (let a = 0; a < n; a++) {
      const Ja = H.J[F.J[a]];
      for (let b = 0; b < n; b++) for (let k = 0; k < 3; k++) A[a][b] += W[k] * V[k * nv + Ja.d] * V[k * nv + H.J[F.J[b]].d];
      for (let k = 0; k < 3; k++) A[a][n] += W[k] * V[k * nv + Ja.d] * e[k];
      A[a][a] += lam; A[a][n] += lam * H.P.pull * (pose[a] + H.P.keep * lz * (this.data.qpos[Ja.q] - pose[a]) - kq[Ja.q]);
    }
    if (turn) {                                                      // the thumb's last bone along the key, not across it (its side would press the next one)
      const Vr = this.jacR.GetView(), M = kin.geom_xmat, c = 9 * F.cap, s = M[c + 2] < 0 ? -1 : 1, ax = s * M[c + 2], ay = s * M[c + 5], az = s * M[c + 8], w = this.now.along * 4e-4, er = -ay;   // (2 cm)^2: rad to m
      const D = F.J.map((r) => { const j = H.J[r].d; return Vr[2 * nv + j] * ax - Vr[j] * az; }); for (let a = 0; a < n; a++) { for (let b = 0; b < n; b++) A[a][b] += w * D[a] * D[b]; A[a][n] += w * D[a] * er; }
    }
    for (let i = 0; i < n; i++) for (let r = i + 1; r < n; r++) { const u = A[r][i] / A[i][i]; for (let c = i; c <= n; c++) A[r][c] -= u * A[i][c]; }
    for (let i = n - 1; i >= 0; i--) { for (let c = i + 1; c < n; c++) A[i][n] -= A[i][c] * A[c][n]; A[i][n] /= A[i][i]; }
    for (let a = 0; a < n; a++) { const J = H.J[F.J[a]]; kq[J.q] = Math.max(J.lo, Math.min(J.hi, kq[J.q] + Math.max(-0.25, Math.min(0.25, A[a][n])))); }
  }
  muscles(H, tau) {
    const { mj, data: d } = this, n = H.mus.length, nh = tau.length;
    const len = d.actuator_length, vel = d.actuator_velocity, mom = d.actuator_moment, rn = d.moment_rownnz, ra = d.moment_rowadr, ci = d.moment_colind;
    H.mus.forEach((mu, i) => {
      const c = H.C[i]; c.fill(0); const a = mu.a;
      const g = mj.mju_muscleGain(len[a], vel[a], mu.lr, mu.acc0, mu.g), b = mj.mju_muscleBias(len[a], mu.lr, mu.acc0, mu.b);
      for (let k = ra[a]; k < ra[a] + rn[a]; k++) { const h = H.row[ci[k]]; if (h < 0) continue; c[h] = mom[k] * g; tau[h] -= mom[k] * b; }
    });
    const W = this.par.wq, P = H.P; H.J.forEach((x, h) => { const w = h > 6 && (h - 7) % 4 === 1 ? 1 - (1 - P.wab) * (H.fingers[(h - 3) >> 2].goal.fly ?? 0) : W[h < 3 ? 0 : h < 7 ? 1 : 2]; if (w !== 1) { tau[h] *= w; for (let i = 0; i < n; i++) H.C[i][h] *= w; } });
    let tr = 0; const Hm = H.H, f = H.f;
    for (let i = 0; i < n; i++) {
      const c = H.C[i]; let s = 0; for (let h = 0; h < nh; h++) s += c[h] * tau[h]; f[i] = s;
      for (let j = i; j < n; j++) { const e = H.C[j]; let u = 0; for (let h = 0; h < nh; h++) u += c[h] * e[h]; Hm[i * n + j] = Hm[j * n + i] = u; }
      tr += Hm[i * n + i];
    }
    for (let i = 0; i < n; i++) Hm[i * n + i] += 2e-4 * tr / n;
    boxQP(Hm, f, H.act, n);
  }
  reset() { this.mj.mj_resetData(this.model, this.data); this.fresh = true; const q = this.data.qpos;
    this.kinArm.qpos.set(q);
    for (const H of this.hands) { const w = this.armAt(H, 0); H.act.fill(0); H.ref = [w.x, w.y, H.lift + (w.z ?? 0)]; }
    for (let it = 0; it < 80; it++) this.solveArms();
    for (const H of this.hands) {
      for (const c of H.motors) { q[c.q] = c.prev = c.qd; c.load = c.int = c.ff = c.wPrev = 0; } for (const r of H.wrist) q[H.J[r].q] = H.qd[r];
      for (const F of H.fingers) F.J.forEach((r, i) => (q[H.J[r].q] = POSE[F.f][i])); }
    this.kin.qpos.set(q);
    for (const H of this.hands) { H.P = this.now; const arm = this.armAt(H, 0); for (const F of H.fingers) { F.goal = this.tipAt(H, F, 0, arm); F.prevGoal = null; } }
    for (let it = 0; it < 30; it++) { this.solve(); }                  // start already in the playing posture
    q.set(this.kin.qpos); this.mj.mj_forward(this.model, this.data); this.steps = 0; }
  // one physics step; the control runs every CTRL seconds
  step() { if (this.steps % Math.round(CTRL / this.model.opt.timestep) === 0) this.control(this.data.time); this.mj.mj_step(this.model, this.data); this.steps++; }
  get duration() { return this.notes.reduce((a, n) => Math.max(a, n.t + n.dur), 0) + 1; }
  // corrections of one note for the next run: start earlier or later, press harder or softer, land elsewhere on the key.
  // The best result of each note is kept; when a change made it worse, go back to it and try a smaller one
  learn(n, s, near) {
    const now = this.fix.get(n.i) ?? { dt: 0, kv: 1 }, m = this.best.get(n.i) ?? { cost: Infinity, step: 1 };
    const cost = (s ? Math.abs(s.t - n.t) / 0.03 + Math.abs(20 * Math.log10(s.v / n.v)) / 6 : 6) + 2 * near.length;
    if (cost <= m.cost) this.best.set(n.i, { cost, step: Math.min(1, m.step * 1.3), fix: { ...now }, s, near, miss: n.miss });
    else { m.step *= 0.5; }
    const b = this.best.get(n.i), c = { ...b.fix }, g = b.step, lim = (v) => Math.max(-0.012, Math.min(0.012, v));
    if (b.cost < 0.6) { this.fix.set(n.i, c); return; }              // good enough: leave it alone
    if (b.s) { c.dt += 0.7 * g * (b.s.t - n.t); c.kv = Math.max(0.5, Math.min(3.5, c.kv * Math.pow(n.v / b.s.v, 0.5 * g))); } else c.kv = Math.min(3.5, c.kv * (1 + 0.25 * g));
    for (const e of b.near) c.by = Math.max(-0.006, Math.min(0.006, (c.by ?? 0) - Math.sign(this.key[e.midi].y - n.k.y) * this.par.away * g));   // a neighbour sounded: land further from it
    if (b.miss) { c.ax = lim((c.ax ?? 0) - 0.5 * this.par.aim * g * b.miss[0]); c.ay = lim((c.ay ?? 0) - this.par.aim * g * (b.miss[1] - (c.by ?? 0))); }
    this.fix.set(n.i, c);
  }
  // compares what sounded with the score; also learns the corrections for the next run
  // which finger is on a key right now, and the notes it played before and plays next (for practice: whose fault is it)
  culprit(midi) {
    const k = this.key[midi], X = this.data.site_xpos, t = this.data.time; let best = null;
    for (const H of this.hands) for (const F of H.fingers) {
      const p = 3 * F.site, off = Math.abs(X[p + 1] - k.y), z = X[p + 2], c = off * 1000 + Math.max(0, z * 1000);
      if (!best || c < best.c) best = { c, H, F };
    }
    const N = best.F.notes, i = N.findLastIndex((n) => n.t0 <= t);
    return { hand: best.H.s, finger: best.F.f, prev: N[i]?.i ?? -1, next: N[i + 1]?.i ?? -1, held: i >= 0 && t < N[i].t1, side: Math.sign(k.y - (N[i]?.k.y ?? k.y)), nside: Math.sign(k.y - (N[i + 1]?.k.y ?? k.y)) };
  }
  review(strikes, learn = true, window = 0.12) {
    const used = new Set(), rows = [], used0 = new Set(strikes.filter((s) => this.notes.some((n) => n.midi === s.midi && Math.abs(n.t - s.t) < window)));   // used0: strikes that were asked
    for (const n of this.notes) {
      let best = null;
      for (const s of strikes) if (!used.has(s) && s.midi === n.midi && Math.abs(s.t - n.t) < window && (!best || Math.abs(s.t - n.t) < Math.abs(best.t - n.t))) best = s;
      if (best) used.add(best);
      rows.push({ n, s: best, dt: best ? best.t - n.t : null, r: best ? best.v / n.v : null });
      if (learn) this.learn(n, best, strikes.filter((s) => !used0.has(s) && Math.abs(s.t - n.t) < 0.12 && this.key[s.midi].y !== n.k.y && Math.abs(this.key[s.midi].y - n.k.y) < 0.026));
    }
    const hit = rows.filter((r) => r.s), extra = strikes.filter((s) => !used.has(s)), P = strikes.length ? hit.length / strikes.length : 0, R = hit.length / rows.length;
    const rms = (f) => Math.sqrt(hit.reduce((a, r) => a + f(r) ** 2, 0) / Math.max(hit.length, 1));
    return { notes: rows.length, hit: hit.length, extra: extra.length, f1: P + R ? 2 * P * R / (P + R) : 0, rmsMs: 1000 * rms((r) => r.dt), rmsDb: rms((r) => 20 * Math.log10(r.r)), rows, extras: extra };
  }
}

// min 0.5 x'Hx - f'x, 0 <= x <= 1: projected Newton (Bertsekas 1982), as in ../main.js (boxQP)
let L, G, D, X, I;
function boxQP(H, f, x, n) {
  if (!L || G.length < n) { L = new Float64Array(n * n); G = new Float64Array(n); D = new Float64Array(n); X = new Float64Array(n); I = new Int32Array(n); }
  const obj = (v) => { let s = 0; for (let i = 0; i < n; i++) { let r = 0; for (let j = 0; j < n; j++) r += H[i * n + j] * v[j]; s += v[i] * (0.5 * r - f[i]); } return s; };
  for (let it = 0; it < 40; it++) {
    let nf = 0;
    for (let i = 0; i < n; i++) {
      let r = -f[i]; for (let j = 0; j < n; j++) r += H[i * n + j] * x[j]; G[i] = r;
      if (!(x[i] <= 1e-12 && r > 0) && !(x[i] >= 1 - 1e-12 && r < 0)) I[nf++] = i;
    }
    if (!nf) break;
    for (let a = 0; a < nf; a++) for (let b = 0; b <= a; b++) {
      let s = H[I[a] * n + I[b]]; for (let k = 0; k < b; k++) s -= L[a * n + k] * L[b * n + k];
      L[a * n + b] = a === b ? Math.sqrt(Math.max(s, 1e-18)) : s / L[b * n + b];
    }
    for (let a = 0; a < nf; a++) { let s = -G[I[a]]; for (let k = 0; k < a; k++) s -= L[a * n + k] * D[k]; D[a] = s / L[a * n + a]; }
    for (let a = nf - 1; a >= 0; a--) { let s = D[a]; for (let k = a + 1; k < nf; k++) s -= L[k * n + a] * D[k]; D[a] = s / L[a * n + a]; }
    const f0 = obj(x); let t = 1, delta = 0;
    for (let ls = 0; ls < 30; ls++, t *= 0.5) {
      X.set(x); let gd = 0;
      for (let a = 0; a < nf; a++) { const i = I[a]; X[i] = Math.min(Math.max(x[i] + t * D[a], 0), 1); gd += G[i] * (X[i] - x[i]); }
      if (obj(X) <= f0 + 1e-4 * gd) break;
    }
    for (let i = 0; i < n; i++) delta = Math.max(delta, Math.abs(X[i] - x[i]));
    x.set(X); if (delta < 1e-7) break;
  }
}
