// From plain notes (a MIDI file) to a part these hands can play: which hand, which finger, and what has to be left out.
// Both choices are beam searches over the onsets of the piece. The costs are ESTIMATES in arbitrary units, built on what this
// model can do rather than on a teacher's rules: fingers reach as far as HANDS in player.js says (measured), the arm carries the
// hand between positions, scales take the fingers of the method books (scales.js), a released finger needs about 0.15-0.24 s before it plays again.
import { HANDS, HAND } from './player.js?v=10';
import { hammerSpeed } from './scores.js?v=4';
import { scaleRuns, keyOf } from './scales.js?v=1';

const WHITE = 23.5, BEAM = 80, TOGETHER = 0.03;                    // mm per white key; onsets closer than this are one chord
const TRAVEL = { base: 0.08, perMetre: 0.8 };                       // s, the arm's time for a move, as in player.load (move, dist)
export const SOFTEST = 0.3;                                         // loudness 0..1: below it (0.8 m/s) the stroke is unreliable, see NOTES.md

const groupsOf = (notes) => { const out = []; for (const n of notes) { const g = out.at(-1); if (g && n.t - g.t < TOGETHER) g.notes.push(n); else out.push({ t: n.t, notes: [n] }); } return out; };

// widest chord in mm, thumb to little finger: a sixth (B2-D3-G3 in the Ode, 118 mm) is played right in the tests; a seventh and an octave do not fit
const SPAN = 119, MOST = 4;             // MOST: notes at once in one hand

// ---------------------------------------------------------------- hands
export function splitHands(tracks, y, set = HAND) {
  const full = tracks.filter((k) => k.notes.length), mean = (k) => k.notes.reduce((a, n) => a + n.midi, 0) / k.notes.length;
  let written = false;
  if (full.length === 2) {                                         // the usual piano file: one track per hand
    const [a, b] = full, [r, l] = mean(a) >= mean(b) ? [a, b] : [b, a], both = [...r.notes.map((n) => ({ ...n, hand: 'R' })), ...l.notes.map((n) => ({ ...n, hand: 'L' }))].sort((p, q) => p.t - q.t || p.midi - q.midi);
    // set 5 on: the written hands, unless the two would need the same place on the keyboard (they bump into each other)
    if (!HANDS[set].risk || !crowded(both, y)) return both;
    written = true; full.splice(0, 2, { notes: both });
  }
  const notes = full.flatMap((k) => k.notes).sort((a, b) => a.t - b.t || a.midi - b.midi), groups = groupsOf(notes);
  // state: where each hand is (mm, high notes positive) and since when; choice: how many of the chord's lowest notes go left
  let beam = [{ cost: 0, L: { p: -y(50), t: -9 }, R: { p: -y(70), t: -9 }, cut: [] }];
  for (const g of groups) {
    const ns = g.notes.sort((a, b) => a.midi - b.midi), next = [];
    for (const s of beam) for (let k = 0; k <= ns.length; k++) {
      let cost = s.cost; const to = { L: s.L, R: s.R };
      for (const [h, part] of [['L', ns.slice(0, k)], ['R', ns.slice(k)]]) {
        if (!part.length) continue;
        const lo = -y(part[0].midi), hi = -y(part.at(-1).midi), was = s[h], p = Math.max(hi - 45, Math.min(lo + 45, was.p)), d = Math.abs(p - was.p) / 1000;
        cost += 10 * d + 40 * Math.max(0, TRAVEL.base + TRAVEL.perMetre * d - (g.t - was.t)) * (d > 0.004) + (written ? Math.min(3, 0.3 * Math.max(0, hi - lo - SPAN)) : 0.3 * Math.max(0, hi - lo - SPAN)) + 3 * Math.max(0, part.length - MOST);
        to[h] = { p, t: g.t };
      }
      if (written) ns.forEach((n, i) => (cost += 1.5 * ((i < k ? 'L' : 'R') !== n.hand)));
      cost += 0.05 * Math.max(0, 100 - (to.R.p - to.L.p)) + 0.002 * (Math.abs(to.R.p + y(72)) + Math.abs(to.L.p + y(48)));   // hands apart, each on its side
      next.push({ cost, ...to, cut: { k, prev: s.cut } });
    }
    beam = next.sort((a, b) => a.cost - b.cost).slice(0, BEAM);
  }
  let c = beam[0].cut; for (let i = groups.length - 1; i >= 0; i--, c = c.prev) groups[i].notes.forEach((n, j) => (n.hand = j < c.k ? 'L' : 'R'));
  return notes;
}

// seconds in which the two hands, each at the middle of its last chord, are closer than two hands fit side by side
const CROWD = 85;                                                   // mm between their middles: ESTIMATE, a hand is about that wide at the knuckles
function crowded(notes, y) {
  const at = {}; let n = 0; for (const g of groupsOf(notes)) { for (const h of 'RL') { const p = g.notes.filter((q) => q.hand === h).map((q) => -y(q.midi)); if (p.length) at[h] = { p: (Math.min(...p) + Math.max(...p)) / 2, t: g.t }; } if (at.R && at.L && Math.abs(at.R.t - at.L.t) < 1 && at.R.p - at.L.p < CROWD) n++; }
  return n > 1;
}

// ---------------------------------------------------------------- what the hand can hold
// Leaves out what the hand cannot reach: the melody (right hand: highest note; left hand: lowest) stays, then the nearest notes.
function reduce(notes, hand, y) {
  const kept = [], out = [];
  for (const g of groupsOf(notes)) {
    const seen = new Set(), ns = g.notes.sort((a, b) => (hand === 'R' ? b.midi - a.midi : a.midi - b.midi)).filter((n) => (seen.has(n.midi) ? false : seen.add(n.midi)));
    ns.forEach((n, i) => (i < MOST && Math.abs(y(n.midi) - y(ns[0].midi)) <= SPAN ? kept : out).push(n));
  }
  return { kept: kept.sort((a, b) => a.t - b.t || a.midi - b.midi), out };
}

// ---------------------------------------------------------------- fingers
const SUBSETS = {}; for (let m = 1; m < 32; m++) { const f = [1, 2, 3, 4, 5].filter((i) => m & (1 << (i - 1))); (SUBSETS[f.length] ??= []).push(f); }
const WEAK = { 1: 0.15, 2: 0, 3: 0, 4: 0.25, 5: 0.35 }, ONBLACK = { 1: 1.6, 2: 0, 3: 0, 4: 0, 5: 0.7 };
// Beam search; a state keeps the arm's position, the last key and time of each finger, and the cost so far.
// y(midi): key position in mm, positive to the player's left; black(midi)
export function fingerHand(notes, hand, y, black, set = HAND, key = null) {
  if (!notes.length) return notes; if (HANDS[set].risk) return fingerByRisk(notes, hand, y, black, set, { risk: HANDS[set].risk, wish: HANDS[set].books ? scaleRuns(notes, hand, key) : null });
  const { nat: NAT, reach } = HANDS[set];
  const sg = hand === 'R' ? 1 : -1, groups = groupsOf(notes);
  let beam = [{ cost: 0, arm: null, t: -9, last: {}, path: null }];
  for (const g of groups) {
    const ns = g.notes.sort((a, b) => sg * (a.midi - b.midi)), next = [];   // from the thumb's side to the little finger's
    for (const s of beam) for (const fs of SUBSETS[ns.length]) {
      // arm positions (middle line of the hand) from which every finger reaches its key, and the relaxed one
      let lo = -1e9, hi = 1e9, rest = 0, cost = s.cost;
      ns.forEach((n, i) => {
        const f = fs[i], r = reach[f][black(n.midi) ? 1 : 0], a = y(n.midi) - sg * r[0], b = y(n.midi) - sg * r[1];
        lo = Math.max(lo, Math.min(a, b)); hi = Math.min(hi, Math.max(a, b)); rest += (y(n.midi) - sg * NAT[f] * WHITE) / ns.length;
        cost += WEAK[f] + (black(n.midi) ? ONBLACK[f] : 0);
        const was = s.last[f], dt = g.t - (was?.t ?? -9);
        if (was) cost += was.midi === n.midi ? 8 * Math.max(0, 0.18 - dt) : 2.5 + 25 * Math.max(0, 0.30 - dt);   // same finger: again on its key, or on another one
      });
      if (lo > hi) { cost += 0.8 * (lo - hi); lo = hi = (lo + hi) / 2; }                                            // more than the hand opens
      const arm = s.arm === null ? Math.max(lo, Math.min(hi, rest)) : Math.max(lo, Math.min(hi, 0.7 * s.arm + 0.3 * rest)), d = s.arm === null ? 0 : Math.abs(arm - s.arm), dt = g.t - s.t;
      cost += 0.05 * d + 0.015 * Math.abs(arm - rest) + 50 * Math.max(0, TRAVEL.base + TRAVEL.perMetre * d / 1000 - dt) * (d > 4);
      // a key still held keeps its finger there: the arm must stay within its reach, or the key is let go early
      for (const f of [1, 2, 3, 4, 5]) { const w = s.last[f]; if (!w || w.end < g.t + 0.05 || fs.includes(f)) { if (w && w.end > g.t + 0.05) cost += 2; continue; } const off = sg * (y(w.midi) - arm), r = reach[f][black(w.midi) ? 1 : 0]; cost += 0.06 * Math.max(0, r[0] - off, off - r[1]); }
      const last = { ...s.last }; ns.forEach((n, i) => (last[fs[i]] = { midi: n.midi, t: g.t, end: n.t + n.dur }));
      next.push({ cost, arm, t: g.t, last, path: { fs, prev: s.path } });
    }
    beam = next.sort((a, b) => a.cost - b.cost).slice(0, BEAM);
  }
  let p = beam[0].path; for (let i = groups.length - 1; i >= 0; i--, p = p.prev) groups[i].notes.forEach((n, j) => (n.finger = p.fs[j]));
  return notes;
}

// Set 5 on: the cost of a fingering is the number of errors to expect, learnt from what these hands did with many fingerings, good and bad
// (tools/piano_fingers.mjs). What decides, per note: which finger on which colour, how long that finger had to get ready, how fast the arm runs.
export const FACTS = ['1w', '2w', '3w', '4w', '5w', '1b', '2b', '3b', '4b', '5b', 'same key < .2 s', 'same key < .3 s', 'other key < .3 s', 'other key < .6 s',
  'arm speed', 'arm speed > .2 m/s', 'arm way', 'out of reach', 'off place 1', 'off place 2', 'off place 3', 'off place 4', 'off place 5', '2 notes', '3 notes', '4 notes', 'other colour'];
const PASS = 3;                                                     // semitones the thumb passes at most: a tone, or the augmented second of minor scales
const pos = (x) => Math.max(0, x);
// o.wish: fingers of the method books for some of the notes (scales.js), kept unless they cost BOOKS errors more than others
// o.risk: weight of each fact; o.play: the fingers are already chosen, only count; o.noise(): added to a choice, to try unusual ones; o.log(note, facts)
export function fingerByRisk(notes, hand, y, black, set, { risk, play = false, noise = null, log = null, wish = null }) {
  const { nat: NAT, reach, shift: SHIFT, books: BOOKS = 0, under = null } = HANDS[set], sg = hand === 'R' ? 1 : -1, groups = groupsOf(notes);
  let beam = [{ cost: 0, arm: null, t: -9, last: {}, black: 0, path: null }];
  for (const g of groups) {
    const ns = g.notes.sort((a, b) => sg * (a.midi - b.midi)), next = [], dark = ns.some((n) => black(n.midi)) ? 1 : 0;
    for (const s of beam) for (const fs of play ? [ns.map((n) => n.finger)] : SUBSETS[ns.length]) {
      let lo = -1e9, hi = 1e9, rest = 0;
      ns.forEach((n, i) => { const f = fs[i], r = f === 1 && under !== null && ns.length === 1 && !black(n.midi) ? [under, 80] : reach[f][black(n.midi) ? 1 : 0], a = y(n.midi) - sg * r[0], b = y(n.midi) - sg * r[1]; lo = Math.max(lo, Math.min(a, b)); hi = Math.min(hi, Math.max(a, b)); rest += (y(n.midi) - sg * NAT[f] * WHITE) / ns.length; });
      const out = pos(lo - hi); if (out) lo = hi = (lo + hi) / 2;
      // the hand stays where it is if its fingers get there, or goes where they are at ease: the search tries both and looks at what comes next
      const stay = Math.max(lo, Math.min(hi, s.arm ?? rest)), ease = Math.max(lo, Math.min(hi, rest));
      for (const arm of Math.abs(stay - ease) < 4 || play ? [stay] : [stay, ease]) {
      const d = s.arm === null ? 0 : Math.abs(arm - s.arm), v = Math.min(800, d / Math.max(0.05, g.t - s.t));   // mm, mm/s
      let cost = s.cost + (wish ? BOOKS * ns.reduce((a, n, i) => a + (wish.has(n) && wish.get(n) !== fs[i]), 0) : 0) + (noise ? noise() : 0) + 0.0005 * Math.abs(arm - rest);
      // as taught to beginners: stay in one position (one finger per key) as long as the music allows, and move it at rests and long notes;
      // no finger slides to another key, and higher notes take higher fingers, unless the thumb passes under 2, 3 or 4 to a white key close by
      // (or they pass over it): from set 6 on, before that the thumb was not allowed under. ESTIMATES
      if (s.arm !== null) {
        const calm = g.t - s.t > 0.6 ? 0.5 : 1; if (d > 6) cost += SHIFT * calm;
        ns.forEach((n, i) => { const was = s.last[fs[i]]; if (was && was.midi !== n.midi && was.t === s.t) cost += 2 * SHIFT; });
        ns.forEach((n, i) => { for (const f of [1, 2, 3, 4, 5]) if (f !== fs[i] && s.last[f]?.midi === n.midi && g.t - s.last[f].t < 1) cost += SHIFT; });   // a key that comes back keeps its finger
        if (ns.length === 1 && s.one && (ns[0].midi - s.one.midi) * sg * (fs[0] - s.one.f) < 0) {
          const [thumb, other, f] = fs[0] === 1 ? [ns[0].midi, s.one.midi, s.one.f] : [s.one.midi, ns[0].midi, fs[0]], pass = BOOKS && (fs[0] === 1 || s.one.f === 1) && f < 5 && !black(thumb) && Math.abs(thumb - other) <= PASS;
          if (!pass) cost += 2 * SHIFT * calm;
        }
      }
      ns.forEach((n, i) => {
        const f = fs[i], x = new Float64Array(FACTS.length), was = s.last[f], dt = g.t - (was?.t ?? -9); x[f - 1 + (black(n.midi) ? 5 : 0)] = 1;
        if (was?.midi === n.midi) { x[10] = pos(0.2 - dt) / 0.1; x[11] = pos(0.3 - dt) / 0.1; } else if (was) { x[12] = pos(0.3 - dt) / 0.1; x[13] = pos(0.6 - dt) / 0.3; }
        x[14] = v / 200; x[15] = pos(v - 200) / 200; x[16] = Math.min(d, 200) / 100; x[17] = out / 10; x[17 + f] = Math.abs(sg * (y(n.midi) - arm) - NAT[f] * WHITE) / 10;
        if (ns.length > 1) x[21 + Math.min(4, ns.length)] = 1; x[26] = s.arm !== null && dark !== s.black ? 1 : 0;
        if (log) log(n, x); else for (let k = 0; k < x.length; k++) cost += risk[k] * x[k];
      });
      // a key still held keeps its finger there: the arm must stay within its reach, or the key is let go early
      for (const f of [1, 2, 3, 4, 5]) { const w = s.last[f]; if (!w || w.end < g.t + 0.05 || fs.includes(f)) { if (w && w.end > g.t + 0.05) cost += 0.1; continue; } const off = sg * (y(w.midi) - arm), r = reach[f][black(w.midi) ? 1 : 0]; cost += 0.003 * pos(Math.max(r[0] - off, off - r[1])); }
      const last = { ...s.last }; ns.forEach((n, i) => (last[fs[i]] = { midi: n.midi, t: g.t, end: n.t + n.dur }));
      next.push({ cost, arm, t: g.t, last, black: dark, one: ns.length === 1 ? { midi: ns[0].midi, f: fs[0] } : null, path: { fs, prev: s.path } });
      }
    }
    beam = next.sort((a, b) => a.cost - b.cost).slice(0, BEAM);
  }
  if (!play) { let p = beam[0].path; for (let i = groups.length - 1; i >= 0; i--, p = p.prev) groups[i].notes.forEach((n, j) => (n.finger = p.fs[j])); }
  return notes;
}

// ---------------------------------------------------------------- all together
// tracks: [{ notes: [{ midi, t, dur, vel }] }]; cfg: keys.json; opt.speed 1 = as written, opt.max: seconds to keep, opt.set: HANDS
// -> { notes for Player.load, left: notes left out, fastest: onsets per second of the busiest hand }
export function arrange(tracks, cfg, { speed = 1, max = Infinity, set = HAND } = {}) {
  const key = Object.fromEntries(cfg.keys.map((k) => [k.midi, k])), y = (m) => 1000 * key[m].y, black = (m) => key[m].black;
  const all = tracks.flatMap((k) => k.notes), t0 = Math.min(...all.map((n) => n.t)), total = all.length;
  const cut = tracks.map((k) => ({ notes: k.notes.filter((n) => key[n.midi] && n.t - t0 < max).map((n) => ({ midi: n.midi, t: (n.t - t0) / speed, dur: Math.min(n.dur, max - (n.t - t0)) / speed, vel: n.vel })) }));
  const split = splitHands(cut, y, set), notes = [], left = [], tone = HANDS[set].books ? keyOf(split) : null; let fastest = 0;
  for (const hand of 'RL') {
    const { kept, out } = reduce(split.filter((n) => n.hand === hand), hand, y); left.push(...out);
    fingerHand(kept, hand, y, black, set, tone);
    const on = groupsOf(kept).map((g) => g.t); for (let i = 4; i < on.length; i++) fastest = Math.max(fastest, 4 / (on[i] - on[i - 4]));
    for (const n of kept) notes.push({ hand, midi: n.midi, finger: n.finger, t: n.t, dur: n.dur, v: hammerSpeed(Math.max(SOFTEST, Math.min(1, n.vel))) });
  }
  return { notes: notes.sort((a, b) => a.t - b.t), left, fastest, total, cutOff: total - split.length };
}
