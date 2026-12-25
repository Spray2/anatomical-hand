// From plain notes (a MIDI file) to a part these hands can play: which hand, which finger, and what has to be left out.
// Both choices are beam searches over the onsets of the piece. The costs are ESTIMATES in arbitrary units, built on what this
// model can do rather than on a teacher's rules: fingers reach as far as HANDS in player.js says (measured), the arm carries the
// hand between positions (no thumb-under), a released finger needs about 0.15-0.24 s before it plays again.
import { HANDS, HAND } from './player.js?v=7';
import { hammerSpeed } from './scores.js?v=4';

const WHITE = 23.5, BEAM = 80, TOGETHER = 0.03;                    // mm per white key; onsets closer than this are one chord
const TRAVEL = { base: 0.08, perMetre: 0.8 };                       // s, the arm's time for a move, as in player.load (move, dist)
export const SOFTEST = 0.3;                                         // loudness 0..1: below it (0.8 m/s) the stroke is unreliable, see NOTES.md

const groupsOf = (notes) => { const out = []; for (const n of notes) { const g = out.at(-1); if (g && n.t - g.t < TOGETHER) g.notes.push(n); else out.push({ t: n.t, notes: [n] }); } return out; };

// widest chord in mm, thumb to little finger: a sixth (B2-D3-G3 in the Ode, 118 mm) is played right in the tests; a seventh and an octave do not fit
const SPAN = 119, MOST = 4;             // MOST: notes at once in one hand

// ---------------------------------------------------------------- hands
export function splitHands(tracks, y) {
  const full = tracks.filter((k) => k.notes.length), mean = (k) => k.notes.reduce((a, n) => a + n.midi, 0) / k.notes.length;
  if (full.length === 2) {                                         // the usual piano file: one track per hand
    const [a, b] = full, [r, l] = mean(a) >= mean(b) ? [a, b] : [b, a];
    return [...r.notes.map((n) => ({ ...n, hand: 'R' })), ...l.notes.map((n) => ({ ...n, hand: 'L' }))].sort((p, q) => p.t - q.t || p.midi - q.midi);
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
        cost += 10 * d + 40 * Math.max(0, TRAVEL.base + TRAVEL.perMetre * d - (g.t - was.t)) * (d > 0.004) + 0.3 * Math.max(0, hi - lo - SPAN) + 3 * Math.max(0, part.length - MOST);
        to[h] = { p, t: g.t };
      }
      cost += 0.05 * Math.max(0, 100 - (to.R.p - to.L.p)) + 0.002 * (Math.abs(to.R.p + y(72)) + Math.abs(to.L.p + y(48)));   // hands apart, each on its side
      next.push({ cost, ...to, cut: { k, prev: s.cut } });
    }
    beam = next.sort((a, b) => a.cost - b.cost).slice(0, BEAM);
  }
  let c = beam[0].cut; for (let i = groups.length - 1; i >= 0; i--, c = c.prev) groups[i].notes.forEach((n, j) => (n.hand = j < c.k ? 'L' : 'R'));
  return notes;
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
export function fingerHand(notes, hand, y, black, set = HAND) {
  if (!notes.length) return notes; const { nat: NAT, reach } = HANDS[set];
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

// ---------------------------------------------------------------- all together
// tracks: [{ notes: [{ midi, t, dur, vel }] }]; cfg: keys.json; opt.speed 1 = as written, opt.max: seconds to keep, opt.set: HANDS
// -> { notes for Player.load, left: notes left out, fastest: onsets per second of the busiest hand }
export function arrange(tracks, cfg, { speed = 1, max = Infinity, set = HAND } = {}) {
  const key = Object.fromEntries(cfg.keys.map((k) => [k.midi, k])), y = (m) => 1000 * key[m].y, black = (m) => key[m].black;
  const all = tracks.flatMap((k) => k.notes), t0 = Math.min(...all.map((n) => n.t)), total = all.length;
  const cut = tracks.map((k) => ({ notes: k.notes.filter((n) => key[n.midi] && n.t - t0 < max).map((n) => ({ midi: n.midi, t: (n.t - t0) / speed, dur: Math.min(n.dur, max - (n.t - t0)) / speed, vel: n.vel })) }));
  const split = splitHands(cut, y), notes = [], left = []; let fastest = 0;
  for (const hand of 'RL') {
    const { kept, out } = reduce(split.filter((n) => n.hand === hand), hand, y); left.push(...out);
    fingerHand(kept, hand, y, black, set);
    const on = groupsOf(kept).map((g) => g.t); for (let i = 4; i < on.length; i++) fastest = Math.max(fastest, 4 / (on[i] - on[i - 4]));
    for (const n of kept) notes.push({ hand, midi: n.midi, finger: n.finger, t: n.t, dur: n.dur, v: hammerSpeed(Math.max(SOFTEST, Math.min(1, n.vel))) });
  }
  return { notes: notes.sort((a, b) => a.t - b.t), left, fastest, total, cutOff: total - split.length };
}
