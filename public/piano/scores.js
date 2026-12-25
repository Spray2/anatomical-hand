// Scores: [beat, length in beats, MIDI note, finger (1 thumb .. 5 little), loudness 0..1]. Fingering written by hand.
const seq = (start, step, len, notes, vel = 0.5) => notes.flatMap((n, i) => (n ? [[start + i * step, len, n[0], n[1], n[2] ?? vel]] : []));

// Beethoven, Ninth Symphony, "Ode to Joy" theme (public domain), in C; simple left hand written here
const E = [64, 3], F = [65, 4], G = [67, 5], D = [62, 2], C = [60, 1];
const line = (b, end) => [...seq(b, 1, 0.9, [E, E, F, G, G, F, E, D, C, C, D, E]),
  [b + 12, 1.4, end[0][0], end[0][1], 0.55], [b + 13.5, 0.4, end[1][0], end[1][1], 0.4], [b + 14, 1.8, end[1][0], end[1][1], 0.5]];
const lh = (b) => [
  ...[[0, 'C'], [2, 'G'], [4, 'C'], [6, 'G'], [8, 'C'], [10, 'G'], [12, 'C'], [14, 'G']].flatMap(([o, c]) =>
    (c === 'C' ? [[48, 5], [52, 3], [55, 1]] : [[47, 5], [50, 3], [55, 1]]).map(([n, f]) => [b + o, 1.7, n, f, 0.35]))];
export const SCORES = {
  ode: { title: 'Beethoven, Inno alla gioia (due mani)', bpm: 100,
    R: [...line(0, [E, D]), ...line(16, [D, C])], L: [...lh(0), ...lh(16).slice(0, -3), ...[[48, 5], [52, 3], [55, 1]].map(([n, f]) => [30, 1.8, n, f, 0.35])] },
  // Beethoven, "Fur Elise" WoO 59, opening (public domain): black keys, soft, hands alternating
  elise: { title: 'Beethoven, Per Elisa (inizio)', bpm: 60,
    R: [...seq(0, 0.25, 0.22, [[76, 5], [75, 4], [76, 5], [75, 4], [76, 5], [71, 2], [74, 4], [72, 3], [69, 1]], 0.35),
        ...seq(2.75, 0.25, 0.22, [[60, 1], [64, 2], [69, 4], [71, 5]], 0.35),
        ...seq(4.25, 0.25, 0.22, [[64, 1], [68, 2], [71, 4], [72, 5]], 0.35)],
    L: [...seq(2, 0.25, 0.22, [[45, 5], [52, 2], [57, 1]], 0.3), ...seq(3.5, 0.25, 0.22, [[40, 5], [52, 2], [56, 1]], 0.3),
        ...seq(5, 0.25, 0.22, [[45, 5], [52, 2], [57, 1]], 0.3)] },
};
// Pieces without fingering: [beat, length, MIDI note(s)] per hand; arrange.js chooses the fingers, as for a MIDI file.
const tune = (vel, ...bars) => bars.flatMap(([start, ...ns]) => { let b = start; return ns.flatMap(([len, ...m]) => { const at = b; b += len; return m.map((midi) => ({ midi, b: at, len: 0.92 * len, vel })); }); });
const q = (...m) => m.map((x) => [1, x]), e = (...m) => m.map((x) => [0.5, x]);
const prelude = [[60, 64, 67, 72, 76], [60, 62, 69, 74, 77], [59, 62, 67, 74, 77], [60, 64, 67, 72, 76]];
export const PLAIN = {
  // Christian Petzold, Minuet in G from the Notebook for Anna Magdalena Bach (1725, public domain), first part
  minuet: { title: 'Petzold, Minuetto in sol (prima parte)', bpm: 100, per: 3, tracks: [
    tune(0.5, [0, [1, 74], ...e(67, 69, 71, 72)], [3, ...q(74, 67, 67)], [6, [1, 76], ...e(72, 74, 76, 78)], [9, ...q(79, 67, 67)],
      [12, [1, 72], ...e(74, 72, 71, 69)], [15, [1, 71], ...e(72, 71, 69, 67)], [18, [1, 66], ...e(67, 69, 71, 67)], [21, [3, 69]],
      [24, [1, 74], ...e(67, 69, 71, 72)], [27, ...q(74, 67, 67)], [30, [1, 76], ...e(72, 74, 76, 78)], [33, ...q(79, 67, 67)],
      [36, [1, 72], ...e(74, 72, 71, 69)], [39, [1, 71], ...e(72, 71, 69, 67)], [42, [1, 69], ...e(71, 69, 67, 66)], [45, [3, 67]]),
    tune(0.4, [0, [2, 55, 59, 62], [1, 57]], [3, [3, 59]], [6, [3, 60]], [9, [3, 59]], [12, [3, 57]], [15, [3, 55]], [18, ...q(62, 59, 55)], [21, [1, 62], ...e(50, 60, 59, 57)],
      [24, [2, 59], [1, 57]], [27, ...q(55, 59, 55)], [30, [3, 60]], [33, [1, 59], ...e(60, 59, 57, 55)], [36, [2, 57], [1, 54]], [39, [2, 55], [1, 59]], [42, ...q(60, 62, 50)], [45, [2, 55], [1, 43]])] },
  // J. S. Bach, Prelude in C, BWV 846 (public domain), first four bars and the closing chord written here
  prelude: { title: 'Bach, Preludio in do (inizio)', bpm: 60, per: 4, tracks: [
    tune(0.42, ...prelude.flatMap((c, i) => [0, 2].map((h) => [4 * i + h + 0.5, ...[2, 3, 4, 2, 3, 4].map((j) => [0.25, c[j]])])), [16, [2, 72]]),
    [...prelude.flatMap((c, i) => [0, 2].flatMap((h) => [{ midi: c[0], b: 4 * i + h, len: 1.8, vel: 0.4 }, { midi: c[1], b: 4 * i + h + 0.25, len: 1.6, vel: 0.4 }])), { midi: 48, b: 16, len: 2, vel: 0.4 }]] },
};
// the same shape as parseMidi(): seconds and loudness 0..1
export const plainTracks = ({ bpm, tracks }) => tracks.map((k) => ({ notes: k.map((n) => ({ midi: n.midi, t: n.b * 60 / bpm, dur: n.len * 60 / bpm, vel: n.vel })) }));
// test exercise: five-finger scale up and down, both hands in contrary motion, at a given rate
export function fiveFinger(rate, reps = 3, vel = 0.45) {
  const up = [1, 2, 3, 4, 5, 4, 3, 2], r = [60, 62, 64, 65, 67], l = [55, 53, 52, 50, 48], R = [], L = [];
  for (let i = 0; i < reps * 8 + 1; i++) { const f = up[i % 8]; R.push([i, 0.85, r[f - 1], f, vel]); L.push([i, 0.85, l[f - 1], f, vel]); }
  return { title: `Cinque dita, ${rate} note/s`, bpm: 60 * rate, R, L };
}
export function dynamics(levels) {                               // the same note, one loudness after the other
  return { title: 'Dinamica', bpm: 60, R: levels.flatMap((v, i) => [[2 * i, 1, 64, 3, v]]), L: levels.flatMap((v, i) => [[2 * i + 1, 1, 52, 3, v]]) };
}
// loudness 0..1 -> hammer speed at the string (m/s): 0.4-4 m/s, the range of Goebl, Bresin & Fujinaga 2014
export const hammerSpeed = (vel) => 0.4 * Math.pow(10, vel);
export function toNotes(score) {
  const s = 60 / score.bpm, out = [];
  for (const hand of 'RL') for (const [b, len, midi, finger, vel] of score[hand])
    out.push({ hand, midi, finger, t: b * s, dur: len * s, v: hammerSpeed(vel) });
  return out.sort((a, b) => a.t - b.t);
}
