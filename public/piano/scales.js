// The fingers of the method books for scales and broken chords. Scales: 1 2 3, thumb under, 1 2 3 4, thumb under. A scale is known by where its two thumbs go;
// the other fingers count up from the thumb (right hand, going up) or down to it (left hand). Runs of a melody that follow a scale get
// these fingers whatever they cost, because hands and pupils have learnt them.
// Thumbs, by degree of the scale: Chang, Fundamentals of Piano Practice, table 1.III.5.a (major keys), and the list of the piano classes
// of the University of Evansville (faculty.evansville.edu/gu2/Scales.htm; major and minor). On the major keys the two agree.
import { findKey } from './interpret.js?v=1';

const THUMB = {                                                     // [tonic as pitch class]: [right hand, left hand]
  major: { 0: [[1, 4], [1, 5]], 2: [[1, 4], [1, 5]], 4: [[1, 4], [1, 5]], 7: [[1, 4], [1, 5]], 9: [[1, 4], [1, 5]], 11: [[1, 4], [1, 4]], 5: [[1, 5], [1, 5]],
    10: [[2, 5], [3, 7]], 3: [[2, 6], [3, 7]], 8: [[3, 6], [3, 7]], 1: [[3, 7], [3, 7]], 6: [[4, 7], [4, 7]] },
  minor: { 0: [[1, 4], [1, 5]], 2: [[1, 4], [1, 5]], 4: [[1, 4], [1, 5]], 7: [[1, 4], [1, 5]], 9: [[1, 4], [1, 5]], 11: [[1, 4], [1, 4]], 5: [[1, 5], [1, 5]],
    10: [[2, 5], [2, 5]], 3: [[2, 6], [2, 6]], 1: [[3, 6], [3, 7]], 6: [[3, 6], [4, 7]], 8: [[3, 6], [3, 7]] } };
const FORMS = [['major', [0, 2, 4, 5, 7, 9, 11]], ['minor', [0, 2, 3, 5, 7, 8, 11]], ['minor', [0, 2, 3, 5, 7, 8, 10]], ['minor', [0, 2, 3, 5, 7, 9, 11]]];   // minor: harmonic, natural, melodic
const MIN = 6;                                                      // notes in one direction: fewer lie under five fingers without moving
const GAP = 1.2;                                                    // s between two notes of a run, at most: ESTIMATE

// finger of a degree (1..7) for hand 'R' | 'L'
export function finger(mode, tonic, degree, hand) {
  const th = THUMB[mode][tonic][hand === 'R' ? 0 : 1], away = (t) => (hand === 'R' ? degree - t + 7 : t - degree + 7) % 7; return 1 + Math.min(...th.map(away));
}
const degreeOf = (midi, tonic, steps) => steps.indexOf((((midi - tonic) % 12) + 12) % 12) + 1;

// the fingers of one run of consecutive notes going one way; key: { tonic, minor } of the piece, if known
export function runFingers(midis, hand, key = null) {
  const up = midis[1] > midis[0], n = midis.length, first = midis[0] % 12, last = midis.at(-1) % 12;
  if (midis.every((m, i) => !i || Math.abs(m - midis[i - 1]) === 1)) {                      // chromatic: 3 on black, 1 on white, 2 on the second of two whites
    const two = hand === 'R' ? [0, 5] : [4, 11]; const inner = (hand === 'R') === up ? 0 : n - 1;
    return midis.map((m, i) => ([1, 3, 6, 8, 10].includes(m % 12) ? 3 : two.includes(m % 12) && i !== inner ? 2 : 1));
  }
  let best = null;
  FORMS.forEach(([mode, steps], form) => { for (let tonic = 0; tonic < 12; tonic++) {
    const d = midis.map((m) => degreeOf(m, tonic, steps)); if (d.some((x, i) => !x || (i && (d[i - 1] - 1 + (up ? 1 : 6)) % 7 !== x - 1))) continue;
    // whose scale is it? the one that starts or ends on its tonic, then the key of the piece, then the plainest
    const score = 3 * (first === tonic) + 3 * (last === tonic) + (key && key.tonic === tonic && key.minor === (mode === 'minor') ? 4 : 0) - 0.1 * form;
    if (!best || score > best.score) best = { score, d, mode, tonic };
  } });
  if (!best) return null;
  const f = best.d.map((x) => finger(best.mode, best.tonic, x, hand)), out = hand === 'R' ? (up ? n - 1 : 0) : (up ? 0 : n - 1), next = out ? out - 1 : 1;
  if (f[out] === 1 && f[next] < 5) f[out] = f[next] + 1;           // the outermost note: no thumb under for one note, the next finger takes it (5 in C)
  return f;
}

// Broken chords over more than an octave, from the root up or down to it: fingers of root, third and fifth (same Evansville list).
// The outermost note takes 5 instead of the thumb.
const ARP = { usual: ['123', '142'], black: ['412', '214'], bflat: ['412', '421'], bflatm: ['231', '421'] };
const chordOf = (root, minor) => (root === 10 ? (minor ? 'bflatm' : 'bflat') : (minor ? [1, 6, 8] : [1, 3, 8]).includes(root) ? 'black' : 'usual');
export function chordFingers(midis, hand) {
  const n = midis.length, up = midis[1] > midis[0], low = Math.min(midis[0], midis[n - 1]), out = hand === 'R' ? (up ? n - 1 : 0) : (up ? 0 : n - 1);
  for (const [minor, tones] of [[false, [0, 4, 7]], [true, [0, 3, 7]]]) {
    const seq = midis.map((_, i) => { const k = up ? i : n - 1 - i; return low + 12 * Math.floor(k / 3) + tones[k % 3]; }); if (seq.some((m, i) => m !== midis[i])) continue;
    const set = ARP[chordOf(low % 12, minor)][hand === 'R' ? 0 : 1], f = midis.map((m) => Number(set[tones.indexOf((m - low) % 12)]));
    if (f[out] === 1 && (midis[out] - low) % 12 === 0) f[out] = 5;
    return f;
  }
  return null;
}

// notes of one hand, in order -> Map(note -> finger) for the runs found among them
export function scaleRuns(notes, hand, key = null) {
  const wish = new Map(), alone = (i) => (!i || notes[i].t - notes[i - 1].t > 0.03) && (i + 1 >= notes.length || notes[i + 1].t - notes[i].t > 0.03);
  for (let i = 0; i + 1 < notes.length;) {
    const dir = Math.sign(notes[i + 1].midi - notes[i].midi); let j = i;
    while (j + 1 < notes.length && alone(j) && alone(j + 1) && notes[j + 1].t - notes[j].t < GAP && dir && Math.sign(notes[j + 1].midi - notes[j].midi) === dir && Math.abs(notes[j + 1].midi - notes[j].midi) <= 3) j++;
    // the longest part of this stretch that is a scale
    let a = i; while (j - a + 1 >= MIN) {
      let b = j, f = null; while (b - a + 1 >= MIN && !(f = runFingers(notes.slice(a, b + 1).map((n) => n.midi), hand, key))) b--;
      if (f) { f.forEach((x, k) => { if (!wish.has(notes[a + k])) wish.set(notes[a + k], x); }); a = b; } else a++;
    }
    i = Math.max(j, i + 1);
  }
  for (let i = 0; i + 1 < notes.length;) {
    const dir = Math.sign(notes[i + 1].midi - notes[i].midi); let j = i;
    while (j + 1 < notes.length && alone(j) && alone(j + 1) && notes[j + 1].t - notes[j].t < GAP && dir && Math.sign(notes[j + 1].midi - notes[j].midi) === dir && [3, 4, 5].includes(Math.abs(notes[j + 1].midi - notes[j].midi))) j++;
    if (j - i + 1 >= 5) { const f = chordFingers(notes.slice(i, j + 1).map((n) => n.midi), hand); if (f) f.forEach((x, k) => { if (!wish.has(notes[i + k])) wish.set(notes[i + k], x); }); }
    i = Math.max(j, i + 1);
  }
  return wish;
}
export const keyOf = (notes) => (notes.length ? findKey(notes) : null);
