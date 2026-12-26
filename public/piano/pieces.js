// From a piece (built in, or a MIDI file) to the notes the hands will play. Used by the page and by tests/piano_study.mjs.
import { SCORES, PLAIN, toNotes, plainTracks, fiveFinger } from './scores.js?v=4';
import { arrange } from './arrange.js?v=6';
import { HAND } from './player.js?v=10';
import { interpret, isFlat, findKey } from './interpret.js?v=1';

const beatsOf = ({ bpm, per, tracks }) => { const n = Math.ceil(Math.max(...tracks.flat().map((x) => x.b + x.len))); return Array.from({ length: n }, (_, i) => ({ t: i * 60 / bpm, i: i % per })); };
export const BUILTIN = {
  ...Object.fromEntries(Object.entries(SCORES).map(([k, s]) => [k, { title: s.title, notes: toNotes(s) }])),
  ...Object.fromEntries(Object.entries(PLAIN).map(([k, s]) => [k, { title: s.title, tracks: plainTracks(s), beats: beatsOf(s), per: s.per, metre: `${s.per}/4` }])),
  five: { title: 'Esercizio, cinque dita', notes: toNotes(fiveFinger(5)) },
};
// corrections belong to exactly these notes
export const hash = (notes) => { let h = 5381; for (const c of JSON.stringify(notes.map((n) => [n.hand, n.midi, n.finger, Math.round(n.t * 1e4), Math.round(n.dur * 1e4), Math.round(n.v * 1e3)]))) h = (h * 33 + c.charCodeAt(0)) | 0; return (h >>> 0).toString(36); };

// hand: the measures of the hand (HANDS in player.js); studies made with the first ones stay valid and are played with them
const name = (notes, hand) => hash(notes) + (hand > 1 ? `-${hand}` : '');

// a file with loudness of its own is played as it is; one that is all equally loud can be given expression
export const canExpress = (p) => !!p.tracks && !!p.beats?.length && isFlat(p.tracks);
const tonality = (notes) => { const k = findKey(notes); return k.sure ? k.name : ''; };                                    // not said when in doubt
export function prepare(p, cfg, { speed = 1, max = Infinity, expression = true, hand = HAND } = {}) {
  let a;
  if (p.tracks) {
    const e = expression && canExpress(p) ? interpret(p.tracks, p) : null;
    a = arrange(e ? e.tracks : p.tracks, cfg, { speed, max, set: hand }); a.key = tonality(p.tracks.flatMap((k) => k.notes)); a.phrases = e?.phrases ?? 0;
  } else { const ns = p.notes.filter((n) => n.t < max); a = { notes: ns.map((n) => ({ ...n, t: n.t / speed, dur: Math.min(n.dur, max - n.t) / speed })), left: [], cutOff: p.notes.length - ns.length, fastest: 0, key: tonality(p.notes), phrases: 0 }; }
  return { ...a, hand, id: name(a.notes, hand) };
}

// ---------------------------------------------------------------- finding a saved study again
// studies: { note hash: { fix, mark, set: { speed, max, expression, hand } } }. A study belongs to exact notes, so a piece owns it when preparing
// the piece with the settings of the study gives the same hash, even if the same file was opened again.
export function studiesOf(p, cfg, studies) {
  return Object.entries(studies).flatMap(([id, s]) => { if (!s.set?.speed) return []; const set = { ...s.set, max: s.set.max || Infinity }, a = prepare(p, cfg, set); return a.id === id ? [{ id, ...s, set, notes: a.notes }] : []; }).sort((a, b) => (b.at ?? 0) - (a.at ?? 0));
}
// studies saved before the settings were kept with them: found by trying the settings the page offers
export function label(ps, cfg, studies) {
  let found = 0; const lost = () => Object.values(studies).some((s) => !s.set);
  for (const max of [20, 45, 0]) for (const p of ps) for (const speed of [100, 90, 80, 70, 60, 50, 40, 30, 110, 120]) {
    if (!lost()) return found; const set = { speed: speed / 100, max, expression: false, hand: 1 }, s = studies[prepare(p, cfg, { ...set, max: max || Infinity }).id]; if (s && !s.set) { s.set = set; found++; }
  }
  return found;
}
// the study of a part used in a longer version at the same speed: same notes, played with the hands and fingers that were studied
export function borrow(a, part) {
  const spot = (n) => `${n.midi}@${Math.round(n.t * 1000)}`, at = new Map(part.notes.map((n, i) => [spot(n), i])), fix = new Map(part.fix), out = [], known = new Set();
  const notes = a.notes.map((n, i) => { const j = at.get(spot(n)); if (j === undefined) return n; known.add(i); if (fix.has(j)) out.push([i, fix.get(j)]); return { ...n, hand: part.notes[j].hand, finger: part.notes[j].finger }; });
  return { ...a, notes, id: name(notes, a.hand), borrowed: out, known };
}
