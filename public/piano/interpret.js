// Music theory put to use: a score that says only which notes and when (all equally loud, as many MIDI files are) is read as a
// musician would: key, bars, phrases, which voice is the tune. Then loudness and tempo are shaped by simple rules.
// The rules are of the kind described by Friberg, Bresin & Sundberg 2006 (KTH rule system: phrase arch, high-loud, metrical accent,
// melodic charge, final ritard); their SIZES here are ESTIMATES of ours, small on purpose. The tune is louder than the rest by the
// ratio measured by Goebl 2001 (JASA 110): hammer at 1.28 m/s for an emphasised top voice, 1.01 m/s otherwise.
const TUNE = Math.log10(1.28 / 1.01);                                // in the loudness units of scores.js: hammer speed = 0.4 * 10^vel
const ARCH = 0.14, BEAT = [0.06, 0, 0.025], HIGH = 0.05 / 12, STRANGE = 0.03;   // rise in mid-phrase; bar, other beats, half bar; per semitone; note out of the key
const SLOW = 0.04, RITARD = 0.62, BASE = 0.42;                      // slower at the ends of a phrase; final tempo ratio; loudness to start from

// key: correlation of the time spent on each note with the profiles of Krumhansl & Kessler 1982, less the share of time spent on notes
// outside the key (ours: right on 232 of 300 exercises, 215 with the profiles alone). It is `sure` only if adding CLOSING (ESTIMATE) to
// the keys whose tonic is the last bass note, where most pieces end, does not change the answer: 81 right of 92 said (88 of 102 without).
// The Ode in C rests on G much of the time and reads as G, so its key is left unsaid.
const CLOSING = 0.15;
const MAJ = [6.35, 2.23, 3.48, 2.33, 4.38, 4.09, 2.52, 5.19, 2.39, 3.66, 2.29, 2.88], MIN = [6.33, 2.68, 3.52, 5.38, 2.60, 3.53, 2.54, 4.75, 3.98, 2.69, 3.34, 3.17];
const NAMES = ['do', 're♭', 're', 'mi♭', 'mi', 'fa', 'fa♯', 'sol', 'la♭', 'la', 'si♭', 'si'];
const scaleOf = (tonic, minor) => new Set((minor ? [0, 2, 3, 5, 7, 8, 10, 11] : [0, 2, 4, 5, 7, 9, 11]).map((d) => (d + tonic) % 12));
export function findKey(notes) {
  const h = new Array(12).fill(0); for (const n of notes) h[n.midi % 12] += Math.min(n.dur, 1);
  const end = Math.max(...notes.map((n) => n.t)), bass = notes.filter((n) => n.t > end - 0.05).reduce((a, n) => Math.min(a, n.midi), 127) % 12;
  const corr = (p, k) => { const x = h.map((_, i) => h[(i + k) % 12]), mx = x.reduce((a, b) => a + b) / 12, mp = p.reduce((a, b) => a + b) / 12; let a = 0, b = 0, c = 0; for (let i = 0; i < 12; i++) { a += (x[i] - mx) * (p[i] - mp); b += (x[i] - mx) ** 2; c += (p[i] - mp) ** 2; } return a / Math.sqrt(b * c || 1); };
  const all = []; for (let k = 0; k < 12; k++) for (const minor of [false, true]) { const own = scaleOf(k, minor), r = corr(minor ? MIN : MAJ, k) - h.reduce((a, x, i) => a + (own.has(i) ? 0 : x), 0) / h.reduce((a, x) => a + x, 0); all.push({ tonic: k, minor, r }); }
  all.sort((a, b) => b.r - a.r); const best = all[0], ends = all.every((x) => x.tonic !== bass || best.tonic === bass || x.r + CLOSING < best.r);
  const scale = scaleOf(best.tonic, best.minor);
  return { ...best, scale, sure: notes.length >= 40 && best.r - all[1].r > 0.03 && ends, name: `${NAMES[best.tonic]} ${best.minor ? 'minore' : 'maggiore'}` };
}

export const isFlat = (tracks) => { const v = tracks.flatMap((k) => k.notes.map((n) => n.vel)), m = v.reduce((a, b) => a + b, 0) / v.length; return tracks.every((k) => { const mk = k.notes.reduce((a, n) => a + n.vel, 0) / k.notes.length; return Math.sqrt(k.notes.reduce((a, n) => a + (n.vel - mk) ** 2, 0) / k.notes.length) < 0.02; }) && Number.isFinite(m); };

// tracks as in parseMidi(); beats: [{ t, i }] every beat of the piece in seconds, i = its place in the bar, per = beats in a bar
export function interpret(tracks, { beats, per }) {
  const all = tracks.flatMap((k) => k.notes), key = findKey(all), end = Math.max(...all.map((n) => n.t + n.dur)), bars = beats.filter((b) => b.i === 0).map((b) => b.t);
  // phrases: four bars (the commonest length); a short remainder joins the last one
  const starts = bars.filter((_, i) => i % 4 === 0 && (i === 0 || bars.length - i >= 2)); if (!starts.length || starts[0] > 0.01) starts.unshift(0); starts.push(Math.max(end, (starts.at(-1) ?? 0) + 0.1));
  const where = (t) => { let i = starts.length - 2; while (i > 0 && starts[i] > t + 0.01) i--; return Math.max(0, Math.min(1, (t - starts[i]) / (starts[i + 1] - starts[i]))); };
  const arch = (t) => 1 - (2 * where(t) - 1.1) ** 2 / 1.21;           // 0 at the ends, 1 a little past the middle
  // tempo: gently slower at the edges of a phrase, then the final ritard over the last bar: tempo falls as the square root of the time left
  const barLen = bars.length > 1 ? bars.at(-1) - bars.at(-2) : 2, last = Math.max(...all.map((n) => n.t)), r0 = last - Math.min(barLen, 2.5);
  const pace = (t) => { let p = 1 - SLOW * (1 - arch(t)); if (t > r0) { const u = Math.min(1, (t - r0) / Math.max(0.1, last - r0)); p *= Math.sqrt(1 + (RITARD ** 2 - 1) * u); } return p; };
  const step = 0.01, clock = [0]; for (let t = 0; t < end + step; t += step) clock.push(clock.at(-1) + step / pace(t));
  const warp = (t) => { const u = Math.max(0, t / step), i = Math.min(clock.length - 2, Math.floor(u)); return clock[i] + (u - i) * (clock[i + 1] - clock[i]); };
  // the tune: the highest note sounding when a note starts
  const byTime = [...all].sort((a, b) => a.t - b.t), top = (n) => !byTime.some((m) => m.midi > n.midi && m.t < n.t + 0.03 && m.t + m.dur > n.t + 0.03), mean = all.reduce((a, n) => a + n.midi, 0) / all.length;
  const accent = (t) => { const b = beats.find((x) => Math.abs(x.t - t) < 0.03); return !b ? 0 : b.i === 0 ? BEAT[0] : per === 4 && b.i === 2 ? BEAT[2] : BEAT[1]; };
  const out = tracks.map((k) => ({ ...k, notes: k.notes.map((n) => {
    const tune = top(n), vel = BASE + (tune ? TUNE : 0) + ARCH * (arch(n.t) - 0.5) + accent(n.t) + (tune ? HIGH * Math.max(-12, Math.min(12, n.midi - mean - 6)) : 0) + (key.scale.has(n.midi % 12) ? 0 : STRANGE), t = warp(n.t);
    return { ...n, t, dur: warp(n.t + n.dur) - t, vel: Math.max(0.3, Math.min(0.95, vel)) };
  }) }));
  return { tracks: out, key, phrases: starts.length - 1 };
}
