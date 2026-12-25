// The exercise book of the piano course: technique built from the elements of harmony (major and minor keys, scale degrees,
// triads and their inversions, cadences, bars). Everything is made up here from a seed, so there are as many as needed.
// exercise(seed) -> { title, tracks } in the shape of parseMidi(): right hand, left hand; seconds and loudness 0..1.
const NAMES = ['do', 're♭', 're', 'mi♭', 'mi', 'fa', 'sol♭', 'sol', 'la♭', 'la', 'si♭', 'si'];
const MAJOR = [0, 2, 4, 5, 7, 9, 11], MINOR = [0, 2, 3, 5, 7, 8, 11];                      // harmonic minor: raised seventh
export const KINDS = ['cinque dita', 'scala', 'accordi spezzati', 'cadenza', 'terze', 'note ribattute', 'salti', 'trilli', 'melodia accompagnata', 'melodia accompagnata'];

export function exercise(seed, kind = null) {
  let s = (Math.imul(seed + 1, 2654435761) >>> 0) % 2147483646 + 1; const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647; for (let i = 0; i < 5; i++) rnd();
  const int = (n) => Math.floor(rnd() * n), one = (...a) => a[int(a.length)];
  const K = kind ?? KINDS[int(KINDS.length)], tonic = int(12), minor = rnd() < 0.4, mode = minor ? MINOR : MAJOR;
  // degree 0 = tonic near middle C (right hand) or an octave and a half below (left hand)
  const note = (d, base) => base + mode[((d % 7) + 7) % 7] + 12 * Math.floor(d / 7);
  const R0 = 60 + tonic - (tonic > 6 ? 12 : 0) + one(0, 0, 12), L0 = 48 + tonic - (tonic > 6 ? 12 : 0) - one(0, 0, 12);
  const rate = 1.8 + 4 * rnd() ** 1.3, step = 1 / rate, len = 7, vel = 0.32 + 0.4 * rnd(), swell = rnd() < 0.5 ? 0.12 : 0, legato = one(0.6, 0.85, 0.95), n = Math.floor(len / step);
  const R = [], L = [];
  const put = (to, i, ms, hold = 1, v = 0) => { for (const midi of [ms].flat()) if (midi >= 28 && midi <= 100) to.push({ midi, t: i * step, dur: Math.max(0.06, hold * step * legato), vel: Math.max(0.3, Math.min(0.9, vel + v + swell * Math.sin(2 * Math.PI * i / 8) + 0.03 * (rnd() - 0.5))) }); };
  const who = one('R', 'L', 'both', 'both', 'contrary'), hands = (f) => { if (who !== 'L') f(R, R0, 1); if (who !== 'R') f(L, L0, who === 'contrary' ? -1 : 1); };
  const triad = (d, inv) => [0, 2, 4].map((x, i) => d + x + (i < inv ? 7 : 0)).sort((a, b) => a - b);
  const PROG = one([0, 3, 4, 0], [0, 5, 3, 4], [0, 4, 5, 3], [0, 1, 4, 0], [0, 3, 0, 4]), near = [[0, 0], [3, 2], [4, 1], [5, 2], [1, 0]], inv = (d) => near.find((x) => x[0] === d)[1];
  const chord = (d) => triad(d, inv(d)).map((x) => (d >= 3 ? x - 7 : x));                    // inversions that keep the hand where it is
  if (K === 'cinque dita') {
    const cell = one([0, 1, 2, 3, 4, 3, 2, 1], [0, 2, 1, 3, 2, 4, 3, 1], [0, 2, 4, 3, 2, 1, 3, 2], [4, 2, 3, 1, 2, 0, 1, 3], [0, 4, 1, 3, 2, 4, 1, 3]), climb = one(0, 1, 1);
    hands((to, base, dir) => { for (let i = 0; i < n; i++) put(to, i, note(dir * (cell[i % 8] + climb * Math.floor(i / 8)) + (dir < 0 ? 4 : 0), base)); });
  } else if (K === 'scala') {
    const top = one(7, 7, 14); hands((to, base, dir) => { for (let i = 0; i < n; i++) { const p = i % (2 * top); put(to, i, note(dir * (p <= top ? p : 2 * top - p), base)); } });
  } else if (K === 'accordi spezzati') {
    const cell = one([0, 1, 2, 1], [0, 2, 1, 2], [2, 1, 0, 1], [0, 1, 2, 0]); hands((to, base) => { for (let i = 0; i < n; i++) put(to, i, note(chord(PROG[Math.floor(i / 8) % 4])[cell[i % 4]], base)); });
  } else if (K === 'cadenza') {
    hands((to, base) => { for (let i = 0; 2 * i < n; i++) put(to, 2 * i, chord(PROG[Math.floor(i / 2) % 4]).map((d) => note(d, base)), 1.8); });
  } else if (K === 'terze') {
    hands((to, base, dir) => { for (let i = 0; 2 * i < n; i++) { const p = i % 10, d = dir * (p <= 5 ? p : 10 - p); put(to, 2 * i, [note(d, base), note(d + 2, base)], 1.7); } });
  } else if (K === 'note ribattute') {
    const each = one(2, 3, 4); hands((to, base, dir) => { for (let i = 0; i < n; i++) { const p = Math.floor(i / each) % 8; put(to, i, note(dir * (p <= 4 ? p : 8 - p), base), 0.7); } });
  } else if (K === 'salti') {
    const far = one(5, 7, 9); hands((to, base) => { for (let i = 0; 2 * i < n; i++) put(to, 2 * i, note(i % 2 ? far + (Math.floor(i / 2) % 3) : Math.floor(i / 4) % 3, base), 1.4); });
  } else if (K === 'trilli') {
    const d = int(5), w = one(1, 1, 2); hands((to, base) => { for (let i = 0; i < n; i++) put(to, i, note(d + (i % 2 ? w : 0) + Math.floor(i / 12), base)); });
  } else {                                                           // a tune over chords, as in the pieces: strong beats on notes of the chord
    const beats = one(3, 4), sub = 2, bar = beats * sub, style = one('basso', 'accordi', 'spezzati', 'Alberti'); let d = one(0, 2, 4) + 0;
    for (let i = 0; i < n;) {
      const c = triad(PROG[Math.floor(i / bar) % 4], 0), strong = i % sub === 0, h = strong ? one(1, 1, 2, 2, 2, 4) : 1;
      if (strong) { const best = [-7, 0, 7].flatMap((o) => c.map((x) => x + o)).filter((x) => x > -3 && x < 12).sort((a, b) => Math.abs(a - d) - Math.abs(b - d)); d = best[rnd() < 0.7 ? 0 : 1]; } else d += one(-1, 1, 1, -1, 2, -2);
      d = Math.max(-2, Math.min(11, d)); put(R, i, note(d, R0), h, i % bar === 0 ? 0.06 : 0.02); i += h;
    }
    for (let b = 0; b * bar < n; b++) {
      const c = chord(PROG[b % 4]).map((x) => note(x, L0)), at = b * bar;
      if (style === 'basso') put(L, at, c[0], bar, -0.05); else if (style === 'accordi') { put(L, at, c, bar * 0.9, -0.08); }
      else for (let i = 0; i < bar && at + i < n; i++) put(L, at + i, c[style === 'Alberti' ? [0, 2, 1, 2][i % 4] : [0, 1, 2, 1][i % 4]], 1, -0.08);
    }
  }
  return { title: `${K}, ${NAMES[tonic]} ${minor ? 'minore' : 'maggiore'}, ${rate.toFixed(1)} al secondo`, kind: K, tracks: [R, L].filter((k) => k.length).map((notes) => ({ notes })) };
}
