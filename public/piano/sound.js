// Piano strings: no samples. Each note is a stiff, lossy string described by its vibration modes and hit by a felt hammer.
//   string  u_tt = c^2 u_xx - k^2 u_xxxx - 2 b1 u_t + 2 b2 u_xxt   ->   mode n: wave number K = n pi / L,
//           w^2 = K^2 (c^2 + k^2 K^2) (stiffness stretches the upper partials), decay s = b1 + b2 K^2
//   hammer  mass m thrown at speed v; felt force F = Kh * compression^p (nonlinear: a harder blow is also brighter)
// During the contact (1-4 ms) hammer and modes are integrated together; afterwards the modes ring freely. The sound is the
// force of the string on the bridge, then a simple soundboard (ESTIMATE: high-pass and a short diffuse tail).
// Not modelled: string triplets, sympathetic resonance, pedal, measured soundboard response.
// Runs in Node (offline rendering) and in the page's AudioWorklet (worklet.js).

// Strings C2, C4, C7: table I of Bensa, Bilbao, Kronland-Martinet & Smith 2003 (core.ac.uk 28975049)
const STR = { midi: [36, 60, 96], L: [1.23, 0.63, 0.10], k: [0.58, 1.25, 1.24], b1: [0.25, 1.1, 9.17], b2: [7.5e-5, 2.7e-4, 2.1e-3] };
// Hammers C2, C4, C6: table 1 of Bank et al. 2003 (air.unimi.it bank_jasp03)
const HAM = { midi: [36, 60, 84], K: [4.0e8, 4.5e9, 1.0e12], p: [2.3, 2.5, 3.0], m: [4.9e-3, 2.97e-3, 2.2e-3] };
const TENSION = 700;                    // N per string, ESTIMATE (usual 600-900 N); sets the mass per metre, T / c^2
const STRIKE = 0.12;                    // hammer position along the string, ESTIMATE (about 1/8 in the middle register)
const DAMPER = 14;                      // 1/s added when the damper falls, ESTIMATE; none above F6, as on real pianos
const MAXN = 80;

function lerp(tab, key, midi, log = true) {          // between the measured notes; beyond them, along the last slope
  const x = tab.midi, y = tab[key], i = midi < x[1] ? 0 : 1, u = (midi - x[i]) / (x[i + 1] - x[i]);
  return log ? y[i] * Math.pow(y[i + 1] / y[i], u) : y[i] + (y[i + 1] - y[i]) * u;
}

export class PianoSound {
  constructor(fs = 48000) {
    this.fs = fs; this.notes = new Map();
    this.hp = [0, 0, 0, 0];                                     // soundboard: high-pass memory, then 4 delay lines
    this.lines = [1427, 1777, 2137, 2399].map((n) => ({ b: new Float32Array(Math.round(n * fs / 48000)), i: 0, lp: 0 }));
  }
  string(midi) {
    let S = this.notes.get(midi); if (S) return S;
    const f0 = 440 * Math.pow(2, (midi - 69) / 12), L = lerp(STR, 'L', midi), k = lerp(STR, 'k', midi), b1 = lerp(STR, 'b1', midi), b2 = lerp(STR, 'b2', midi);
    const K1 = Math.PI / L, c = Math.sqrt((2 * Math.PI * f0 / K1) ** 2 - (k * K1) ** 2);      // tuned: first partial = f0
    const mu = TENSION / (c * c), top = Math.min(0.45 * this.fs, 12000), w = [], s = [], K = [];
    for (let n = 1; n <= MAXN; n++) { const Kn = n * K1, wn = Kn * Math.sqrt(c * c + k * k * Kn * Kn); if (wn > 2 * Math.PI * top) break; K.push(Kn); w.push(wn); s.push(b1 + b2 * Kn * Kn); }
    const N = w.length;
    S = { midi, N, w: Float64Array.from(w), s: Float64Array.from(s), phi: Float64Array.from(K, (Kn) => Math.sin(Kn * STRIKE * L)), mass: mu * L / 2,
      out: Float64Array.from(K, (Kn, i) => TENSION * Kn * (i % 2 ? 1 : -1)), q: new Float64Array(N), p: new Float64Array(N), damped: true, quiet: true,
      B: (k * K1 / c) ** 2, hm: lerp(HAM, 'm', midi), hK: lerp(HAM, 'K', midi), hp: lerp(HAM, 'p', midi, false), pan: 0.5 + 0.3 * (midi - 64) / 44 };
    this.coef(S); this.notes.set(midi, S); return S;
  }
  coef(S) {                                                      // exact step of a damped oscillator, one audio sample
    const N = S.N, dt = 1 / this.fs; S.A ??= [0, 1, 2, 3].map(() => new Float64Array(N));
    const extra = S.damped && S.midi < 90 ? DAMPER : 0;
    for (let i = 0; i < N; i++) {
      const s = S.s[i] + extra, wd = Math.sqrt(S.w[i] ** 2 - s * s), e = Math.exp(-s * dt), C = Math.cos(wd * dt), Z = Math.sin(wd * dt) / wd;
      S.A[0][i] = e * (C + s * Z); S.A[1][i] = e * Z; S.A[2][i] = -e * S.w[i] ** 2 * Z; S.A[3][i] = e * (C - s * Z);
    }
  }
  // hammer blow at speed v (m/s): the string may already be moving (repeated notes). Returns contact data
  strike(midi, v) {
    const S = this.string(midi), { N, q, p, w, phi, mass } = S, sub = 8, dt = 1 / (this.fs * sub);
    S.damped = false; S.quiet = false; this.coef(S);
    let y = 0; for (let i = 0; i < N; i++) y += q[i] * phi[i];
    let h = y, vh = v, t = 0, tc = 0, Fmax = 0;
    for (; t < 0.008; t += dt) {
      const c = h - y; if (c <= 0 && t > 5e-5) break;
      const F = c > 0 ? S.hK * Math.pow(c, S.hp) : 0; if (F > Fmax) Fmax = F; tc = t;
      vh -= F / S.hm * dt; h += vh * dt; y = 0;
      const a = F / mass * dt;
      for (let i = 0; i < N; i++) { p[i] += a * phi[i] - w[i] * w[i] * q[i] * dt; q[i] += p[i] * dt; y += q[i] * phi[i]; }
    }
    return { contact: tc, Fmax };
  }
  damp(midi) { const S = this.notes.get(midi); if (S) { S.damped = true; this.coef(S); } }
  // adds n samples to left / right starting at offset
  render(l, r, off, n, gain = 0.0035) {
    const mono = (this.mono?.length >= n ? this.mono : (this.mono = new Float32Array(n))); mono.fill(0, 0, n);
    const L = (this.bl?.length >= n ? this.bl : (this.bl = new Float32Array(n))), R = (this.br?.length >= n ? this.br : (this.br = new Float32Array(n)));
    L.fill(0, 0, n); R.fill(0, 0, n);
    for (const S of this.notes.values()) {
      if (S.quiet) continue;
      mono.fill(0, 0, n); const [a, b, c, d] = S.A;
      for (let i = 0; i < S.N; i++) {
        let q = S.q[i], p = S.p[i]; const A = a[i], B = b[i], C = c[i], D = d[i], o = S.out[i];
        if (Math.abs(q * o) + Math.abs(p / S.w[i] * o) < 1e-5) { S.q[i] = S.p[i] = 0; continue; }
        for (let k = 0; k < n; k++) { const x = A * q + B * p; p = C * q + D * p; q = x; mono[k] += o * q; }
        S.q[i] = q; S.p[i] = p;
      }
      let e = 0; for (let k = 0; k < n; k++) { L[k] += mono[k] * (1 - S.pan); R[k] += mono[k] * S.pan; e += Math.abs(mono[k]); }
      if (e < 1e-6 * n) { S.quiet = true; S.q.fill(0); S.p.fill(0); }
    }
    const hp = this.hp, a = Math.exp(-2 * Math.PI * 70 / this.fs), D = this.lines, lp = 0.45;
    for (let k = 0; k < n; k++) {
      const yl = a * (hp[0] + L[k] - hp[1]); hp[0] = yl; hp[1] = L[k]; const yr = a * (hp[2] + R[k] - hp[3]); hp[2] = yr; hp[3] = R[k];
      const x = 0.5 * (yl + yr), v = D.map((d) => (d.lp += lp * (d.b[d.i] - d.lp))), sum = 0.5 * (v[0] + v[1] + v[2] + v[3]);
      D.forEach((d, i) => { d.b[d.i] = x + 0.80 * (v[i] - sum); if (++d.i === d.b.length) d.i = 0; });
      l[off + k] += gain * (yl + 0.30 * (v[0] - v[2])); r[off + k] += gain * (yr + 0.30 * (v[1] - v[3]));
    }
  }
}
// whole performance from the events of action.js -> [left, right]
export function renderEvents(events, seconds, fs = 48000) {
  const P = new PianoSound(fs), n = Math.round(seconds * fs), l = new Float32Array(n), r = new Float32Array(n), ev = [...events].sort((a, b) => a.t - b.t); let at = 0;
  for (const e of [...ev, { t: seconds }]) {
    const to = Math.min(n, Math.max(at, Math.round(e.t * fs))); if (to > at) P.render(l, r, at, to - at); at = to;
    if (e.type === 'strike') P.strike(e.midi, e.v); else if (e.type === 'damp') P.damp(e.midi);
  }
  return [l, r];
}
