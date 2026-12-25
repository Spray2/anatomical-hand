// What the piano course leaves behind: a small neural network that looks at how a note sits in the score (finger, key, distance
// from the hand, what the hand has just done and does next, loudness) and gives the corrections of that note, the same
// ones that practice finds one by one (Player.fix). So a new piece starts from what the exercises taught.
// Trained by tools/piano_course.mjs; the weights are in course.json.
export const GENES = ['dt', 'kv', 'ax', 'ay', 'arm', 'up', 'cut', 'come'];
export const UNIT = [0.015, 0.25, 0.003, 0.003, 0.006, 0.008, 0.02, 0.015];                 // size of 1 at the output (s, log, m, m, m, m, s, s)
const LIMIT = [0.08, 1.2, 0.012, 0.012, 0.02, 0.02, 0.08, 0.05];                            // as in study.js
const soon = (dt, tau) => Math.exp(-Math.max(0, dt) / tau);

// one row of numbers per note; the player must have loaded the notes without corrections
export function context(player) {
  const X = new Array(player.notes.length);
  for (const H of player.hands) {
    const mine = player.notes.filter((n) => n.hand === H.s), sg = H.sg, ways = H.way.filter((w) => w.ns), at = new Map(ways.flatMap((w, i) => w.ns.map((n) => [n.i, i])));
    for (const n of mine) {
      const w = at.get(n.i), W = ways[w], A = ways[w - 1], B = ways[w + 1], f = [1, 2, 3, 4, 5].map((k) => (k === n.finger ? 1 : 0)), last = (k) => H.fingers[k - 1].notes.findLast((m) => m.t < W.t - 0.03), next = (k) => H.fingers[k - 1].notes.find((m) => m.t > W.t + 0.03);
      const x = [...f, n.k.black ? 1 : 0, n.off / 30, (n.off / 30) ** 2, Math.log10(n.v), n.T * 10, soon(n.dur, 0.2), sg * (n.k.y - player.seat) * 3, W.black * 20, W.ns.length - 1, W.ns.filter((m) => m.finger < n.finger).length];
      const step = (V, s) => { if (!V) return x.push(0, 0, 0, 0, 0); const dt = Math.abs(V.t - W.t), d = sg * (V.y - W.y) * 1000; x.push(soon(dt, 0.12), soon(dt, 0.4), d / 40, d / 40 * soon(dt, 0.2), (V.black - W.black) * 20); };
      step(A); step(B);
      for (const k of [n.finger - 1, n.finger + 1]) {               // the fingers beside: a note just played, still held, or about to come
        const a = k >= 1 && k <= 5 ? last(k) : null, b = k >= 1 && k <= 5 ? next(k) : null, c = W.ns.find((m) => m.finger === k);
        x.push(a ? soon(W.t - a.t1, 0.1) : 0, a ? soon(W.t - a.t1, 0.1) * sg * (a.k.y - n.k.y) * 40 : 0, b ? soon(b.t0 - W.t, 0.15) : 0, c ? 1 : 0, c ? (c.k.black ? 1 : 0) - (n.k.black ? 1 : 0) : 0);
      }
      const a = last(n.finger), b = next(n.finger);                  // the same finger before and after
      x.push(a ? soon(n.t0 - a.t1, 0.15) : 0, a ? soon(n.t0 - a.t1, 0.15) * Math.max(-3, Math.min(3, sg * (a.k.y - n.k.y) * 20)) : 0, b ? soon(b.t0 - n.t1, 0.15) : 0, 1);
      X[n.i] = Float64Array.from(x);
    }
  }
  return X;
}

export class Net {                                                   // inputs -> tanh layer -> 8 outputs, plus a straight path
  constructor(ins, hidden = 32, weights = null) {
    this.ins = ins; this.hid = hidden; this.outs = GENES.length; this.size = hidden * ins + this.outs * hidden + this.outs * ins;
    this.w = weights ? Float64Array.from(weights) : new Float64Array(this.size);
    if (!weights) for (let i = 0; i < hidden * ins; i++) this.w[i] = (Math.random() - 0.5) * 2 / Math.sqrt(ins);   // the outputs start at zero: no correction
  }
  forward(x) {
    const { ins, hid, outs, w } = this, h = new Float64Array(hid), y = new Float64Array(outs), b = hid * ins, c = b + outs * hid;
    for (let j = 0; j < hid; j++) { let s = 0; for (let i = 0; i < ins; i++) s += w[j * ins + i] * x[i]; h[j] = Math.tanh(s); }
    for (let k = 0; k < outs; k++) { let s = 0; for (let j = 0; j < hid; j++) s += w[b + k * hid + j] * h[j]; for (let i = 0; i < ins; i++) s += w[c + k * ins + i] * x[i]; y[k] = s; }
    return { h, y };
  }
  backward(x, h, gy, g) {                                            // adds to g the gradient, given dLoss/dy
    const { ins, hid, outs, w } = this, b = hid * ins, c = b + outs * hid, gh = new Float64Array(hid);
    for (let k = 0; k < outs; k++) { if (!gy[k]) continue; for (let j = 0; j < hid; j++) { g[b + k * hid + j] += gy[k] * h[j]; gh[j] += gy[k] * w[b + k * hid + j]; } for (let i = 0; i < ins; i++) g[c + k * ins + i] += gy[k] * x[i]; }
    for (let j = 0; j < hid; j++) { const d = gh[j] * (1 - h[j] * h[j]); for (let i = 0; i < ins; i++) g[j * ins + i] += d * x[i]; }
  }
}

// network outputs (one row per note) -> corrections for Player.fix
// sideways corrections (ay, arm) are learnt toward the thumb, the same for both hands; the player wants them in the piano's frame
export const toFix = (ys, notes) => ys.map((y, i) => { const c = {}; GENES.forEach((g, k) => { const v = Math.max(-LIMIT[k], Math.min(LIMIT[k], y[k] * UNIT[k])); c[g] = g === 'kv' ? Math.max(0.5, Math.exp(v)) : (g === 'ay' || g === 'arm') && notes[i].hand === 'L' ? -v : v; }); return [i, c]; });
export const sight = (net, X, notes) => toFix(X.map((x) => net.forward(x).y), notes);
