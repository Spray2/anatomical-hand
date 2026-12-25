// Studying a piece: finds corrections for single notes by trying. The piece is divided into short passages, one hand at a time
// (about 1 s). Each round plays several variants of the whole piece at once, every faulty passage changed in its own way in
// each of them; the best variant of each passage goes into one new version, which is then played again several times with the
// starts moved by a random +-1 ms, and a passage keeps its change only if its mean got better: luck is not learnt.
// play(fix, jitter) -> Promise of stage.perform()'s result; lanes: how many can run at the same time.
const PASSAGE = 1.0, SHAKE = 0.001, MEMORY = 8;                     // s, s, performances remembered per passage

export const mistakes = (r) => r.notes - r.hit + r.extra;
// school mark out of 10: right notes first, then up to 1 point each for rhythm (40 ms) and loudness (8 dB); ESTIMATE of ours
export const mark = (r) => Math.max(1, 10 - 10 * Math.min(1, mistakes(r) / r.notes * 2) - Math.min(1, r.ms / 40) * 0.5 - Math.min(1, r.db / 8) * 0.5);

export async function study({ notes, fix = [], play, lanes = 4, seconds = 300, rounds = Infinity, seed = 1, onRound = () => {}, stopped = () => false }) {
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647, sgn = () => 2 * rnd() - 1, start = Date.now();
  const copy = (f) => new Map([...f].map(([i, c]) => [i, { ...c }])), id = (n) => `${n.hand}${Math.floor(n.t / PASSAGE)}`;
  const passage = notes.map(id), names = [...new Set(passage)], members = Object.fromEntries(names.map((p) => [p, []])); passage.forEach((p, i) => members[p].push(i));
  const shake = () => notes.map(() => SHAKE * sgn());
  const home = (x) => passage[x.prev >= 0 ? x.prev : Math.max(x.next, 0)];
  const costs = (r) => {                                             // per passage: wrong and missing notes, then rhythm and loudness
    const c = Object.fromEntries(names.map((p) => [p, 0]));
    for (const q of r.rows) c[passage[q.i]] += q.dt === null ? 1.5 : 0.15 * Math.min(1, (q.dt / 0.025) ** 2) + 0.1 * Math.min(1, (20 * Math.log10(q.r) / 6) ** 2);
    for (const x of r.wrong) c[home(x)] += 1;
    return c;
  };
  // passages with a wrong or missing note; the version of the whole piece with the best mean so far (single rounds can go back a little)
  const faulty = (rs) => new Set(rs.flatMap((r) => [...r.wrong.map(home), ...r.rows.filter((q) => q.dt === null).map((q) => passage[q.i])]));
  let champion = null; const compete = (f, rs) => { const c = rs.reduce((a, r) => a + mistakes(r) + 0.1 * Object.values(costs(r)).reduce((x, y) => x + y, 0), 0) / rs.length; if (!champion || c < champion.c) champion = { c, fix: f, rs }; };
  let best = new Map(fix.map(([i, c]) => [i, { ...c }])), memory = Object.fromEntries(names.map((p) => [p, []])), seen = [], plays = 0;
  const note = (c, only = names) => { for (const p of only) { memory[p].push(c[p]); if (memory[p].length > MEMORY) memory[p].shift(); } };
  const mean = (p) => memory[p].reduce((a, b) => a + b, 0) / memory[p].length, total = () => names.reduce((a, p) => a + mean(p), 0);
  const batch = async (list) => { const rs = await Promise.all(list.map(([f, j]) => play([...f], j))); plays += rs.length; return rs.includes(null) ? null : rs; };

  // one change in a passage, from what went wrong in performance r
  const change = (f, p, r) => {
    const lim = (v, a) => Math.max(-a, Math.min(a, v)), get = (i) => { if (!f.has(i)) f.set(i, { dt: 0, kv: 1 }); return f.get(i); };
    const add = (c, k, d, a) => { c[k] = lim((c[k] ?? 0) + d, a); }, hard = (c, k) => { c.kv = Math.max(0.5, Math.min(3.5, c.kv * k)); };
    const gain = rnd();                                              // rhythm, loudness and landing point: corrected by what was measured
    for (const q of r.rows) if (passage[q.i] === p) {
      if (q.dt !== null && Math.abs(q.dt) < 0.008 && Math.abs(Math.log2(q.r)) < 0.3) continue;
      const c = get(q.i);
      if (q.dt !== null) { add(c, 'dt', 0.7 * gain * q.dt, 0.08); hard(c, Math.pow(1 / q.r, 0.5 * gain)); if (rnd() < 0.7) continue; }
      else { hard(c, Math.exp(0.4 * sgn())); add(c, 'dt', 0.02 * sgn(), 0.08); add(c, 'arm', 0.008 * sgn(), 0.02); }
      if (q.miss && rnd() < 0.6) { add(c, 'ax', -0.3 * gain * q.miss[0], 0.012); add(c, 'ay', -0.6 * gain * q.miss[1], 0.012); } else { add(c, 'ay', 0.004 * sgn(), 0.012); add(c, 'ax', 0.004 * sgn(), 0.012); }
    }
    for (const x of r.wrong) if (home(x) === p && rnd() < 0.85) {      // a key that was not asked: a note of the finger that touched it
      const a = x.held || x.next < 0 || rnd() < 0.5 ? x.prev : x.next, i = a < 0 ? Math.max(x.next, 0) : a, c = get(i), side = a === x.prev ? x.side : x.nside, z = rnd();
      if (z < 0.3) add(c, 'ay', -side * 0.004 * rnd(), 0.012); else if (z < 0.5) add(c, 'cut', 0.03 * sgn() + 0.01, 0.08);
      else if (z < 0.65) add(c, 'up', 0.01 * sgn(), 0.02); else if (z < 0.78) add(c, 'arm', 0.01 * sgn(), 0.02);
      else if (z < 0.9) add(c, 'come', 0.02 * sgn(), 0.05); else { add(c, 'dt', 0.015 * sgn(), 0.08); hard(c, Math.exp(0.3 * sgn())); }
    }
  };
  const report = (round) => { const { rs } = champion, m = (g) => rs.reduce((a, r) => a + g(r), 0) / rs.length; return onRound({ round, plays, fix: [...champion.fix], cost: total(), wrong: m(mistakes), mark: m(mark), ms: m((r) => r.ms), db: m((r) => r.db), clean: rs.filter((r) => !mistakes(r)).length, of: rs.length, seconds: (Date.now() - start) / 1000 }); };

  const first = await batch(Array.from({ length: lanes }, (_, k) => [best, k ? shake() : null])); if (!first) return fix;
  for (const r of first) note(costs(r)); seen = first; compete(best, first); await report(0);
  for (let round = 1; round <= rounds && !stopped() && Date.now() - start < 1000 * seconds; round++) {
    // first everything, then only the passages that still go wrong (with more variants), at last the finer points of rhythm
    const bad = faulty(seen), rough = names.filter((p) => mean(p) > 0.08 * members[p].length), hard = rough.filter((p) => bad.has(p)), focus = round > 2 && hard.length > 0;
    const target = focus ? hard : rough; if (!target.length) break;
    const tries = Array.from({ length: focus ? 2 * lanes : lanes }, () => { const f = copy(best), r = seen[Math.floor(rnd() * seen.length)]; for (const p of target) change(f, p, r); return f; });
    const rs = await batch(tries.map((f) => [f, shake()])); if (!rs) break;
    const cs = rs.map(costs), next = copy(best), changed = [];
    for (const c of cs) note(c, names.filter((p) => !target.includes(p)));
    for (const p of target) {
      const k = cs.reduce((a, c, j) => (c[p] < cs[a][p] ? j : a), 0); if (cs[k][p] >= mean(p)) continue;
      changed.push(p); for (const i of members[p]) if (tries[k].has(i)) next.set(i, { ...tries[k].get(i) });
    }
    if (!changed.length) continue;
    const vs = await batch(Array.from({ length: lanes }, (_, k) => [next, k ? shake() : null])); if (!vs) break;
    const vc = vs.map(costs); compete(copy(next), vs);
    for (const p of changed) {
      const m = vc.reduce((a, c) => a + c[p], 0) / vc.length;
      if (m < mean(p)) memory[p] = vc.map((c) => c[p]);
      else { for (const i of members[p]) { if (best.has(i)) next.set(i, { ...best.get(i) }); else next.delete(i); } }
    }
    for (const c of vc) note(c, names.filter((p) => !changed.includes(p)));
    best = next; seen = vs;                                           // faults of rejected passages are still worth learning from
    await report(round);
  }
  return [...champion.fix];
}
