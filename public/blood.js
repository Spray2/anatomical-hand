// Blood network of the hand (stage 4): a pulsatile resistance-compliance circuit on the vessels of model/vessels.json
// (tools/compose_vessels.py). Units: pressure mmHg, flow ml/s, volume ml, conductance ml/(s·mmHg), compliance ml/mmHg.
//  - Vessel segment: Poiseuille conductance G = pi r^4 / (8 mu l), times (A/A0)^2 when an external pressure squeezes
//    it (tube law: arteries and veins collapse when the pressure outside exceeds the pressure inside).
//  - Node compliance: half the volume distensibility D·A·l of each segment it touches (arteries stiff, veins soft).
//  - Capillary bed: arterioles (artery node -> bed node), the bed node holds the tissue's capillary blood, venules
//    (bed node -> vein node). Resistances are set so each bed carries its share of the resting hand flow with a
//    capillary pressure about 1/4 of the way from veins to arteries; the bed compliance gives the refill time.
//  - Gravity: the flow along a segment is driven by p_a - p_b + rho g (z_a - z_b), and the boundary pressures at the
//    forearm follow the height of the hand relative to the heart.
//  - Boundary: arterial pressure waveform at the radial and ulnar arteries, venous pressure at the cephalic and basilic
//    veins (forearm).
//  - Each step is implicit (backward Euler): (C/dt + sum G) p' - sum G p'_nbr = C/dt p + ..., solved by a skyline
//    Cholesky factorization after a reverse Cuthill-McKee ordering (about 100 unknowns, small bandwidth).
export const RHO_G = 1060 * 9.81 / 133.322;                 // mmHg per metre of height (blood)
const SI2 = 1e6 * 133.322;                                  // m^3/(Pa·s) -> ml/(s·mmHg)
const sig = (x) => 1 / (1 + Math.exp(-x));

// sources in NOTES.md (stage 4)
export const DEFAULTS = {
  mu: 3.5e-3,            // Pa·s, apparent viscosity in 0.5-1 mm arteries (Pries: 3.1-3.2 x plasma 1.1-1.3 mPa·s)
  hr: 72, ps: 120, pd: 80,   // heart rate (beats/min), systolic and diastolic pressure at heart level (mmHg)
  pv: 6,                 // venous pressure at the forearm boundary at heart level (hand vein ~5.3 mmHg)
  qHand: 42 / 60,        // resting hand flow (ml/s): radial 18.7 + ulnar 22.9 ml/min (Kaplanoglu 2018, n=105)
  capFrac: 0.15,         // capillary pressure between venous (0) and arterial (1): nailfold apex 10.5-22.5 mmHg
  tauBed: 1.25,          // capillary bed time constant (s), set so that capillary refill is ~1.5 s (normal < 3.5 s)
  dArt: 0.002, dVein: 0.03,  // volume distensibility (1/mmHg)
  visScale: 1.6,
  repay: 0.1,            // hyperaemia: flow above rest repays the debt at this rate (vasodil). After 2 min of tourniquet:
                         // back within 10 % in ~250 s (Rendell & Wells: ~4 min), excess flow 1.8 x the missed flow
};

// tube laws: A/A0 as a function of transmural pressure (mmHg), 1 at a normal working pressure
const tube = {
  a: (pt) => sig((pt - 4) / 3) / sig((90 - 4) / 3),
  v: (pt) => sig((pt - 1) / 1.5) / sig((10 - 1) / 1.5),
  c: (pt) => sig((pt - 4) / 3) / sig((18 - 4) / 3),
};
// Capillary bed volume as a function of its transmural pressure: the integral of the bed compliance the solver uses,
// C0 (0.1 + 0.9 min(1, tube.c)), so that the volume is a state of the bed, not a running sum. The running sum
// (V += dt (q_in - q_out)) drifted up with every press, because the compliance changes along the way (review: after 4
// capillary refill presses the pulp held 185 % of its resting blood). Above 18 mmHg it is C0·pt as before; at 0 mmHg
// ~4 mmHg·C0 (about 20 % of rest) are left, as the old sum gave on a first press; empty below -41 mmHg
const softplus = (x) => (x > 30 ? x : Math.log1p(Math.exp(x)));
const C_K = sig((18 - 4) / 3), C_S = (pt) => 0.1 * pt + (0.9 / C_K) * 3 * (softplus((pt - 4) / 3) - softplus(-4 / 3));
const C_OFF = 18 - C_S(18);
const bedVol = (C0, pt) => C0 * (pt >= 18 ? pt : Math.max(0, C_OFF + C_S(pt)));
// arterial pressure waveform, 0..1 over one beat (systolic upstroke, dicrotic notch, diastolic run-off)
function wave(ph) {
  if (ph < 0.12) return Math.sin(0.5 * Math.PI * ph / 0.12);
  if (ph < 0.32) return 1 - 0.5 * (1 - Math.cos(Math.PI * (ph - 0.12) / 0.2)) * 0.55;
  if (ph < 0.40) return 0.45 + 0.08 * Math.sin(Math.PI * (ph - 0.32) / 0.08);
  return 0.45 * Math.exp(-(ph - 0.40) / 0.30) * (1 - (ph - 0.40) / 0.6) + 0.0;
}
const WAVE_MEAN = (() => { let s = 0; for (let k = 0; k < 1000; k++) s += wave(k / 1000); return s / 1000; })();

export class Blood {
  constructor(net, opts = {}) {
    this.P = { ...DEFAULTS, ...opts };
    this.net = net;
    const N = net.nodes.length;
    this.N = N;
    this.kind = net.nodes.map((n) => n.kind);
    this.pos = new Float64Array(3 * N);                     // world positions (m)
    this.p = new Float64Array(N);                           // gauge pressure (mmHg)
    this.pext = new Float64Array(N);                        // external pressure on a node (bed nodes: contact)
    this.pextOld = new Float64Array(N);
    this.leak = new Float64Array(N);                        // conductance to the outside (bleeding), before the tube law
    this.leakP = new Float64Array(N);                       // pressure on the wound
    this.C0 = new Float64Array(N);
    this.isBC = net.nodes.map((n) => n.kind.startsWith('bc'));
    // links: vessel segments, arterioles, venules
    this.links = [];
    for (const [k, e] of net.edges.entries())
      this.links.push({ a: e.a, b: e.b, type: e.kind, r: e.r, len: e.len, edge: k, label: e.label, G0: 0, f: 1, pext: 0, q: 0 });
    this.beds = net.beds.map((b, k) => ({ ...b, k, inLinks: [], outLink: -1, V: 0, Vrest: 0, Q0: 0, q: 0, debt: 0, qAcc: 0 }));
    this.beatT = 0;                                          // time into the current beat (debt bookkeeping)
    for (const bd of this.beds) {
      for (const a of bd.arts) { bd.inLinks.push(this.links.length); this.links.push({ a, b: bd.node, type: 'arteriole', bed: bd.k, G0: 0, f: 1, q: 0, n: bd.arts.length }); }
      bd.outLink = this.links.length; this.links.push({ a: bd.node, b: bd.vein, type: 'venule', bed: bd.k, G0: 0, f: 1, q: 0 });
    }
    this.bedOfNode = new Int16Array(N).fill(-1); for (const bd of this.beds) this.bedOfNode[bd.node] = bd.k;
    this.t = 0; this.lost = 0; this.leakQ = 0; this.zHeart = 0; this.hand = 0;
    this.wounds = [];
    this.order();
  }
  // vessel geometry from the rest pose (positions must be set first): conductances and compliances
  init() {
    const { mu, dArt, dVein } = this.P;
    this.C0.fill(0);
    for (const L of this.links) {
      if (L.edge === undefined) continue;
      const r = L.r, len = Math.max(L.len, 0.002);
      L.G0 = Math.PI * r ** 4 / (8 * mu * len) * SI2;
      const vol = Math.PI * r * r * len * 1e6;              // ml
      const c = (L.type === 'a' ? dArt : dVein) * vol;
      this.C0[L.a] += 0.5 * c; this.C0[L.b] += 0.5 * c;
    }
    this.calibrate();
  }
  // bed resistances so that every bed takes its share of the hand flow at mean pressures, then the bed compliance
  calibrate() {
    const P = this.P, map = P.pd + (P.ps - P.pd) * WAVE_MEAN;
    for (const bd of this.beds) {
      const dp = map - P.pv - 8;                            // first guess of the pressure across the bed
      const R = dp / (bd.share * P.qHand);
      bd.Ra = R * (1 - P.capFrac); bd.Rv = R * P.capFrac;
    }
    for (let it = 0; it < 4; it++) {
      this.setBedConductances();
      this.steady(map);
      for (const bd of this.beds) {                          // rescale toward the target flow
        const q = this.links[bd.outLink].q, want = bd.share * P.qHand, s = q / want;
        bd.Ra *= s; bd.Rv *= s;
      }
    }
    this.setBedConductances(); this.steady(map);
    for (const bd of this.beds) {
      bd.C = P.tauBed / (bd.Ra * bd.Rv / (bd.Ra + bd.Rv));
      this.C0[bd.node] = bd.C;
      bd.Vrest = bd.V = bedVol(bd.C, this.p[bd.node]);
      bd.Q0 = this.links[bd.outLink].q;
    }
  }
  setBedConductances() {
    for (const L of this.links) {
      if (L.type === 'arteriole') L.G0 = 1 / (this.beds[L.bed].Ra * L.n);   // n inlets share the arteriolar resistance
      else if (L.type === 'venule') L.G0 = 1 / this.beds[L.bed].Rv;
    }
  }
  // steady state at a constant arterial pressure (no compliance)
  steady(pa) {
    const save = this.dtInv; this.dtInv = 0;
    this.solve(pa, true);
    this.dtInv = save;
  }
  arterialBC(t) { const ph = (t * this.P.hr / 60) % 1; return this.P.pd + (this.P.ps - this.P.pd) * wave(ph); }
  // world positions from MuJoCo body poses; bodyOf: node -> body id
  setPositions(xpos, xmat, bodyOf) {
    const nd = this.net.nodes;
    for (let i = 0; i < this.N; i++) {
      const b = bodyOf[i], o = 9 * b, q = nd[i].p;
      this.pos[3 * i] = xpos[3 * b] + xmat[o] * q[0] + xmat[o + 1] * q[1] + xmat[o + 2] * q[2];
      this.pos[3 * i + 1] = xpos[3 * b + 1] + xmat[o + 3] * q[0] + xmat[o + 4] * q[1] + xmat[o + 5] * q[2];
      this.pos[3 * i + 2] = xpos[3 * b + 2] + xmat[o + 6] * q[0] + xmat[o + 7] * q[1] + xmat[o + 8] * q[2];
    }
  }
  // reverse Cuthill-McKee ordering of the free nodes and the skyline (profile) of the system matrix
  order() {
    const N = this.N, adj = Array.from({ length: N }, () => []);
    for (const L of this.links) { adj[L.a].push(L.b); adj[L.b].push(L.a); }
    const free = [...Array(N).keys()].filter((i) => !this.isBC[i]);
    const seen = new Uint8Array(N), out = [];
    const deg = (i) => adj[i].filter((j) => !this.isBC[j]).length;
    while (out.length < free.length) {
      let s = -1; for (const i of free) if (!seen[i] && (s < 0 || deg(i) < deg(s))) s = i;
      const queue = [s]; seen[s] = 1;
      while (queue.length) {
        const i = queue.shift(); out.push(i);
        for (const j of adj[i].filter((j) => !this.isBC[j] && !seen[j]).sort((x, y) => deg(x) - deg(y))) { seen[j] = 1; queue.push(j); }
      }
    }
    out.reverse();
    this.perm = Int32Array.from(out);                        // row -> node
    this.row = new Int32Array(N).fill(-1); out.forEach((i, r) => (this.row[i] = r));
    const n = out.length; this.n = n;
    this.fc = new Int32Array(n);                             // first column in each row
    for (let r = 0; r < n; r++) { let f = r; for (const j of adj[out[r]]) { const c = this.row[j]; if (c >= 0 && c < f) f = c; } this.fc[r] = f; }
    this.rs = new Int32Array(n + 1);                         // row start in the skyline array
    for (let r = 0; r < n; r++) this.rs[r + 1] = this.rs[r] + (r - this.fc[r] + 1);
    this.K = new Float64Array(this.rs[n]); this.rhs = new Float64Array(n); this.x = new Float64Array(n);
    this.bandwidth = Math.max(...Array.from(this.fc, (f, r) => r - f));
  }
  // one implicit step (dt) or a steady solve (dtInv = 0) with the arterial boundary pressure pa
  solve(pa, steady = false) {
    const N = this.N, p = this.p, pos = this.pos, K = this.K, rhs = this.rhs, rs = this.rs, fc = this.fc, row = this.row;
    const dtInv = steady ? 0 : this.dtInv, P = this.P;
    // boundary pressures: hydrostatic column from the heart
    for (let i = 0; i < N; i++) if (this.isBC[i]) {
      const dz = pos[3 * i + 2] - this.zHeart;
      p[i] = this.kind[i] === 'bc_a' ? pa - RHO_G * dz : Math.max(2, P.pv - RHO_G * dz);
    }
    K.fill(0);
    for (let i = 0; i < N; i++) {
      const r = row[i]; if (r < 0) continue;
      const bd = this.bedOfNode[i];
      // compliance: beds stiffen as they collapse under an external pressure
      const C = bd >= 0 ? this.C0[i] * (0.1 + 0.9 * Math.min(1, tube.c(p[i] - this.pext[i]))) : this.C0[i];
      K[rs[r + 1] - 1] += C * dtInv;
      rhs[r] = C * dtInv * (p[i] + this.pext[i] - this.pextOld[i]);
      const g = this.leak[i] ? this.leak[i] * tube.a(p[i] - this.leakP[i]) ** 2 : 0;
      K[rs[r + 1] - 1] += g;                                  // leak to the atmosphere (0 mmHg)
    }
    for (const L of this.links) {
      const G = L.G = L.G0 * L.f * L.f * (L.type === 'arteriole' ? this.vasodil(L.bed) : 1);
      const hz = RHO_G * (pos[3 * L.a + 2] - pos[3 * L.b + 2]);   // q = G (p_a - p_b + hz)
      const ra = row[L.a], rb = row[L.b];
      if (ra >= 0) { K[rs[ra + 1] - 1] += G; rhs[ra] -= G * hz; }
      if (rb >= 0) { K[rs[rb + 1] - 1] += G; rhs[rb] += G * hz; }
      if (ra >= 0 && rb >= 0) { const hi = ra > rb ? ra : rb, lo = ra > rb ? rb : ra; K[rs[hi] + lo - fc[hi]] -= G; }
      else if (ra >= 0) rhs[ra] += G * p[L.b];
      else if (rb >= 0) rhs[rb] += G * p[L.a];
    }
    // skyline Cholesky K = L L^T, in place
    const n = this.n;
    for (let i = 0; i < n; i++) {
      const fi = fc[i], ri = rs[i];
      for (let j = fi; j <= i; j++) {
        const fj = fc[j], rj = rs[j], k0 = Math.max(fi, fj);
        let s = K[ri + j - fi];
        for (let k = k0; k < j; k++) s -= K[ri + k - fi] * K[rj + k - fj];
        if (j < i) K[ri + j - fi] = s / K[rj + j - fj];
        else K[ri + i - fi] = Math.sqrt(Math.max(s, 1e-12));
      }
    }
    const x = this.x;
    for (let i = 0; i < n; i++) { let s = rhs[i]; const fi = fc[i], ri = rs[i]; for (let k = fi; k < i; k++) s -= K[ri + k - fi] * x[k]; x[i] = s / K[ri + i - fi]; }
    for (let i = n - 1; i >= 0; i--) {
      x[i] /= K[rs[i] + i - fc[i]];
      const xi = x[i], fi = fc[i], ri = rs[i];
      for (let k = fi; k < i; k++) x[k] -= K[ri + k - fi] * xi;
    }
    for (let r = 0; r < n; r++) p[this.perm[r]] = x[r];
    for (const L of this.links) L.q = L.G * (p[L.a] - p[L.b] + RHO_G * (pos[3 * L.a + 2] - pos[3 * L.b + 2]));
  }
  // reactive hyperemia: a bed that went without flow dilates its arterioles for minutes afterwards (finger pulp after
  // 2 min of occlusion: peak 44 ml/min/100 g, about 4 min long, Rendell & Wells 1998)
  // The debt (seconds of resting flow missed) is booked once per beat from the beat's mean inflow. Booking the
  // instantaneous deficit, as before, counted every diastole as missed flow and never the systole as surplus: the
  // relaxed hand built up a debt of ~2, dilated by 21 % and drifted to 113 % of its flow (review). Flow above rest
  // repays the debt at REPAY per unit, and it also fades with a 100 s time constant
  // volume bed bd would settle at with nothing pressing on it: node pressure between its arteries and its vein (with
  // gravity), through the same bed law. For drawing the skin around a pressed patch; does not touch the solution
  freeVolume(bd) {
    let g = 0, s = 0; const z = this.pos[3 * bd.node + 2];
    for (const k of [...bd.inLinks, bd.outLink]) {
      const L = this.links[k], o = L.a === bd.node ? L.b : L.a, G = L.type === 'arteriole' ? L.G0 * this.vasodil(bd.k) : L.G0;
      g += G; s += G * (this.p[o] + RHO_G * (this.pos[3 * o + 2] - z));
    }
    return bedVol(bd.C, s / g);
  }
  vasodil(k) { const d = this.beds[k].debt; return 1 + Math.min(8, d / 10); }
  step(dt) {
    if (!(dt > 0)) return;                                    // dt = 0 made every pressure NaN (review)
    this.dtInv = 1 / dt;
    this.t += dt;
    // tube law from the last pressures (relaxed, to avoid chatter at the collapse point)
    const p = this.p;
    for (const L of this.links) {
      let ft;
      // a squeezed vessel stays open while its upstream pressure beats the pressure outside (Starling resistor)
      if (L.edge !== undefined) ft = (L.type === 'a' ? tube.a : tube.v)(Math.max(p[L.a], p[L.b]) - L.pext);
      else {                                                  // arterioles and venules: Starling resistor, open as long as
        const bedNode = L.type === 'arteriole' ? L.b : L.a;   // their inlet pressure beats the pressure on the tissue
        ft = tube.c(p[L.a] - this.pext[bedNode]);            // (squeezed blood leaves by the venules; on release the
      }                                                       // arterioles refill the bed at once)
      ft = Math.min(1.15, Math.max(0.02, ft));
      L.f += 0.3 * (ft - L.f);
    }
    this.solve(this.arterialBC(this.t));
    this.pextOld.set(this.pext);
    // bed volumes (from the transmural pressure), flow deficit for the hyperemia (per beat)
    const T = 60 / this.P.hr;
    this.beatT += dt;
    const booking = this.beatT >= T;
    for (const bd of this.beds) {
      let qin = 0; for (const k of bd.inLinks) qin += this.links[k].q;
      bd.V = bedVol(bd.C, p[bd.node] - this.pext[bd.node]); bd.q = this.links[bd.outLink].q;
      bd.qAcc += qin * dt;
      if (booking) {
        const r = bd.qAcc / this.beatT / bd.Q0;            // the beat's mean inflow relative to rest
        bd.debt = Math.max(0, bd.debt + this.beatT * ((r < 1 ? 1 - r : -this.P.repay * (r - 1)) - bd.debt / 100));
        bd.qAcc = 0;
      }
    }
    if (booking) this.beatT = 0;
    // bleeding
    let ql = 0; for (const w of this.wounds) { this.woundState(w, dt); ql += this.leakFlow(w.node); }
    this.leakQ = ql; this.lost += ql * dt;
  }
  leakFlow(i) { return this.leak[i] ? this.leak[i] * tube.a(this.p[i] - this.leakP[i]) ** 2 * Math.max(0, this.p[i]) : 0; }
  // a cut through a vessel: both stumps bleed (conductance of 2 x 5 mm of the vessel), then vasospasm and clotting
  // narrow it; pressure on the wound stops it and speeds clotting
  cut(edgeIndex, label) {
    const L = this.links[edgeIndex], i = L.b;
    const G = 2 * Math.PI * L.r ** 4 / (8 * this.P.mu * 0.005) * SI2;
    const w = { node: i, edge: edgeIndex, G, t: 0, label, clot: 1, spasm: 1, pressed: 0 };
    this.wounds.push(w); this.leak[i] = G; L.f = 1;
    return w;
  }
  // split skin over bed k: a leak from the small veins under it (the bed's vein node; veins run on the back of the hand).
  // ESTIMATE: sized to start at about 2 ml/min at a venous pressure of 8 mmHg, so raising the hand slows it
  split(k, label) {
    const i = this.beds[k].vein, G = 2 / 60 / (8 * tube.a(8) ** 2), w = { node: i, edge: -1, G, t: 0, label, clot: 1, spasm: 1 };
    if (!this.leak[i]) this.leak[i] = G;
    this.wounds.push(w); return w;
  }
  // traumatic vasospasm: the lumen narrows to 15-20 % for 10-20 min (rabbit ear artery, Wadström 1990); here to 25 %
  // with a 30 s time constant (the onset time is not given). Clotting: Ivy bleeding time 5 min (2.5-7.5) for a small
  // cut (Zeigler 1990), here a 150 s time constant, 40 s under firm pressure. Bleeding rates of human digital arteries
  // were not found in the literature: the initial flow comes from the network itself.
  woundState(w, dt) {
    w.t += dt;
    w.spasm = w.edge < 0 ? 1 : 1 - 0.75 * (1 - Math.exp(-w.t / 30));
    const tau = this.leakP[w.node] > 60 ? 40 : 150;
    w.clot *= Math.exp(-dt / tau);
    this.leak[w.node] = w.G * w.spasm ** 4 * w.clot;
  }
  heal() { this.wounds = []; this.leak.fill(0); this.leakP.fill(0); this.lost = 0; this.leakQ = 0; for (const bd of this.beds) { bd.debt = 0; bd.qAcc = 0; } this.beatT = 0; }
  // perfusion of a bed: blood volume relative to rest (blanching < 1, congestion > 1) and flow relative to rest
  bedState(k) { const bd = this.beds[k]; return { vol: bd.V / bd.Vrest, flow: bd.q / bd.Q0, p: this.p[bd.node] }; }
  handFlow() { let q = 0; for (const L of this.links) if (L.type === 'venule') q += L.q; return q; }
}
