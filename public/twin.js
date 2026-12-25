// Stage 5: webcam digital twin. MediaPipe Hand Landmarker (hand-worker.js) finds 21 points of the user's hand; HandIK
// turns them into the model's joint angles; main.js gives those angles to the muscle controller as the posture goal,
// so the simulated hand follows the user's with its own muscles (and its injuries).
//
// HandIK: the model's joints are all hinges with no couplings, so each finger is an exact chain of 4 rotations about
// the joint axes of the rest pose (product of exponentials). The 21 points carry no forearm, so everything is compared
// in a palm frame built the same way on both sides (wrist, index, middle and little-finger MCP), and only bone
// directions are matched: the result does not depend on the size of the user's hand. Per chain, Gauss-Newton on
// |dir_model(theta) - dir_tracked|^2 + lambda |theta - theta_prev|^2 within the joint ranges.

// MediaPipe landmarks: 0 wrist, thumb 1 CMC 2 MCP 3 IP 4 tip, index 5-8, middle 9-12, ring 13-16, little 17-20
const CHAINS = [
  { key: 'th', joints: ['cmc_flexion', 'cmc_abduction', 'mp_flexion', 'ip_flexion'], pts: [1, 2, 3, 4], tip: ['distal_thumb_coll_r', 0.003] },
  ...[2, 3, 4, 5].map((n) => ({ key: `f${n}`, joints: [`mcp${n}_flexion`, `mcp${n}_abduction`, `pm${n}_flexion`, `md${n}_flexion`],
    pts: [1, 2, 3, 4].map((k) => 4 * (n - 1) + k), tip: [n === 5 ? '5distph_coll_r' : `distph${n}_coll_r`, 0.004] })),
];
// point pairs that can touch (chain point index: 0 base, 1, 2, 3 tip). The pair counts from distance/palm width `on`
// and fully from `full`. MediaPipe sees touching points farther apart than they are. Synthetic test (distance /
// index-little MCP width): index and middle touching 0.37-0.47, at rest 0.59-0.79, spread 0.74-1.29; thumb-index
// pinch 0.40-0.44 (palm views), fist 0.55-0.80 (the thumb lies on the fingers, not on a tip). To check on real hands
// `contact`: how far apart the model's two points are when the skins touch (m): side by side, the sum of the skin
// radii there (tools/skin_primitives.py R_SKIN: middle phalanx at the DIP, distal at the tip); pulp to pulp ~6 mm
// between the two fingertip points. Touching on the user's hand must become touching on the model's, so the target
// distance slides from the user's distance (scaled) to `contact` as the pair's weight goes to 1
const SKIN_R = { f2: [7.3, 6.4], f3: [7.5, 6.5], f4: [7.0, 6.2], f5: [6.2, 5.6] };   // mm at the DIP and at the tip
// gain: metres of distance error -> residual (100: 1 cm weighs like ~1 rad of bone direction). A pinch must win over
// the thumb's direction errors (~20 deg), so it weighs 3 times more. Side by side only the tips: the DIPs of a
// fanned hand at rest are already close (they triggered at rest in the synthetic test)
const PAIRS = [
  ...[2, 3, 4, 5].map((n) => ({ a: 'th', b: `f${n}`, ka: 3, kb: 3, on: 0.55, full: 0.42, contact: 0.006, gain: 300, kind: 'pinch' })),
  // ring and little are thinner and closer: lower thresholds (they were pulled together at rest and when spread)
  ...[[2, 3], [3, 4], [4, 5]].map(([p, q]) => ({ a: `f${p}`, b: `f${q}`, ka: 3, kb: 3, on: q === 5 ? 0.46 : 0.58, full: q === 5 ? 0.34 : 0.45,
    contact: (SKIN_R[`f${p}`][1] + SKIN_R[`f${q}`][1]) / 1000, gain: 100, kind: 'side' })),
];
// which model points the chain's 4 points are: the anchors of joints 0, 2, 3 and the fingertip; how many of the chain's
// joints move each of them (joint 0 and 1 share the anchor)
const MOVED_BY = [0, 2, 3, 4];

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
// palm frame from wrist W, index MCP I, middle MCP M, little MCP P: y towards the middle finger, x towards the thumb
// side, z = x × y. Rows of the returned matrix are the axes, so frame(v) = R (v - W)
function palmAxes(W, I, M, P) {
  const y = norm(sub(M, W)); let x = sub(I, P); const k = dot(x, y);
  x = norm([x[0] - k * y[0], x[1] - k * y[1], x[2] - k * y[2]]);
  return [x, y, cross(x, y)];
}
function palmFrame(W, I, M, P) {
  const [x, y, z] = palmAxes(W, I, M, P);
  return (v) => { const d = sub(v, W); return [dot(x, d), dot(y, d), dot(z, d)]; };
}
// rotate a direction (Rodrigues about an axis through the origin)
const rotDir = (v, u, t) => rot(v, [0, 0, 0], u, t);
const BASIS = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
// rotate point p by angle t about the axis u through a (Rodrigues)
function rot(p, a, u, t) {
  const v = sub(p, a), c = Math.cos(t), s = Math.sin(t), k = dot(u, v) * (1 - c), w = cross(u, v);
  return [a[0] + v[0] * c + w[0] * s + u[0] * k, a[1] + v[1] * c + w[1] * s + u[1] * k, a[2] + v[2] * c + w[2] * s + u[2] * k];
}

export class HandIK {
  // jointId(name) resolves MyoSim's inconsistent _r suffixes (main.js has it)
  constructor(mj, model, jointId) {
    const d = new mj.MjData(model);                 // qpos = qpos0: the rest pose (open hand)
    mj.mj_kinematics(model, d);
    const xa = d.xanchor, xx = d.xaxis, gp = d.geom_xpos, gm = d.geom_xmat;
    const A = (j) => [xa[3 * j], xa[3 * j + 1], xa[3 * j + 2]], U = (j) => [xx[3 * j], xx[3 * j + 1], xx[3 * j + 2]];
    const J = (n) => jointId(n);
    const F = palmFrame(A(J('flexion')), A(J('mcp2_flexion')), A(J('mcp3_flexion')), A(J('mcp5_flexion')));
    // axes are directions: rotate them only, as F(W + u) - F(W)
    const W = A(J('flexion'));
    const FD = (u) => norm(sub(F([W[0] + u[0], W[1] + u[1], W[2] + u[2]]), F(W)));
    this.chains = CHAINS.map((c) => {
      const ids = c.joints.map(J);
      const g = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, c.tip[0]);
      if (g < 0) throw new Error(`geom mancante: ${c.tip[0]}`);
      // fingertip: the end of the distal capsule away from the last joint, plus the soft tissue beyond it
      const ax = [gm[9 * g + 2], gm[9 * g + 5], gm[9 * g + 8]], h = model.geom_size[3 * g + 1], ctr = [gp[3 * g], gp[3 * g + 1], gp[3 * g + 2]];
      const e1 = ctr.map((v, i) => v + ax[i] * h), e2 = ctr.map((v, i) => v - ax[i] * h), last = A(ids[3]);
      const far = dot(sub(e1, last), sub(e1, last)) > dot(sub(e2, last), sub(e2, last)) ? e1 : e2;
      const dir = norm(sub(far, last)), tip = far.map((v, i) => v + dir[i] * c.tip[1]);
      return { key: c.key, ids, pts: c.pts, lo: ids.map((j) => model.jnt_range[2 * j]), hi: ids.map((j) => model.jnt_range[2 * j + 1]),
               anchor: ids.map((j) => F(A(j))), axis: ids.map((j) => FD(U(j))),
               p0: [F(A(ids[0])), F(A(ids[2])), F(A(ids[3])), F(tip)], theta: new Float64Array(4) };
    });
    this.couple = 0.2;   // synthetic test: DIP error 25 -> 22 deg, PIP 27 -> 24, MCP unchanged
    this.palmWidth = Math.hypot(...sub(F(A(J('mcp2_flexion'))), F(A(J('mcp5_flexion')))));   // index-little MCP, for contacts
    // wrist and forearm: pronation-supination (in the radius), deviation, flexion (in the lunate), in chain order. Their
    // rest axes in the palm frame turn the palm as a whole, so they are found from how the palm turned, see solveWrist
    const wids = ['pro_sup', 'deviation', 'flexion'].map(J);
    this.wrist = { ids: wids, axis: wids.map((j) => FD(U(j))), lo: wids.map((j) => model.jnt_range[2 * j]),
                   hi: wids.map((j) => model.jnt_range[2 * j + 1]), theta: new Float64Array(3) };
    d.delete();
  }
  // the palm's rotation from the reference, as the images of the reference palm axes (H[k] = axis k now, written in the
  // reference palm frame) -> pro_sup, deviation, flexion. The model's palm turns by R1(t1) R2(t2) R3(t3) about the
  // rest axes; Gauss-Newton on |R(theta) e_k - H[k]|^2 within the ranges
  solveWrist(H, lambda = 0.01) {
    const w = this.wrist, th = w.theta, prev = Float64Array.from(th);
    const res = (t) => { const r = [];
      for (let k = 0; k < 3; k++) { let v = BASIS[k]; for (let j = 2; j >= 0; j--) v = rotDir(v, w.axis[j], t[j]); for (let i = 0; i < 3; i++) r.push(v[i] - H[k][i]); }
      for (let j = 0; j < 3; j++) r.push(Math.sqrt(lambda) * (t[j] - prev[j]));
      return r; };
    for (let it = 0; it < 10; it++) {
      const r0 = res(th), Jc = [];
      for (let j = 0; j < 3; j++) { const t = Float64Array.from(th); t[j] += 1e-4; const r1 = res(t); Jc.push(r1.map((v, i) => (v - r0[i]) / 1e-4)); }
      const A = [0, 1, 2].map((a) => [0, 1, 2].map((b) => dot4(Jc[a], Jc[b]) + (a === b ? 1e-6 : 0)));
      const dx = gauss(A, [0, 1, 2].map((a) => -dot4(Jc[a], r0))); let step = 0;
      for (let j = 0; j < 3; j++) { const v = Math.min(w.hi[j], Math.max(w.lo[j], th[j] + dx[j])); step += Math.abs(v - th[j]); th[j] = v; }
      if (step < 1e-5) break;
    }
    w.err = Math.sqrt(res(th).slice(0, 9).reduce((s, v) => s + v * v, 0) / 3);
    return w;
  }
  // the chain's 4 points for angles th (rest-pose axes, product of exponentials: the distal joint first)
  fk(c, th) {
    return c.p0.map((p, k) => { for (let j = MOVED_BY[k] - 1; j >= 0; j--) p = rot(p, c.anchor[j], c.axis[j], th[j]); return p; });
  }
  dirs(c, th) { const P = this.fk(c, th); return [norm(sub(P[1], P[0])), norm(sub(P[2], P[1])), norm(sub(P[3], P[2]))]; }
  // world: 21 points of a RIGHT hand (mirror a left one before). Returns [{ids, theta}] per chain, angles in rad
  // one chain's residuals: bone directions, the step from the previous frame, the DIP-PIP coupling
  chainRes(c, t, r = []) {
    const D = this.dirs(c, t); for (let s = 0; s < 3; s++) for (let i = 0; i < 3; i++) r.push(D[s][i] - c.tgt[s][i]);
    // (a weak pull toward the rest pose was tried against drift: over 40 synthetic pinch cycles with 2 mm jitter the
    // pinch read 6-13 mm instead of 6, exact poses came out up to 8.5 deg off, and the open thumb's MP still swung
    // 30 deg, which is jitter sensitivity, not drift: the One Euro filter smooths it. Not kept)
    for (let j = 0; j < 4; j++) r.push(Math.sqrt(c.lambda) * (t[j] - c.prev[j]));
    // fingers: the fingertip point is the least reliable; a soft DIP ~ 0.7 PIP coupling (the deep flexor and the
    // oblique retinacular ligament tie them in free motion)
    if (c.couple && c.key !== 'th') r.push(Math.sqrt(c.couple) * (t[3] - 0.7 * t[2]));
    return r;
  }
  solve(world, lambda = 0.02, couple = this.couple ?? 0) {
    const F = palmFrame(world[0], world[5], world[9], world[17]);
    const P = world.map(F);
    for (const c of this.chains) {
      c.tgt = [0, 1, 2].map((s) => norm(sub(P[c.pts[s + 1]], P[c.pts[s]])));
      c.prev = Float64Array.from(c.theta); c.lambda = lambda; c.couple = couple;
      const th = c.theta;
      const res = (t) => this.chainRes(c, t);
      for (let it = 0; it < 8; it++) {
        const r0 = res(th), Jc = [];
        for (let j = 0; j < 4; j++) { const t = Float64Array.from(th); t[j] += 1e-4; const r1 = res(t); Jc.push(r1.map((v, i) => (v - r0[i]) / 1e-4)); }
        // normal equations (4x4) with a little damping, solved by Gaussian elimination
        const A = [0, 1, 2, 3].map((a) => [0, 1, 2, 3].map((b) => dot4(Jc[a], Jc[b]) + (a === b ? 1e-6 : 0)));
        const g = [0, 1, 2, 3].map((a) => -dot4(Jc[a], r0));
        const dx = gauss(A, g); let step = 0;
        for (let j = 0; j < 4; j++) { const v = Math.min(c.hi[j], Math.max(c.lo[j], th[j] + dx[j])); step += Math.abs(v - th[j]); th[j] = v; }
        if (step < 1e-5) break;
      }
      c.err = Math.sqrt(res(th).slice(0, 9).reduce((s, v) => s + v * v, 0) / 3);   // rms direction error per bone (~rad)
    }
    this.contacts(P);
    return this.chains;
  }
  // Contacts. Matching directions bone by bone lets small errors add up at the fingertips: fingers held together or a
  // thumb touching a fingertip come out a centimetre or two apart (synthetic test: index abduction read -4..-7 deg for a
  // true -13 deg). When MediaPipe sees two points close together, the chains involved are solved again jointly, with
  // the extra wish that the model's points be as far apart as the user's, scaled by palm width.
  contacts(P) {
    const W = Math.hypot(...sub(P[5], P[17])); if (!(W > 1e-4)) return;
    const s = this.palmWidth / W, byKey = Object.fromEntries(this.chains.map((c) => [c.key, c]));
    const active = [];
    for (const p of PAIRS) {
      const a = byKey[p.a], b = byKey[p.b], dm = Math.hypot(...sub(P[a.pts[p.ka]], P[b.pts[p.kb]])), r = dm / W;
      const w = smooth01((p.on - r) / (p.on - p.full));
      if (w > 0) active.push({ a, b, ka: p.ka, kb: p.kb, w, gain: p.gain, target: (1 - w) * Math.max(dm * s, p.contact) + w * p.contact, kind: p.kind });
    }
    this.active = active;
    if (!active.length) return;
    const cs = [...new Set(active.flatMap((x) => [x.a, x.b]))], n = 4 * cs.length;
    const x = new Float64Array(n); cs.forEach((c, i) => x.set(c.theta, 4 * i));
    const lo = cs.flatMap((c) => c.lo), hi = cs.flatMap((c) => c.hi);
    const res = (v) => {
      const r = [], pts = new Map();
      cs.forEach((c, i) => { const t = v.subarray(4 * i, 4 * i + 4); this.chainRes(c, t, r); pts.set(c, this.fk(c, t)); });
      for (const q of active) r.push(q.w * q.gain * (Math.hypot(...sub(pts.get(q.a)[q.ka], pts.get(q.b)[q.kb])) - q.target));
      return r;
    };
    // the contact term is strong and far from linear: plain Gauss-Newton overshot and stalled 16 mm away from a pinch
    // it could reach (cost 9.96 vs 0.46). Levenberg-Marquardt: a step is kept only if it lowers the cost
    lm(x, lo, hi, res, 15);
    cs.forEach((c, i) => c.theta.set(x.subarray(4 * i, 4 * i + 4)));
  }
  reset() { for (const c of this.chains) c.theta.fill(0); this.wrist.theta.fill(0); }
}
export { palmAxes };
function dot4(a, b) { let s = 0; for (let i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }
// Levenberg-Marquardt within box limits (projected), finite-difference Jacobian; x is updated in place
function lm(x, lo, hi, res, iters) {
  const n = x.length, cost = (r) => dot4(r, r);
  let r0 = res(x), c0 = cost(r0), mu = 1e-3;
  for (let it = 0; it < iters; it++) {
    const Jc = [];
    for (let j = 0; j < n; j++) { const t = Float64Array.from(x); t[j] += 1e-4; const r1 = res(t); Jc.push(r1.map((v, i) => (v - r0[i]) / 1e-4)); }
    const JTJ = [...Array(n).keys()].map((a) => [...Array(n).keys()].map((b) => dot4(Jc[a], Jc[b])));
    const g = [...Array(n).keys()].map((a) => -dot4(Jc[a], r0));
    let improved = false;
    for (let tries = 0; tries < 8 && !improved; tries++) {
      const A = JTJ.map((row, a) => row.map((v, b) => (a === b ? v * (1 + mu) + 1e-9 : v)));
      const dx = gauss(A, g), t = Float64Array.from(x);
      for (let j = 0; j < n; j++) t[j] = Math.min(hi[j], Math.max(lo[j], x[j] + dx[j]));
      const r1 = res(t), c1 = cost(r1);
      if (c1 < c0) { x.set(t); r0 = r1; improved = c0 - c1 > 1e-12; c0 = c1; mu = Math.max(1e-7, mu / 3); if (!improved) return; }
      else mu *= 4;
    }
    if (!improved) return;
  }
}
function gauss(A, b) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i; for (let k = i + 1; k < n; k++) if (Math.abs(M[k][i]) > Math.abs(M[p][i])) p = k;
    [M[i], M[p]] = [M[p], M[i]];
    for (let k = i + 1; k < n; k++) { const f = M[k][i] / M[i][i]; for (let c = i; c <= n; c++) M[k][c] -= f * M[i][c]; }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) { let s = M[i][n]; for (let c = i + 1; c < n; c++) s -= M[i][c] * x[c]; x[i] = s / M[i][i]; }
  return x;
}

// One Euro filter (Casiez et al. 2012): smooth when still, little lag when moving fast
class OneEuro {
  constructor(minCut = 1.5, beta = 0.6, dCut = 1.0) { Object.assign(this, { minCut, beta, dCut, x: null, dx: 0 }); }
  filter(x, dt) {
    if (this.x === null || !(dt > 0)) { this.x = x; this.dx = 0; return x; }
    const a = (fc) => 1 / (1 + 1 / (2 * Math.PI * fc * dt));
    const dx = (x - this.x) / dt; this.dx += a(this.dCut) * (dx - this.dx);
    this.x += a(this.minCut + this.beta * Math.abs(this.dx)) * (x - this.x);
    return this.x;
  }
}

// ------------------------------------------------------------------ forearm from the body (Pose Landmarker)
// The hand points alone cannot tell a bent wrist from a turned forearm. The body landmarker gives shoulder, elbow and
// wrist: the forearm axis (elbow -> wrist) and, with the elbow bent, the plane of the elbow (upper arm × forearm),
// which fixes the forearm's roll. Pose landmarks: 11/12 shoulders, 13/14 elbows, 15/16 wrists.
const ARMS = [[11, 13, 15], [12, 14, 16]];
const clamp1 = (x) => Math.max(-1, Math.min(1, x));
const smooth01 = (x) => { const t = Math.max(0, Math.min(1, x)); return t * t * (3 - 2 * t); };
// the arm whose wrist is nearest to the hand's wrist in the image (both normalised to the frame); mirror for a left
// hand, like the hand points. null when the elbow or the wrist is not visible
export function pickArm(pose, handWrist, mirror) {
  let best = null;
  for (const [s, e, w] of ARMS) {
    const pi = pose.image, d = Math.hypot(pi[w][0] - handWrist[0], pi[w][1] - handWrist[1]);
    if (pi[e][3] < 0.5 || pi[w][3] < 0.5 || d > 0.15) continue;
    if (!best || d < best.d) best = { d, s, e, w };
  }
  if (!best) return null;
  const P = (i) => { const p = pose.world[i]; return mirror ? [-p[0], p[1], p[2]] : [p[0], p[1], p[2]]; };
  const S = P(best.s), E = P(best.e), W = P(best.w);
  const a = norm(sub(W, E)), u = norm(sub(E, S)), n = cross(u, a), sn = Math.hypot(n[0], n[1], n[2]);
  const shoulderOk = pose.image[best.s][3] >= 0.5;
  return { a, n: shoulderOk && sn > 0.17 ? norm(n) : null, bend: shoulderOk ? Math.acos(clamp1(dot(u, a))) : 0,
           img: [best.s, best.e, best.w].map((i) => pose.image[i]) };
}
// the forearm's rotation since the reference, returned as its inverse on a direction: a swing (shortest arc from the
// reference forearm axis to the current one), then, if the elbow is bent in both (weight 0 at 20 deg, 1 at 40 deg),
// the twist about the forearm that carries the reference elbow plane onto the current one
export function forearmInverse(ref, cur) {
  const ax = cross(ref.a, cur.a), s = Math.hypot(ax[0], ax[1], ax[2]), angle = Math.atan2(s, dot(ref.a, cur.a));
  const axis = s > 1e-9 ? [ax[0] / s, ax[1] / s, ax[2] / s] : null;
  const swing = (v, sign) => (axis ? rotDir(v, axis, sign * angle) : v);
  let twist = 0;
  if (ref.n && cur.n) {
    const nt = swing(ref.n, 1);
    twist = Math.atan2(dot(cur.a, cross(nt, cur.n)), dot(nt, cur.n)) * smooth01((Math.min(ref.bend, cur.bend) - 0.35) / 0.35);
  }
  return { inv: (v) => swing(rotDir(v, cur.a, -twist), -1), swing: angle, twist };
}

const HAND_LINKS = [[0, 1], [1, 2], [2, 3], [3, 4], [0, 5], [5, 6], [6, 7], [7, 8], [5, 9], [9, 10], [10, 11], [11, 12],
                    [9, 13], [13, 14], [14, 15], [15, 16], [13, 17], [0, 17], [17, 18], [18, 19], [19, 20]];

export class Twin {
  constructor(ik, { workerUrl = './hand-worker.js?v=2',model = './vendor/mediapipe/hand_landmarker.task', delegate = 'CPU',
                    poseModel = './vendor/mediapipe/pose_landmarker_lite.task' } = {}) {
    Object.assign(this, { ik, workerUrl, model, delegate, poseModel });
    this.useElbow = true; this.poseState = 'off'; this.pose = null; this.arm = null; this.armRef = null;
    this.poseBusy = false; this.poseFps = 0; this._pn = 0; this._pt0 = 0; this.lastPoseSend = 0; this.poseTs = 0;
    this.angles = new Map();          // joint id -> filtered angle (rad)
    this.raw = new Map();
    this.filters = new Map();
    this.offset = new Map();          // calibration: "mano aperta" offset and "pugno" gain of the flexion angles
    this.gain = new Map(); this.openT = new Map();
    this.side = 'auto';               // 'auto' | 'right' | 'left': which hand the user shows
    this.followWrist = true; this.wristRef = null; this.wristAuto = false;
    this.gen = 0; this.onfail = null;  // start/stop generation; main.js callback on a fatal error
    this.state = 'off'; this.msg = ''; this.hand = null; this.present = false; this.lastSeen = -1; this.votes = [];
    this.busy = false; this.ms = 0; this.fps = 0; this._n = 0; this._t0 = 0; this.lastTs = 0; this.source = null;
  }
  // src: 'camera' or the URL of a video file (tests: the in-app browser pane blocks the webcam).
  // Resolves true when started, false when a stop() (or another start) came while waiting for the camera or the video:
  // every stop() bumps this.gen, and what this start had opened so far (stream, video element) is closed here, since
  // stop() could not see it yet (review: a stop during the start left the camera on). Throws on camera errors, after
  // closing what it opened
  async start(src = 'camera') {
    this.stop();
    const gen = this.gen;
    this.state = 'starting'; this.msg = 'avvio…';
    const video = document.createElement('video');
    video.muted = true; video.playsInline = true; video.loop = true;
    Object.assign(video.style, { position: 'fixed', width: '2px', height: '2px', opacity: '0', pointerEvents: 'none' });   // not visibility:hidden: Chrome would pause it
    document.body.appendChild(video);
    let stream = null;
    const release = () => { stream?.getTracks().forEach((t) => t.stop()); video.removeAttribute('src'); video.srcObject = null; video.remove(); };
    try {
      if (src === 'camera') {
        stream = await navigator.mediaDevices.getUserMedia({ video: { width: { ideal: 640 }, height: { ideal: 480 }, facingMode: 'user' }, audio: false });
        if (gen !== this.gen) { release(); return false; }
        video.srcObject = stream;
      } else video.src = src;
      await video.play();
    } catch (e) { release(); if (gen !== this.gen) return false; throw e; }
    if (gen !== this.gen) { release(); return false; }
    this.stream = stream; this.mirror = src === 'camera'; this.source = video;
    // the camera unplugged or taken by another program
    stream?.getVideoTracks().forEach((t) => t.addEventListener('ended', () => { if (gen === this.gen) this.fail('webcam scollegata o usata da un altro programma'); }));
    this.worker = this.makeWorker((m) => this.onMessage(m), (msg) => this.fail(msg));
    this.worker.postMessage({ type: 'init', model: new URL(this.model, location.href).href, delegate: this.delegate });
    this.state = 'loading'; this.msg = 'carico il modello della mano…';
    if (this.useElbow) this.startPose();
    return true;
  }
  // a landmarker worker. onFail also for a worker that cannot load at all (script missing, syntax error): the page
  // would otherwise wait on "carico il modello…" forever with the camera on
  makeWorker(onMsg, onFail) {
    const w = new Worker(this.workerUrl);
    w.onmessage = (e) => onMsg(e.data);
    w.onerror = (e) => { e.preventDefault?.(); onFail(`worker non avviato: ${e.message || 'errore di caricamento'}`); };
    w.onmessageerror = () => onFail('worker: messaggio illeggibile');
    return w;
  }
  // a fatal error: everything closed (camera, video, workers), the message kept; main.js is told through onfail
  // (review: an error of the worker left the camera on)
  fail(msg) {
    if (this.state === 'off' || this.state === 'error') return;
    this.stop();
    this.state = 'error'; this.msg = msg;
    this._onFail?.(new Error(msg)); this._onFail = null; this._onReady = null;
    this._onResult?.(null); this._onResult = null;
    this.onfail?.(msg);
  }
  // the body landmarker in its own worker, on a 320 px copy of the frame, at most 10 times a second: the hand has
  // priority (earlier test bench: two CPU workers at full rate halved each other)
  startPose() {
    this.stopPose();
    // the elbow is optional: its failure closes only its own worker, the hand goes on
    this.poseWorker = this.makeWorker((m) => this.onPose(m), (msg) => this.onPose({ type: 'error', msg }));
    this.poseWorker.postMessage({ type: 'init', task: 'pose', model: new URL(this.poseModel, location.href).href, delegate: this.delegate });
    this.poseState = 'loading';
  }
  stopPose() {
    this.poseWorker?.terminate(); this.poseWorker = null;
    this.poseState = 'off'; this.poseBusy = false; this.pose = null; this.arm = null;
  }
  onPose(m) {
    if (m.type === 'ready') { this.poseState = 'on'; return; }
    if (m.type === 'error') { this.stopPose(); this.poseState = 'error'; this.poseMsg = m.msg; return; }
    if (m.type !== 'result') return;
    this.poseBusy = false;
    const now = performance.now() / 1000;
    this._pn++; if (now - this._pt0 > 1) { this.poseFps = this._pn / (now - this._pt0); this._pn = 0; this._pt0 = now; }
    this.pose = m.pose ? { ...m.pose, t: now } : null;
  }
  setUseElbow(on) {
    this.useElbow = on; this.armRef = null; this.arm = null;
    if (on && this.state !== 'off' && this.state !== 'error') this.startPose(); else this.stopPose();
  }
  // what the elbow is doing, for the page
  elbowStatus() {
    if (!this.useElbow) return 'off';
    if (this.poseState === 'loading') return 'loading';
    if (this.poseState === 'error') return 'error';
    if (!this.arm) return 'unseen';
    return this.armRef ? 'on' : 'noref';
  }
  // a canvas (or any image source) instead of a video, analysed on demand with analyse(): the synthetic test
  async startStill() {
    this.stop();
    this.worker = this.makeWorker((m) => this.onMessage(m), (msg) => this.fail(msg));
    const ready = new Promise((res, rej) => { this._onReady = res; this._onFail = rej; });
    this.worker.postMessage({ type: 'init', model: new URL(this.model, location.href).href, delegate: this.delegate });
    this.state = 'loading'; await ready;   // rejects if the worker fails, instead of waiting forever
  }
  analyse(image) {
    return new Promise(async (res) => {
      this._onResult = res;
      const bmp = await createImageBitmap(image);
      this.lastTs = Math.max(this.lastTs + 1, Math.round(performance.now()));
      this.busy = true; this.worker.postMessage({ type: 'frame', bitmap: bmp, ts: this.lastTs }, [bmp]);
    });
  }
  stop() {
    this.gen++;                       // a start() still waiting for the camera gives up (see start)
    this.worker?.terminate(); this.worker = null;
    this.stream?.getTracks().forEach((t) => t.stop()); this.stream = null;
    this.source?.remove(); this.source = null;
    this.state = 'off'; this.busy = false; this.present = false; this.hand = null;
    this.angles.clear(); this.filters.clear();
    if (this.wristAuto) { this.wristRef = null; this.armRef = null; }
    this.stopPose();
  }
  onMessage(m) {
    if (m.type === 'ready') { this.state = 'on'; this.msg = `pronto (${m.delegate})`; this.delegateUsed = m.delegate; this._onReady?.(); this._onReady = null; this._onFail = null; return; }
    if (m.type === 'error') { this.fail(`modello della mano: ${m.msg}`); return; }
    if (m.type !== 'result') return;
    this.busy = false; this.ms = m.ms;
    const now = performance.now() / 1000;
    this._n++; if (now - this._t0 > 1) { this.fps = this._n / (now - this._t0); this._n = 0; this._t0 = now; }
    this.hand = m.hand;
    if (m.hand) {
      if (!this.present) {                    // a hand (maybe the other one) came into view
        this.votes = []; this.lockedLeft = undefined; this._seen = 0;
        if (this.wristAuto) { this.wristRef = null; this.armRef = null; }   // an automatic reference is taken again; a calibrated one stays
      }
      this.present = true; this.lastSeen = now; this.update(m.hand, now);
    } else if (now - this.lastSeen > 0.5) this.present = false;
    this._onResult?.(m.hand); this._onResult = null;
  }
  // which hand: the docs say the label assumes a mirrored (selfie) image, but on our unmirrored frames tasks-vision
  // 0.10.14 labelled the model's right hand "Right" (synthetic test, palm and back views). 'auto' trusts the label; the
  // user can force it
  // The label can flip on single frames (synthetic test: 2 of 6 palm views tilted by 35 deg came out "Left"), and a flip
  // mirrors the whole hand: the side is voted over the first 8 frames after the hand appears and then kept
  isLeft(hand) {
    if (this.side === 'left') return true; if (this.side === 'right') return false;
    if (this.lockedLeft !== undefined) return this.lockedLeft;
    this.votes.push(hand.side === 'Left');
    if (this.votes.length >= 8) this.lockedLeft = this.votes.filter(Boolean).length > this.votes.length / 2;
    return hand.side === 'Left';
  }
  update(hand, now) {
    const left = this.isLeft(hand);
    this.handIsLeft = left;
    const world = hand.world.map((p) => (left ? [-p[0], p[1], p[2]] : p));   // a left hand mirrored is a right hand
    const dt = this._tPrev ? now - this._tPrev : 0; this._tPrev = now;
    const chains = this.ik.solve(world);
    this.err = 0;
    for (const c of chains) {
      this.err = Math.max(this.err, c.err);
      c.ids.forEach((j, k) => {
        const raw = this.calibrated(j, c.theta[k]);
        this.raw.set(j, c.theta[k]);
        let f = this.filters.get(j); if (!f) { f = new OneEuro(); this.filters.set(j, f); }
        this.angles.set(j, f.filter(raw, dt));
      });
    }
    this.updateWrist(world, dt, hand, left);
  }
  // Wrist: the world points turn with the hand relative to the camera. The palm's rotation from a reference taken with
  // the wrist straight is the wrist's (and the forearm's pronation), once the forearm's own rotation since then is
  // taken out. With the elbow in view the forearm comes from the body landmarker (pickArm, forearmInverse); without
  // it the forearm is assumed still and moving the whole arm reads as wrist movement. The reference is
  // "Calibra aperta", or, until then, the 6th frame after the hand appears.
  updateWrist(world, dt, hand, left) {
    const ax = palmAxes(world[0], world[5], world[9], world[17]);
    this.lastAxes = ax; this._seen = (this._seen ?? 0) + 1;
    // forearm now: the latest body result if recent, lightly smoothed (the body landmarks are noisier than the hand's)
    const now = performance.now() / 1000;
    const arm = this.useElbow && this.pose && now - this.pose.t < 0.4 ? pickArm(this.pose, hand.image[0], left) : null;
    if (!arm) this.arm = null;
    else if (!this.arm) this.arm = arm;
    else {
      const mix = (p, q) => norm(p.map((v, i) => 0.5 * v + 0.5 * q[i]));
      this.arm = { a: mix(this.arm.a, arm.a), n: arm.n && this.arm.n ? mix(this.arm.n, arm.n) : arm.n, bend: 0.5 * (this.arm.bend + arm.bend), img: arm.img };
    }
    if (!this.followWrist) return;
    // automatic reference; taken again once if the elbow shows up after it (the body model loads in parallel)
    if ((!this.wristRef && this._seen >= 6) || (this.wristAuto && !this.armRef && this.arm)) { this.wristRef = ax; this.armRef = this.arm; this.wristAuto = true; }
    if (!this.wristRef) return;
    let axr = ax;
    if (this.armRef && this.arm) { const f = forearmInverse(this.armRef, this.arm); axr = ax.map(f.inv); this.forearm = f; }
    else this.forearm = null;
    const R = this.wristRef, H = axr.map((a) => [dot(R[0], a), dot(R[1], a), dot(R[2], a)]);
    const w = this.ik.solveWrist(H);
    w.ids.forEach((j, k) => {
      let f = this.filters.get(j); if (!f) { f = new OneEuro(1.0, 0.4); this.filters.set(j, f); }
      this.angles.set(j, f.filter(w.theta[k], dt));
    });
  }
  setFollowWrist(on) {
    this.followWrist = on;
    if (!on) for (const j of this.ik.wrist.ids) { this.angles.delete(j); this.filters.delete(j); }
  }
  // calibration, two points per flexion joint: the hand open and flat -> 0, a closed fist -> the model's fist angles.
  // MediaPipe's depth flattens strong flexion (synthetic test: about -15 to -20 deg on average), the fist fixes the scale
  // Per joint: angle = target_open + (raw - raw_open) * gain (fingers: open target 0). MediaPipe flattens the thumb
  // most (synthetic test: MP bend read 20-26 deg for a true 11-40, IP 20-36 for 1-49), but calibrating it did not help
  // (main.js, CAL_RE)
  calibrateOpen(target) {               // target: Map joint id -> open angle (rad)
    for (const [j, t] of target) if (this.raw.has(j)) { this.offset.set(j, this.raw.get(j)); this.openT.set(j, t); }
    if (this.lastAxes) { this.wristRef = this.lastAxes; this.armRef = this.arm; this.wristAuto = false; this.ik.wrist.theta.fill(0); }   // and the straight wrist
  }
  calibrateFist(target, maxGain = new Map()) {   // target: Map joint id -> fist angle (rad)
    for (const [j, t] of target) {
      if (!this.raw.has(j) || !this.offset.has(j)) continue;
      const span = this.raw.get(j) - this.offset.get(j), want = t - (this.openT.get(j) ?? 0);
      // same direction and a usable span (> 10 deg each)
      if (Math.abs(span) > 0.17 && Math.abs(want) > 0.17 && Math.sign(span) === Math.sign(want))
        this.gain.set(j, Math.min(maxGain.get(j) ?? 2.5, Math.max(0.7, want / span)));
    }
  }
  clearCalibration() { this.offset.clear(); this.gain.clear(); this.openT.clear(); }
  calibrated(j, raw) {
    if (!this.offset.has(j)) return raw;
    return (this.openT.get(j) ?? 0) + (raw - this.offset.get(j)) * (this.gain.get(j) ?? 1);
  }
  // called every animation frame: send the next frame when the worker is free (one in flight; the earlier test bench measured that
  // re-sending as soon as a result arrives saturates the CPU)
  step() {
    const v = this.source;
    if (!v || v.readyState < 2 || !v.videoWidth) return;
    const now = performance.now() / 1000;
    if (this.poseState === 'on' && !this.poseBusy && now - this.lastPoseSend >= 0.1) {
      this.poseBusy = true; this.lastPoseSend = now;
      createImageBitmap(v, { resizeWidth: 320, resizeHeight: Math.round(320 * v.videoHeight / v.videoWidth) }).then((bmp) => {
        if (!this.poseWorker) { bmp.close(); return; }
        this.poseTs = Math.max(this.poseTs + 1, Math.round(performance.now()));
        this.poseWorker.postMessage({ type: 'frame', bitmap: bmp, ts: this.poseTs }, [bmp]);
      }).catch(() => (this.poseBusy = false));
    }
    if (this.state !== 'on' || this.busy) return;
    this.busy = true;
    createImageBitmap(v).then((bmp) => {
      if (!this.worker) { bmp.close(); return; }
      this.lastTs = Math.max(this.lastTs + 1, Math.round(performance.now()));
      this.worker.postMessage({ type: 'frame', bitmap: bmp, ts: this.lastTs }, [bmp]);
    }).catch(() => (this.busy = false));
  }
  // preview: the camera image (mirrored like a mirror for the webcam) with the 21 points
  draw(canvas) {
    const v = this.source, ctx = canvas.getContext('2d'), W = canvas.width, H = canvas.height;
    ctx.fillStyle = '#0d0f13'; ctx.fillRect(0, 0, W, H);
    if (!v || !v.videoWidth) return;
    const s = Math.min(W / v.videoWidth, H / v.videoHeight), w = v.videoWidth * s, h = v.videoHeight * s, ox = (W - w) / 2, oy = (H - h) / 2;
    ctx.save();
    if (this.mirror) { ctx.translate(W, 0); ctx.scale(-1, 1); }
    ctx.drawImage(v, ox, oy, w, h);
    if (this.hand && this.present) {
      const P = this.hand.image.map((p) => [ox + p[0] * w, oy + p[1] * h]);
      ctx.strokeStyle = '#f2b33d'; ctx.lineWidth = 2; ctx.beginPath();
      for (const [a, b] of HAND_LINKS) { ctx.moveTo(...P[a]); ctx.lineTo(...P[b]); }
      ctx.stroke(); ctx.fillStyle = '#ff4a2a';
      for (const p of P) { ctx.beginPath(); ctx.arc(p[0], p[1], 2.5, 0, 7); ctx.fill(); }
    }
    if (this.arm?.img) {                                    // shoulder - elbow - wrist used for the forearm
      const P = this.arm.img.map((p) => [ox + p[0] * w, oy + p[1] * h]);
      ctx.strokeStyle = '#5ab0ff'; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(...P[0]); ctx.lineTo(...P[1]); ctx.lineTo(...P[2]); ctx.stroke();
      ctx.fillStyle = '#5ab0ff'; for (const p of P) { ctx.beginPath(); ctx.arc(p[0], p[1], 4, 0, 7); ctx.fill(); }
    }
    ctx.restore();
  }
}
