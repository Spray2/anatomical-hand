// Muscle fatigue coupled to blood flow. MIT © Fabrizio Venditti.
//
// Each muscle's pool of motor units is split in three compartments (3CC-r: Xia & Frey-Law 2008; Frey-Law, Looft &
// Heitsman 2012, J Biomech 45:1803, doi:10.1016/j.jbiomech.2012.04.018; Looft, Herkert & Frey-Law 2018, J Biomech
// 77:16, doi:10.1016/j.jbiomech.2018.06.005): active MA, resting MR, fatigued MF, fractions of the pool summing to 1.
//   dMA = C - F·MA,  dMR = -C + Reff·MF,  dMF = F·MA - Reff·MF
//   C = L·(TL - MA) if MA < TL and MR > TL - MA;  L·MR if MA < TL and MR <= TL - MA;  L·(TL - MA) if MA >= TL
// TL is the activation the muscle is asked for (fraction of its maximum). The force it can give is 1 - MF.
// Hand/grip values (Frey-Law 2012, table 1): F = 0.00980 /s, R = 0.00064 /s; L = 10 /s; at rest (TL ~ 0) recovery is
// r = 30 times faster (Looft 2018, hand), which the authors attribute to re-perfusion and post-contraction hyperaemia.
//
// Blood (our coupling: no published 3CC model ties its rates to measured flow):
//  - recovery needs flow: Reff = R · s (· r at rest), s = the muscle's blood supply / its resting supply, capped at
//    2.5. With an occluding cuff kept on there is no recovery (no phosphocreatine resynthesis, Quistorff 1993; peripheral
//    fatigue stays 83 % with occluded recovery, Broxterman 2015, J Physiol 593:4043); after release the hyperaemic
//    flow (s > 1) speeds it up (faster recovery for 3.5 min, Pitcher & Miles 1997);
//  - F does not change: with and without occlusion fatigue curves are the same until force falls below ~60 % of max
//    (Royce 1958); without recovery the plateau is lost and force keeps falling, as observed;
//  - the muscle's own contraction squeezes its vessels (flow stops at ~50-64 % MVC, Sadamoto 1983; ~64 % handgrip,
//    Barnes 1980): not added on top, because the fitted F and R already come from contractions with that occlusion.
//  - nerves under an occluding upper-arm cuff stop conducting: motor response lost at 46 ± 6 min, sensory at 30 ± 5
//    min (Hofmeijer 2013, PLoS ONE 8:e67113); after release responses come back within minutes (conduction velocity
//    normal after 12-25 min, Stöhr 1981). Motor ceiling 1 until 30 min of ischaemia, 0 at 46 min; the ischaemic time
//    decays with 5 min time constant once flow returns. Sensation is not modelled.
export const FATIGUE = {
  F: 0.0098, R: 0.00064, L: 10, r: 30,
  restTL: 0.02,            // below this activation the muscle counts as resting (r applies)
  sMax: 2.5,               // supply cap (hyperaemia)
  nerveOn: 1800, nerveOff: 2760, nerveTau: 300,   // s of ischaemia: motor ceiling starts falling / reaches 0; recovery
  nerveIschS: 0.3,         // nerve-level supply below which the ischaemic clock runs at full speed
};

export class Fatigue {
  constructor(n, P = FATIGUE) {
    this.P = P; this.n = n;
    this.MA = new Float64Array(n); this.MR = new Float64Array(n); this.MF = new Float64Array(n);
    this.reset();
  }
  reset() { this.MA.fill(0); this.MR.fill(1); this.MF.fill(0); this.isch = 0; this.nerve = 1; }
  // TL: asked activation per muscle; s: blood supply per muscle (1 = rest); sNerve: supply where the nerves run
  step(TL, s, sNerve, dt) {
    const P = this.P, MA = this.MA, MR = this.MR, MF = this.MF;
    const nsub = Math.max(1, Math.ceil(dt * P.L / 0.1)), h = dt / nsub;   // explicit Euler, L·h <= 0.1
    for (let i = 0; i < this.n; i++) {
      const tl = Math.max(0, Math.min(1, TL[i])), si = Math.max(0, Math.min(P.sMax, s[i]));
      const Reff = P.R * si * (tl < P.restTL ? P.r : 1);
      for (let k = 0; k < nsub; k++) {
        let C;
        if (MA[i] < tl) C = MR[i] > tl - MA[i] ? P.L * (tl - MA[i]) : P.L * MR[i];
        else C = P.L * (tl - MA[i]);
        const dA = C - P.F * MA[i], dR = -C + Reff * MF[i], dF = P.F * MA[i] - Reff * MF[i];
        MA[i] = Math.max(0, MA[i] + h * dA); MR[i] = Math.max(0, MR[i] + h * dR); MF[i] = Math.max(0, MF[i] + h * dF);
        const sum = MA[i] + MR[i] + MF[i]; MA[i] /= sum; MR[i] /= sum; MF[i] /= sum;
      }
    }
    // ischaemic nerve block (minutes): the clock runs while the nerve-level supply is low, and decays when it returns
    const lack = Math.max(0, Math.min(1, 1 - sNerve / P.nerveIschS));
    this.isch = lack > 0 ? this.isch + dt * lack : this.isch * Math.exp(-dt / P.nerveTau);
    this.nerve = Math.max(0, Math.min(1, 1 - (this.isch - P.nerveOn) / (P.nerveOff - P.nerveOn)));
  }
  // force the muscle can give now, fraction of its maximum
  avail(i) { return (1 - this.MF[i]) * this.nerve; }
}

// which blood supply feeds each muscle: the forearm muscles (extrinsic) are fed by the radial and ulnar arteries above
// the cuff level; the thenar muscles by the thenar bed; adductor, interossei and lumbricals by the palm bed
export function supplyGroup(name) {
  if (/^(OP|APB|FPB)$/.test(name)) return 'thenar';
  if (/^(ADP|RI\d|UI_UB|LU_RB)/.test(name)) return 'palm';
  return 'forearm';
}
