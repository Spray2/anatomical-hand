// Piano action: turns the motion of a key (MuJoCo hinge) into a hammer blow and a damper.
// The hammer is thrown, not pressed: it follows the key at RATIO times its speed until let-off, then flies free over the
// last LETOFF metres against gravity. So loudness comes only from the key speed at let-off, and a key pressed too slowly
// reaches the bottom without a sound, as on a real piano.
export const RATIO = 5;            // hammer speed / key speed (Askenfelt & Jansson, KTH: "about five times")
export const BLOW = 0.047;         // m, hammer travel to the string: ESTIMATE, usual grand regulation
export const LETOFF = 0.0015;      // m, hammer-string distance at let-off: ESTIMATE, usual regulation (0.75-2 mm)
const G = 9.81;

export class Action {
  // keys: keys.json; adr(midi) -> {q, v}: addresses of the key joint in qpos / qvel
  constructor(cfg, adr) {
    this.dip = cfg.dip;
    this.keys = cfg.keys.map((k) => ({ ...k, ...adr(k.midi), armed: true, damped: true, prev: 0 }));
    this.sLet = (BLOW - LETOFF) / RATIO;                          // key depth at let-off, at the front (9.1 mm)
    this.sDamp = 0.5 * this.dip;                                  // the damper leaves the string about half way
    this.sRearm = 0.6 * this.dip;                                 // double escapement: repeats without a full return
    this.silent = 0;
  }
  // after every mj_step; emit({type:'strike', midi, t, v}) or ({type:'damp', midi, t})
  step(time, dt, qpos, qvel, emit) {
    for (const k of this.keys) {
      const s = qpos[k.q] * k.lever, v = qvel[k.v] * k.lever;     // depth and speed at the key front
      if (k.armed && s >= this.sLet) {
        k.armed = false;
        const back = v > 1e-6 ? Math.min((s - this.sLet) / v, dt) : 0;
        const vh = RATIO * v, vs2 = vh * vh - 2 * G * LETOFF;      // speed left at the string
        if (vh > 0 && vs2 > 0) emit({ type: 'strike', midi: k.midi, t: time - back + LETOFF / (0.5 * (vh + Math.sqrt(vs2))), v: Math.sqrt(vs2) });
        else this.silent++;
      } else if (!k.armed && s < this.sRearm) k.armed = true;
      if (k.damped && s > this.sDamp) k.damped = false;
      else if (!k.damped && s < this.sDamp * 0.9) { k.damped = true; emit({ type: 'damp', midi: k.midi, t: time }); }
    }
  }
  reset() { for (const k of this.keys) { k.armed = k.damped = true; } this.silent = 0; }
}
