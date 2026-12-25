// Audio thread: the string model of sound.js, fed with hammer blows and damper events timed on the audio clock.
import { PianoSound } from './sound.js';
class Piano extends AudioWorkletProcessor {
  constructor() { super(); this.P = new PianoSound(sampleRate); this.ev = []; this.port.onmessage = ({ data }) => { if (data === 'stop') { this.ev = []; this.P = new PianoSound(sampleRate); } else { this.ev.push(...data); this.ev.sort((a, b) => a.at - b.at); } }; }
  process(_, [out]) {
    const l = out[0], r = out[1] ?? out[0], n = l.length; let at = 0;
    while (this.ev.length && this.ev[0].at < currentTime + n / sampleRate) {
      const e = this.ev.shift(), k = Math.max(at, Math.min(n - 1, Math.round((e.at - currentTime) * sampleRate)));
      if (k > at) this.P.render(l, r, at, k - at, 0.035); at = k;
      if (e.type === 'strike') this.P.strike(e.midi, e.v); else this.P.damp(e.midi);
    }
    this.P.render(l, r, at, n - at, 0.035);
    return true;
  }
}
registerProcessor('piano', Piano);
