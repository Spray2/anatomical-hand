// Reads a Standard MIDI File (formats 0 and 1): ArrayBuffer -> { title, tracks: [{ name, notes }], beats, per, metre }, with each note
// { midi, t, dur, vel } in seconds and 0..1. Tempo changes are followed; drums (channel 10) are left out.
// Throws an Error with a message in Italian (shown in the page) when the file cannot be read.
export function parseMidi(buffer) {
  const d = new DataView(buffer), text = (a, n) => String.fromCharCode(...new Uint8Array(buffer, a, n));
  if (d.byteLength < 14 || text(0, 4) !== 'MThd') throw new Error('non è un file MIDI');
  const format = d.getUint16(8), count = d.getUint16(10), division = d.getUint16(12);
  if (format > 1) throw new Error('file MIDI di formato 2, non previsto');
  const tempo = [], metre = [], raw = []; let p = 8 + d.getUint32(4), title = '';
  for (let k = 0; k < count && p + 8 <= d.byteLength; k++) {
    const id = text(p, 4), end = Math.min(p + 8 + d.getUint32(p + 4), d.byteLength); p += 8;
    if (id !== 'MTrk') { p = end; k--; continue; }                // unknown chunks are skipped, as the standard asks
    const byte = () => { if (p >= end) throw new Error('file MIDI interrotto o rovinato'); return d.getUint8(p++); };
    const size = () => { let v = 0, b; do { b = byte(); v = v * 128 + (b & 127); } while (b & 128); return v; };
    const open = new Map(), byChannel = new Map(); let tick = 0, status = 0, name = '';
    const close = (key) => { const n = open.get(key)?.shift(); if (n) n.off = tick; };
    while (p < end) {
      tick += size(); let b = byte();
      if (b === 0xff) {
        const type = byte(), n = size(), a = p; p += n; if (p > end) throw new Error('file MIDI interrotto o rovinato');
        if (type === 0x51 && n === 3) tempo.push({ tick, us: (d.getUint8(a) << 16) | d.getUint16(a + 1) });
        else if (type === 0x58 && n >= 2) metre.push({ tick, num: d.getUint8(a), den: 2 ** d.getUint8(a + 1) });
        else if (type === 0x03 && !name) name = new TextDecoder().decode(new Uint8Array(buffer, a, n)).trim();
        else if (type === 0x2f) break;
        continue;
      }
      if (b === 0xf0 || b === 0xf7) { p += size(); continue; }
      if (b & 128) { status = b; b = byte(); } else if (!status) throw new Error('file MIDI rovinato');
      const kind = status >> 4, ch = status & 15, v = kind === 12 || kind === 13 ? 0 : byte(), key = ch * 128 + b;
      if (ch === 9) continue;
      if (kind === 9 && v > 0) {
        const n = { midi: b, on: tick, off: null, vel: v / 127 };
        if (!open.has(key)) open.set(key, []); open.get(key).push(n);
        if (!byChannel.has(ch)) byChannel.set(ch, []); byChannel.get(ch).push(n);
      } else if (kind === 8 || kind === 9) close(key);
    }
    for (const list of open.values()) for (const n of list) n.off ??= tick;
    p = end; if (k === 0) title = name;
    for (const notes of byChannel.values()) raw.push({ name, notes });
  }
  // ticks -> seconds
  let sec;
  if (division & 0x8000) { const fps = 256 - (division >> 8), per = (fps === 29 ? 29.97 : fps) * (division & 255); sec = (t) => t / per; }
  else {
    const map = [{ tick: 0, us: 500000, t: 0 }];
    for (const c of tempo.sort((a, b) => a.tick - b.tick)) { const a = map.at(-1); map.push({ ...c, t: a.t + (c.tick - a.tick) * a.us / 1e6 / division }); }
    sec = (t) => { let i = map.length - 1; while (map[i].tick > t) i--; return map[i].t + (t - map[i].tick) * map[i].us / 1e6 / division; };
  }
  const tracks = raw.map(({ name, notes }) => ({ name, notes: notes.map((n) => ({ midi: n.midi, t: sec(n.on), dur: Math.max(0.03, sec(n.off) - sec(n.on)), vel: n.vel })).sort((a, b) => a.t - b.t || a.midi - b.midi) }));
  if (!tracks.length) throw new Error('il file non contiene note');
  // beats (of the time signature; 4/4 when the file does not say): { t, i } with i = place in the bar
  const lastTick = Math.max(...raw.flatMap((k) => k.notes.map((n) => n.off))), signs = metre.sort((a, b) => a.tick - b.tick); if (!signs.length || signs[0].tick > 0) signs.unshift({ tick: 0, num: 4, den: 4 });
  const beats = []; if (!(division & 0x8000)) signs.forEach((m, k) => { const to = signs[k + 1]?.tick ?? lastTick; for (let i = 0, x = m.tick; x < to && beats.length < 20000; i++, x = m.tick + i * division * 4 / m.den) beats.push({ t: sec(x), i: i % m.num }); });
  return { title, tracks, beats, per: signs.at(-1).num, metre: `${signs.at(-1).num}/${signs.at(-1).den}` };
}
