/* Fragmented MP4 from H.264 access units, for Media Source Extensions.

rainbow_web sends the camera as H.264 access units (Annex B, baseline, SPS and
PPS before every keyframe). WebCodecs could decode them directly, but browsers
offer it only on HTTPS or localhost; MSE works over plain HTTP, and takes MP4.
This wraps each access unit in one fragment (moof + mdat, one sample), after an
init segment (ftyp + moov) built from the stream's SPS and PPS.

  const mux = new Fmp4();
  mux.push(unit, timeMs) -> {init, codec, fragment, key} or null (waits for a keyframe)
*/
'use strict';

(function (root) {
  const TIMESCALE = 90000;

  function box(type, ...parts) {
    let size = 8;
    for (const p of parts) size += p.length;
    const out = new Uint8Array(size);
    const dv = new DataView(out.buffer);
    dv.setUint32(0, size);
    for (let i = 0; i < 4; i++) out[4 + i] = type.charCodeAt(i);
    let at = 8;
    for (const p of parts) { out.set(p, at); at += p.length; }
    return out;
  }

  // big-endian fields: [bits, value] pairs -> bytes (bits 8, 16, 24 or 32)
  function fields(...list) {
    let n = 0;
    for (const [bits] of list) n += bits / 8;
    const out = new Uint8Array(n);
    let at = 0;
    for (const [bits, v] of list) {
      for (let b = bits - 8; b >= 0; b -= 8) out[at++] = (v / 2 ** b) & 0xff;
    }
    return out;
  }

  const zeros = (n) => new Uint8Array(n);

  // NAL units of an Annex B access unit (start codes stripped)
  function nalUnits(bytes) {
    const starts = [];
    for (let i = 0; i + 2 < bytes.length; i++) {
      if (bytes[i] === 0 && bytes[i + 1] === 0 && bytes[i + 2] === 1) {
        starts.push(i + 3);
        i += 2;
      }
    }
    const units = [];
    for (let k = 0; k < starts.length; k++) {
      let end = k + 1 < starts.length ? starts[k + 1] - 3 : bytes.length;
      while (end > starts[k] && bytes[end - 1] === 0) end--;   // 4-byte start code / trailing zeros
      if (end > starts[k]) units.push(bytes.subarray(starts[k], end));
    }
    return units;
  }

  // width and height from an SPS (baseline/main: no chroma_format_idc etc.)
  function spsSize(sps) {
    const data = [];
    for (let i = 1; i < sps.length; i++) {     // drop emulation prevention bytes
      if (i > 2 && sps[i] === 3 && sps[i - 1] === 0 && sps[i - 2] === 0) continue;
      data.push(sps[i]);
    }
    let pos = 24;       // bits: after profile, constraints and level
    const bit = () => { const b = (data[pos >> 3] >> (7 - (pos & 7))) & 1; pos++; return b; };
    const bits = (n) => { let v = 0; for (let i = 0; i < n; i++) v = v * 2 + bit(); return v; };
    const ue = () => { let z = 0; while (bit() === 0 && z < 32) z++; return 2 ** z - 1 + bits(z); };
    const se = () => { const v = ue(); return v & 1 ? (v + 1) / 2 : -v / 2; };
    const profile = data[0];
    ue();                                       // seq_parameter_set_id
    let chroma = 1;
    if ([100, 110, 122, 244, 44, 83, 86, 118, 128, 138, 139, 134, 135].includes(profile)) {
      chroma = ue();
      if (chroma === 3) bit();
      ue(); ue(); bit();
      if (bit()) {                              // seq_scaling_matrix_present_flag
        for (let i = 0; i < (chroma !== 3 ? 8 : 12); i++) {
          if (bit()) {
            let last = 8, next = 8;
            for (let j = 0; j < (i < 6 ? 16 : 64); j++) {
              if (next !== 0) next = (last + se() + 256) % 256;
              last = next === 0 ? last : next;
            }
          }
        }
      }
    }
    ue();                                       // log2_max_frame_num_minus4
    const pocType = ue();
    if (pocType === 0) ue();
    else if (pocType === 1) {
      bit(); se(); se();
      const n = ue();
      for (let i = 0; i < n; i++) se();
    }
    ue(); bit();                                // max_num_ref_frames, gaps
    const wMbs = ue() + 1, hMapUnits = ue() + 1;
    const frameMbsOnly = bit();
    if (!frameMbsOnly) bit();
    bit();                                      // direct_8x8_inference_flag
    let cl = 0, cr = 0, ct = 0, cb = 0;
    if (bit()) { cl = ue(); cr = ue(); ct = ue(); cb = ue(); }
    const cropX = chroma === 0 ? 1 : 2, cropY = (chroma === 1 ? 2 : 1) * (2 - frameMbsOnly);
    return {
      width: wMbs * 16 - (cl + cr) * cropX,
      height: hMapUnits * 16 * (2 - frameMbsOnly) - (ct + cb) * cropY,
    };
  }

  const hex2 = (v) => v.toString(16).padStart(2, '0');

  function initSegment(sps, pps, width, height) {
    const ftyp = box('ftyp', new TextEncoder().encode('isom'), fields([32, 512]),
      new TextEncoder().encode('isomiso5avc1mp41'));
    const mvhd = box('mvhd', fields([32, 0], [32, 0], [32, 0], [32, TIMESCALE], [32, 0],
      [32, 0x00010000], [16, 0x0100], [16, 0]), zeros(8),
    fields([32, 0x00010000], [32, 0], [32, 0], [32, 0], [32, 0x00010000], [32, 0],
      [32, 0], [32, 0], [32, 0x40000000]), zeros(24), fields([32, 2]));
    const matrix = fields([32, 0x00010000], [32, 0], [32, 0], [32, 0], [32, 0x00010000], [32, 0],
      [32, 0], [32, 0], [32, 0x40000000]);
    const tkhd = box('tkhd', fields([32, 3], [32, 0], [32, 0], [32, 1], [32, 0], [32, 0]),
      zeros(8), fields([16, 0], [16, 0], [16, 0], [16, 0]), matrix,
      fields([32, width * 65536], [32, height * 65536]));
    const mdhd = box('mdhd', fields([32, 0], [32, 0], [32, 0], [32, TIMESCALE], [32, 0],
      [16, 0x55c4], [16, 0]));
    const hdlr = box('hdlr', fields([32, 0], [32, 0]), new TextEncoder().encode('vide'),
      zeros(12), new TextEncoder().encode('Camera\0'));
    const avcC = box('avcC', fields([8, 1], [8, sps[1]], [8, sps[2]], [8, sps[3]], [8, 0xff],
      [8, 0xe1], [16, sps.length]), sps, fields([8, 1], [16, pps.length]), pps);
    const avc1 = box('avc1', zeros(6), fields([16, 1]), zeros(16),
      fields([16, width], [16, height], [32, 0x00480000], [32, 0x00480000], [32, 0], [16, 1]),
      zeros(32), fields([16, 0x18], [16, 0xffff]), avcC);
    const stsd = box('stsd', fields([32, 0], [32, 1]), avc1);
    const empty = (type) => box(type, fields([32, 0], [32, 0]));
    const stbl = box('stbl', stsd, empty('stts'), empty('stsc'),
      box('stsz', fields([32, 0], [32, 0], [32, 0])), empty('stco'));
    const dinf = box('dinf', box('dref', fields([32, 0], [32, 1]), box('url ', fields([32, 1]))));
    const vmhd = box('vmhd', fields([32, 1], [16, 0], [16, 0], [16, 0], [16, 0]));
    const minf = box('minf', vmhd, dinf, stbl);
    const trak = box('trak', tkhd, box('mdia', mdhd, hdlr, minf));
    const trex = box('trex', fields([32, 0], [32, 1], [32, 1], [32, 0], [32, 0], [32, 0]));
    const moov = box('moov', mvhd, trak, box('mvex', trex));
    const out = new Uint8Array(ftyp.length + moov.length);
    out.set(ftyp, 0);
    out.set(moov, ftyp.length);
    return out;
  }

  function fragment(seq, time, duration, key, samples) {
    let size = 0;
    for (const s of samples) size += 4 + s.length;
    // sample flags: keyframe = depends on nothing; else depends on others, non-sync
    const flags = key ? 0x02000000 : 0x01010000;
    const trunFields = () => fields([32, 0x00000701], [32, 1], [32, 0],
      [32, duration], [32, size], [32, flags]);
    const tfdt = box('tfdt', fields([32, 0x01000000], [32, Math.floor(time / 2 ** 32)],
      [32, time >>> 0]));
    const tfhd = box('tfhd', fields([32, 0x00020000], [32, 1]));    // default-base-is-moof
    const mfhd = box('mfhd', fields([32, 0], [32, seq]));
    let trun = box('trun', trunFields());
    let moof = box('moof', mfhd, box('traf', tfhd, tfdt, trun));
    // data offset: from the start of moof to the first sample byte in mdat
    const offset = moof.length + 8;
    const dv = new DataView(trun.buffer);
    dv.setUint32(16, offset);
    moof = box('moof', mfhd, box('traf', tfhd, tfdt, trun));
    const mdat = new Uint8Array(8 + size);
    new DataView(mdat.buffer).setUint32(0, 8 + size);
    mdat.set([0x6d, 0x64, 0x61, 0x74], 4);
    let at = 8;
    for (const s of samples) {
      new DataView(mdat.buffer).setUint32(at, s.length);
      mdat.set(s, at + 4);
      at += 4 + s.length;
    }
    const out = new Uint8Array(moof.length + mdat.length);
    out.set(moof, 0);
    out.set(mdat, moof.length);
    return out;
  }

  class Fmp4 {
    constructor() { this.reset(); }

    reset() {
      this.sps = null;
      this.seq = 0;
      this.t0 = null;
      this.last = null;      // media time (90 kHz) of the last fragment
      this.duration = TIMESCALE / 15;
    }

    // unit: Uint8Array (one access unit); timeMs: its arrival time
    push(unit, timeMs) {
      const nals = nalUnits(unit);
      let sps = null, pps = null, key = false;
      const samples = [];
      for (const n of nals) {
        const type = n[0] & 0x1f;
        if (type === 7) sps = n;
        else if (type === 8) pps = n;
        else if (type === 9) continue;          // access unit delimiter
        else {
          if (type === 5) key = true;
          samples.push(n);
        }
      }
      if (!samples.length) return null;
      let init = null, codec = null;
      if (key && sps && pps && !(this.sps && equal(sps, this.sps))) {
        const { width, height } = spsSize(sps);
        this.sps = sps.slice();
        init = initSegment(sps, pps, width, height);
        codec = 'avc1.' + hex2(sps[1]) + hex2(sps[2]) + hex2(sps[3]);
      }
      if (!this.sps) return null;               // nothing before the first keyframe
      // media time from the arrival time: the picture plays at the robot's pace
      if (this.t0 === null) this.t0 = timeMs;
      let time = Math.round((timeMs - this.t0) * TIMESCALE / 1000);
      if (this.last !== null) {
        if (time <= this.last) time = this.last + 1;
        this.duration = Math.min(TIMESCALE / 2, time - this.last);
      }
      this.last = time;
      const frag = fragment(++this.seq, time, this.duration, key, samples);
      return { init, codec, fragment: frag, key, time: time / TIMESCALE };
    }
  }

  function equal(a, b) {
    if (a.length !== b.length) return false;
    for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
    return true;
  }

  Fmp4.spsSize = spsSize;
  Fmp4.nalUnits = nalUnits;
  if (typeof module !== 'undefined') module.exports = Fmp4;
  else root.Fmp4 = Fmp4;
})(this);
