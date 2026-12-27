// Dynamic target-path builder for generated robot-sort films. Frames are 30 fps
// ticks, targets are cup poses { x, y, z, yaw } solved later by the FR3 IK.

export const GEN_FPS = 30;
export const HARD_FRAME_CAP = 1500;

export const EASES = {
  linear: (s) => s,
  sine: (s) => -(Math.cos(Math.PI * s) - 1) / 2,
  cubic: (s) => (s < 0.5 ? 4 * s * s * s : 1 - (-2 * s + 2) ** 3 / 2),
  in: (s) => s * s,
  out: (s) => 1 - (1 - s) ** 3,
  inCubic: (s) => s ** 3,
  outCubic: (s) => 1 - (1 - s) ** 3,
  sineOut: (s) => Math.sin((Math.PI / 2) * s),
  sineIn: (s) => 1 - Math.cos((Math.PI / 2) * s),
};

// Peak noise weights (metres / radians) before the noiseAt() unit signal.
export const NOISE = {
  strong: { xy: 0.0080, y: 0.0055, yaw: 0.044 },
  med: { xy: 0.0052, y: 0.0042, yaw: 0.030 },
  low: { xy: 0.0030, y: 0.0026, yaw: 0.017 },
  tiny: { xy: 0.0012, y: 0.0010, yaw: 0.007 },
  rear: { xy: 0.0032, y: 0.0022, yaw: 0.032 },
};

function h01(seed, k) {
  let x = (Math.imul(seed | 0, 374761393) + Math.imul(k | 0, 668265263)) | 0;
  x = Math.imul(x ^ (x >>> 13), 1274126177);
  x = (x ^ (x >>> 16)) >>> 0;
  return x / 4294967296;
}

export function mulberry32(a) {
  return () => {
    a |= 0; a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function hashString(str) {
  let h = 2166136261 >>> 0;
  for (let i = 0; i < str.length; i++) { h ^= str.charCodeAt(i); h = Math.imul(h, 16777619); }
  return h >>> 0;
}

// Deterministic "policy output": low-frequency drift plus action blocks held
// for 2 or 3 frames at 30 fps, which reads as 10-15 Hz servo corrections.
export function noiseAt(side, f, seed = 1, gain = 1) {
  const sd = ((side === 'L' ? 1103 : 4721) + (seed | 0) * 97) | 0;
  const ph = (side === 'L' ? 0.35 : 2.2) + (seed % 13) * 0.23;
  const low = {
    x: 0.58 * Math.sin(f * 0.19 + ph) + 0.40 * Math.sin(f * 0.31 + 1.7 + ph),
    y: 0.58 * Math.sin(f * 0.23 + 0.8 + ph) + 0.40 * Math.cos(f * 0.37 + ph),
    z: 0.58 * Math.cos(f * 0.17 + 0.2 + ph) + 0.40 * Math.sin(f * 0.29 + 2.2 + ph),
    yaw: 0.56 * Math.sin(f * 0.21 + 1.1 + ph) + 0.44 * Math.cos(f * 0.13 + 0.6 + ph),
  };
  const b2 = Math.floor(f / 2), b3 = Math.floor(f / 3);
  const chat = {
    x: 0.74 * (h01(sd + 1, b2) * 2 - 1) + 0.36 * (h01(sd + 2, b3 + 4000) * 2 - 1),
    y: 0.74 * (h01(sd + 3, b2 + 8000) * 2 - 1) + 0.36 * (h01(sd + 4, b3 + 12000) * 2 - 1),
    z: 0.74 * (h01(sd + 5, b2 + 16000) * 2 - 1) + 0.36 * (h01(sd + 6, b3 + 20000) * 2 - 1),
    yaw: 0.70 * (h01(sd + 7, b2 + 24000) * 2 - 1) + 0.40 * (h01(sd + 8, b3 + 28000) * 2 - 1),
  };
  const g = gain;
  return {
    x: g * (0.55 * low.x + 0.68 * chat.x),
    y: g * (0.55 * low.y + 0.68 * chat.y),
    z: g * (0.55 * low.z + 0.68 * chat.z),
    yaw: g * (0.55 * low.yaw + 0.68 * chat.yaw),
  };
}

function envelope(kind, s) {
  if (!kind || kind === 'hill') return Math.sin(Math.PI * s) ** 2;
  if (kind === 'peak') return Math.sin(Math.PI * s);
  if (kind === 'in') return s * s;
  if (kind === 'out') return 1 - (1 - s) ** 2;
  if (kind === 'flat') return 1;
  return Math.sin(Math.PI * s) ** 2;
}

export class ArmBuilder {
  constructor({ side, frameCount, startPose, seed = 1, noiseGain = 1, tempo = 1 }) {
    this.side = side;
    this.frameCount = frameCount; // may be 0/null -> dynamic
    this.f = 0;
    this.pose = { ...startPose };
    this.segs = [];
    this.vac = [];
    this.cycles = [];
    this.cur = null;
    this.cycleIndex = -1;
    this.phase = 'parkStart';
    this.contactWindows = [];
    this.beats = [];
    this.letterLinks = {};
    this.finishFrame = null;
    this.seed = seed;
    this.noiseGain = noiseGain;
    this.tempo = tempo; // scales move durations only (contact holds stay locked)
  }

  _add(seg) {
    seg.f0 = this.f;
    seg.f1 = this.f + seg.frames;
    seg.phase = this.phase;
    seg.cycleIndex = this.cycleIndex;
    this.f = seg.f1;
    if (this.f > HARD_FRAME_CAP) throw new Error(`timeline overflow: ${this.side} > ${HARD_FRAME_CAP} frames`);
    if (this.frameCount && this.f > this.frameCount) throw new Error(`timeline overflow: ${this.side} > ${this.frameCount} frames`);
    this.segs.push(seg);
    return seg;
  }

  hold(frames, opts = {}) {
    if (!(Number.isInteger(frames) && frames > 0)) throw new Error(`hold: bad frames ${frames}`);
    const p = { ...this.pose };
    this._add({ kind: 'hold', frames, from: p, to: p, noise: opts.noise || 0, env: opts.env || 'hill', tag: opts.tag || null });
  }

  go(frames, to, opts = {}) {
    if (!(Number.isInteger(frames) && frames > 0)) throw new Error(`go: bad frames ${frames}`);
    if (this.tempo !== 1) frames = Math.max(2, Math.round(frames * this.tempo));
    const from = { ...this.pose };
    const seg = {
      kind: 'move', frames, from, to: { ...to },
      ease: opts.ease || 'cubic', ex: opts.ex, ey: opts.ey, ez: opts.ez, eyaw: opts.eyaw,
      arc: opts.arc || [0, 0, 0], yawArc: opts.yawArc || 0,
      noise: opts.noise || 0, env: opts.env || 'hill', tag: opts.tag || null,
    };
    this._add(seg);
    this.pose = { ...to };
  }

  beat(text) {
    this.beats.push({ f: this.f, t: +(this.f / GEN_FPS).toFixed(3), side: this.side, text });
  }

  markPhase(name) {
    this.phase = name;
    if (this.cur) this.cur.phases.push({ name, frame: this.f, t: +(this.f / GEN_FPS).toFixed(3) });
  }

  beginCycle(id, letterId, note = '') {
    this.cur = {
      id, letterId, startFrame: this.f, attachFrame: null, releaseFrame: null, endFrame: null,
      phases: [], attempts: 0, missed: 0, aborted: false,
    };
    this.cycles.push(this.cur);
    this.cycleIndex = this.cycles.length - 1;
    this.markPhase('approach');
    this.beat(`start ${id}${note ? ': ' + note : ''}`);
    return this.cur;
  }

  endCycle() {
    if (!this.cur) throw new Error('endCycle: no active cycle');
    this.cur.endFrame = this.f;
    this.cur = null;
    this.cycleIndex = -1;
    this.phase = 'idle';
  }

  openContact(letterId) {
    const w = { startFrame: this.f, endFrame: null, letterId };
    this.contactWindows.push(w);
    return w;
  }

  closeContact(w) {
    if (w.endFrame === null) w.endFrame = this.f;
  }

  setVac(f, v) {
    if (f >= 0 && f < HARD_FRAME_CAP) this.vac[f] = v;
  }

  vacRamp(f0, f1, v0, v1, ease = 'sine') {
    const e = EASES[ease] || EASES.sine;
    for (let f = Math.round(f0); f <= Math.round(f1); f++) {
      const s = f1 === f0 ? 1 : (f - f0) / (f1 - f0);
      this.setVac(f, v0 + (v1 - v0) * e(Math.min(1, Math.max(0, s))));
    }
  }

  vacHold(f0, f1, v) {
    for (let f = Math.round(f0); f <= Math.round(f1); f++) this.setVac(f, v);
  }

  attachHere(letterId, { holdFrames = 5, rampFrames = 4 } = {}) {
    if (!this.cur) throw new Error('attachHere outside cycle');
    this.markPhase('grip');
    const holdStart = this.f;
    this.hold(holdFrames, { noise: 0 });
    const attachFrame = this.f;
    this.cur.attachFrame = attachFrame;
    this.cur.gripStartFrame = holdStart;
    this.vacRamp(attachFrame - rampFrames, attachFrame, 0, 1, 'sine');
    this.beat(`vacuum seal on ${letterId}`);
    return attachFrame;
  }

  releaseHere(letterId, { holdFrames = 4, rampFrames = 4 } = {}) {
    if (!this.cur || this.cur.attachFrame === null) throw new Error('releaseHere before attach');
    this.hold(1, { noise: 0, tag: 'contact-locked' });
    this.markPhase('release');
    const releaseFrame = this.f;
    this.cur.releaseFrame = releaseFrame;
    this.vacHold(this.cur.attachFrame, releaseFrame, 1);
    this.vacRamp(releaseFrame, releaseFrame + rampFrames, 1, 0, 'sine');
    this.hold(holdFrames, { noise: 0 });
    this.beat(`release ${letterId}`);
    return releaseFrame;
  }

  finishAtPark(parkPose, parkFrames = 12, opts = {}) {
    if (this.cur) throw new Error('finishAtPark inside cycle');
    this.phase = 'park';
    this.beat('park move');
    this.go(parkFrames, parkPose, {
      ease: opts.ease || 'cubic', noise: opts.noise || 0, yawArc: opts.yawArc || 0, arc: opts.arc || [0, 0, 0],
    });
    this.finishFrame = this.f;
    this.phase = 'parkEnd';
  }
}

function ensureVacLength(prog) {
  while (prog.vac.length < prog.frameCount) prog.vac.push(0);
  if (prog.vac.length > prog.frameCount) prog.vac.length = prog.frameCount;
}

// Pad the finished arm with a still hold until the common clip end.
export function padProgram(prog, totalFrames) {
  if (prog.cur) throw new Error('padProgram inside cycle');
  if (prog.finishFrame === null) prog.finishFrame = 0; // idle arm never moved
  if (prog.f > totalFrames) throw new Error('padProgram: program longer than clip');
  if (prog.f < totalFrames) {
    prog.phase = 'parkEnd';
    prog.cycleIndex = -1;
    prog.hold(totalFrames - prog.f, { noise: 0, env: 'flat', tag: 'end-hold' });
  }
  prog.frameCount = totalFrames;
  ensureVacLength(prog);
}

export function evaluateProgram(prog, frame) {
  const f = Math.max(0, Math.min(prog.frameCount - 1, Math.round(frame)));
  let seg = prog.segs[prog.segs.length - 1];
  for (let i = 0; i < prog.segs.length; i++) {
    const s = prog.segs[i];
    if (f >= s.f0 && f < s.f1) { seg = s; break; }
  }
  const s = Math.min(1, Math.max(0, (f - seg.f0) / Math.max(1, seg.f1 - seg.f0)));
  let x, y, z, yaw;
  if (seg.kind === 'hold') {
    ({ x, y, z, yaw } = seg.from);
  } else {
    const bump = Math.sin(Math.PI * s) ** 2;
    const ease = (name) => (EASES[name || seg.ease || 'cubic'] || EASES.cubic)(s);
    x = seg.from.x + (seg.to.x - seg.from.x) * ease(seg.ex) + (seg.arc?.[0] || 0) * bump;
    y = seg.from.y + (seg.to.y - seg.from.y) * ease(seg.ey) + (seg.arc?.[1] || 0) * bump;
    z = seg.from.z + (seg.to.z - seg.from.z) * ease(seg.ez) + (seg.arc?.[2] || 0) * bump;
    yaw = seg.from.yaw + (seg.to.yaw - seg.from.yaw) * ease(seg.eyaw) + (seg.yawArc || 0) * bump;
  }
  const w = seg.noise;
  if (w && prog.noiseGain > 0 && (w.xy || w.y || w.yaw)) {
    const env = envelope(seg.env || 'hill', s);
    if (env !== 0) {
      const n = noiseAt(prog.side, f, prog.seed, prog.noiseGain);
      x += n.x * (w.xy || 0) * env;
      y += n.y * (w.y || 0) * env;
      z += n.z * (w.xy || 0) * env;
      yaw += n.yaw * (w.yaw || 0) * env;
    }
  }
  return {
    frame: f, t: f / GEN_FPS, pos: [x, y, z], yaw,
    vacuum: prog.vac[f] ?? 0,
    phase: seg.phase || 'hold', cycleIndex: seg.cycleIndex ?? -1, segIndex: prog.segs.indexOf(seg),
  };
}
