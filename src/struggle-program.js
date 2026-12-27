// Variant timeline: an unsteady, exploratory "policy" path for the two FR3 arms.
// Frames are authored in 30 fps ticks. Every target is still an ordinary
// { pos, yaw } cup pose solved by the same damped Jacobian IK; the difference is
// overshoot, chatter, failed vacuum attempts and aborted placements.

import { LETTER, LETTERS, SCHEDULE } from './config.js';

export const STRUGGLE_FPS = 30;
export const STRUGGLE_DURATION = 18.5;
export const STRUGGLE_FRAME_COUNT = Math.round(STRUGGLE_DURATION * STRUGGLE_FPS);
export const STRUGGLE_NAME = 'exploratory';

const EASES = {
  linear: (s) => s,
  sine: (s) => -(Math.cos(Math.PI * s) - 1) / 2,
  cubic: (s) => (s < 0.5 ? 4 * s * s * s : 1 - (-2 * s + 2) ** 3 / 2),
  in: (s) => s * s,
  out: (s) => 1 - (1 - s) ** 3,
  inCubic: (s) => s ** 3,
  outCubic: (s) => 1 - (1 - s) ** 3,
  inQuart: (s) => s ** 4,
  outQuart: (s) => 1 - (1 - s) ** 4,
  smoother: (s) => s * s * s * (s * (s * 6 - 15) + 10),
};

const NOISE = {
  strong: { xy: 0.0080, y: 0.0055, yaw: 0.044 },
  med: { xy: 0.0052, y: 0.0042, yaw: 0.030 },
  low: { xy: 0.0030, y: 0.0026, yaw: 0.017 },
  tiny: { xy: 0.0012, y: 0.0010, yaw: 0.007 },
  // rear picks sit near the arm's reach/joint envelope, so the same chatter
  // has to be tighter there or the IK target leaves the workspace.
  rear: { xy: 0.0032, y: 0.0022, yaw: 0.032 },
};

function h01(seed, k) {
  let x = (Math.imul(seed | 0, 374761393) + Math.imul(k | 0, 668265263)) | 0;
  x = Math.imul(x ^ (x >>> 13), 1274126177);
  x = (x ^ (x >>> 16)) >>> 0;
  return x / 4294967296;
}

// Deterministic "policy output" offset. Low-frequency wander plus action blocks
// held for 2 or 3 frames at 30 fps, which reads as 10-15 Hz servo corrections.
export function noiseAt(side, f) {
  const seed = side === 'L' ? 1103 : 4721;
  const ph = side === 'L' ? 0.35 : 2.2;
  const low = {
    x: 0.58 * Math.sin(f * 0.19 + ph) + 0.40 * Math.sin(f * 0.31 + 1.7 + ph),
    y: 0.58 * Math.sin(f * 0.23 + 0.8 + ph) + 0.40 * Math.cos(f * 0.37 + ph),
    z: 0.58 * Math.cos(f * 0.17 + 0.2 + ph) + 0.40 * Math.sin(f * 0.29 + 2.2 + ph),
    yaw: 0.56 * Math.sin(f * 0.21 + 1.1 + ph) + 0.44 * Math.cos(f * 0.13 + 0.6 + ph),
  };
  const b2 = Math.floor(f / 2), b3 = Math.floor(f / 3);
  const chat = {
    x: 0.74 * (h01(seed + 1, b2) * 2 - 1) + 0.36 * (h01(seed + 2, b3 + 4000) * 2 - 1),
    y: 0.74 * (h01(seed + 3, b2 + 8000) * 2 - 1) + 0.36 * (h01(seed + 4, b3 + 12000) * 2 - 1),
    z: 0.74 * (h01(seed + 5, b2 + 16000) * 2 - 1) + 0.36 * (h01(seed + 6, b3 + 20000) * 2 - 1),
    yaw: 0.70 * (h01(seed + 7, b2 + 24000) * 2 - 1) + 0.40 * (h01(seed + 8, b3 + 28000) * 2 - 1),
  };
  return {
    x: 0.55 * low.x + 0.68 * chat.x,
    y: 0.55 * low.y + 0.68 * chat.y,
    z: 0.55 * low.z + 0.68 * chat.z,
    yaw: 0.55 * low.yaw + 0.68 * chat.yaw,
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

export class ArmProgram {
  constructor(side, frameCount, startPose) {
    this.side = side;
    this.fps = STRUGGLE_FPS;
    this.frameCount = frameCount;
    this.f = 0;
    this.pose = { ...startPose };
    this.segs = [];
    this.vac = new Array(frameCount).fill(0);
    this.cycles = [];
    this.cur = null;
    this.cycleIndex = -1;
    this.phase = 'parkStart';
    this.contactWindows = [];
    this.beats = [];
    this.letterLinks = {};
    this.finishFrame = null;
    this.parkStartFrame = null;
  }

  _add(seg) {
    seg.f0 = this.f;
    seg.f1 = this.f + seg.frames;
    seg.phase = this.phase;
    seg.cycleIndex = this.cycleIndex;
    this.f = seg.f1;
    this.segs.push(seg);
    return seg;
  }

  hold(frames, opts = {}) {
    if (!(Number.isInteger(frames) && frames > 0)) throw new Error(`hold: bad frames ${frames}`);
    if (this.f + frames > this.frameCount) throw new Error(`hold: overflows ${this.side} timeline`);
    const p = { ...this.pose };
    this._add({ kind: 'hold', frames, from: p, to: p, noise: opts.noise || 0, env: opts.env || 'hill', tag: opts.tag || null });
  }

  go(frames, to, opts = {}) {
    if (!(Number.isInteger(frames) && frames > 0)) throw new Error(`go: bad frames ${frames}`);
    if (this.f + frames > this.frameCount) throw new Error(`go: overflows ${this.side} timeline`);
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
    this.beats.push({ f: this.f, t: +(this.f / this.fps).toFixed(3), side: this.side, text });
  }

  markPhase(name) {
    this.phase = name;
    if (this.cur) this.cur.phases.push({ name, frame: this.f, t: +(this.f / this.fps).toFixed(3) });
  }

  beginCycle(id, letterId, note = '') {
    this.cur = {
      id, letterId, startFrame: this.f, attachFrame: null, releaseFrame: null, endFrame: null,
      phases: [], attempts: 0, placedFrame: null,
    };
    this.cycles.push(this.cur);
    this.cycleIndex = this.cycles.length - 1;
    this.markPhase('approach');
    this.beat(`start ${id}${note ? ' — ' + note : ''}`);
    return this.cur;
  }

  endCycle() {
    if (!this.cur) throw new Error('endCycle: no active cycle');
    this.cur.endFrame = this.f;
    const last = this.cur;
    this.beat(`finish ${last.id}`);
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

  vacRamp(f0, f1, v0, v1, ease = 'sine') {
    const e = EASES[ease] || EASES.sine;
    for (let f = Math.round(f0); f <= Math.round(f1); f++) {
      if (f < 0 || f >= this.frameCount) continue;
      const s = f1 === f0 ? 1 : (f - f0) / (f1 - f0);
      this.vac[f] = v0 + (v1 - v0) * e(Math.min(1, Math.max(0, s)));
    }
  }

  vacHold(f0, f1, v) {
    for (let f = Math.round(f0); f <= Math.round(f1); f++) {
      if (f >= 0 && f < this.frameCount) this.vac[f] = v;
    }
  }

  // Stay at contact for holdFrames, ramping vacuum 0 -> 1 so it reaches 1 on
  // the frame after the hold. The tile attaches on that next frame.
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

  // Tile detaches at the current frame (cup at exact place contact). Vacuum
  // ramps 1 -> 0 while the arm stays put for holdFrames.
  releaseHere(letterId, { holdFrames = 4, rampFrames = 4 } = {}) {
    if (!this.cur || this.cur.attachFrame === null) throw new Error('releaseHere before attach');
    // One locked frame at the contact pose before the tile detaches: the last
    // lowering frame then sits exactly at rest, so detach is pop-free.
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
      ease: opts.ease || 'cubic', noise: opts.noise || NOISE.med, yawArc: opts.yawArc || 0,
      arc: opts.arc || [0, 0, 0],
    });
    this.finishFrame = this.f;
    this.markPhase('parkEnd');
    this.phase = 'parkEnd';
    if (this.f < this.frameCount) this.hold(this.frameCount - this.f, { noise: 0, env: 'flat' });
  }
}

// ---------------------------------------------------------------------------
// Pose helpers
// ---------------------------------------------------------------------------
const at = (p, o = {}) => ({
  x: p.x + (o.dx || 0), y: p.y + (o.dy || 0), z: p.z + (o.dz || 0), yaw: p.yaw + (o.dyaw || 0),
});

function letterPoses(L) {
  const th = LETTER.thickness;
  const [gx, gy] = L.gripLocal;
  const phi = L.pick.yaw, c = Math.cos(phi), s = Math.sin(phi);
  const hx = L.pick.x + gx * c - gy * s;
  const hz = L.pick.z - gx * s - gy * c;
  const px = L.place.x + gx;
  const pz = L.place.z - gy;
  const hoverY = th + LETTER.pickClearance;
  return {
    contactPick: { x: hx, y: th, z: hz, yaw: phi },
    hoverPick: { x: hx, y: hoverY, z: hz, yaw: phi },
    contactPlace: { x: px, y: th, z: pz, yaw: L.place.yaw },
    hoverPlace: { x: px, y: hoverY, z: pz, yaw: L.place.yaw },
    hoverY,
    th,
  };
}

// Local glyph-plane offset [dxL right, dyL up] rotated into world XZ.
function glyphShift(L, dxL, dyL) {
  const phi = L.pick.yaw, c = Math.cos(phi), s = Math.sin(phi);
  return { dx: dxL * c - dyL * s, dz: -dxL * s - dyL * c };
}

function offPose(P, L, dxL, dyL, dyaw, dy = 0) {
  const d = glyphShift(L, dxL, dyL);
  return at(P.contactPick, { dx: d.dx, dy, dz: d.dz, dyaw });
}

// A failed vacuum attempt: cup goes to `off`, tries the vacuum, test-lifts,
// drops vacuum with a stutter, then scans around `hover` and returns to it.
function graspMiss(b, L, P, spec) {
  const {
    label = 'miss', off, preShift = {}, nPre = 6, nFinal = 4, holdFrames = 5, rampFrames = 4,
    liftDy = 0.05, liftFrames = 4, liftHold = 2, stutter = [1, 0.52, 0.74, 0.33, 0.12, 0],
    scan, beatText = '', holdLiftYaw = 0,
  } = spec;
  const win = b.openContact(L.id);
  b.markPhase(label);
  b.cur.attempts++;
  if (beatText) b.beat(beatText);
  const pre = at(off, { dy: 0.04, ...preShift });
  b.go(nPre, pre, { ease: 'cubic', noise: NOISE.low });
  b.go(nFinal, off, { ease: 'cubic', noise: NOISE.tiny });
  const h0 = b.f;
  b.hold(holdFrames, { noise: 0 });
  b.vacRamp(h0, h0 + rampFrames, 0, 1, 'sine');
  const lifted = at(off, { dy: liftDy, dyaw: holdLiftYaw });
  b.go(liftFrames, lifted, { ease: 'cubic', noise: NOISE.low });
  b.hold(liftHold, { noise: NOISE.low, env: 'hill' });
  b.closeContact(win);
  b.vacHold(h0 + rampFrames, b.f - 1, 1);
  const s0 = b.f;
  stutter.forEach((v, i) => { if (s0 + i < b.frameCount) b.vac[s0 + i] = v; });
  b.beat('slip — tile still on table');
  for (const step of scan) {
    if (step.hold) {
      b.hold(step.hold, { noise: step.noise || NOISE.med, env: 'hill' });
    } else {
      b.go(step.frames, at(P.hoverPick, step), {
        ease: step.ease || 'cubic', noise: step.noise || NOISE.strong, yawArc: step.yawArc || 0,
      });
    }
  }
}

// ---------------------------------------------------------------------------
// Left arm: A1, H, S, A2
// ---------------------------------------------------------------------------
function buildLeft(b, byId) {
  const A1 = byId.A1, H = byId.H, S = byId.S, A2 = byId.A2;
  const pA1 = letterPoses(A1), pH = letterPoses(H), pS = letterPoses(S), pA2 = letterPoses(A2);
  const start = { ...b.pose };

  // --- boot stutter ---
  b.hold(3, { noise: 0 });
  b.go(4, at(start, { dx: -0.020, dy: 0.018, dz: 0.028, dyaw: 0.11 }), { ease: 'out', noise: NOISE.low });
  b.hold(2, { noise: NOISE.low, env: 'hill' });
  b.go(4, start, { ease: 'cubic', noise: NOISE.low });
  b.beat('startup twitch');

  // ============================== A1 ==============================
  b.beginCycle('A1', 'A1', 'front-left pick');
  {
    const cyc = b.cur;
    const H0 = pA1.hoverPick, C0 = pA1.contactPick;
    b.go(8, at(H0, { dx: 0.032, dz: 0.040, dy: 0.022, dyaw: 0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('descend');
    const win = b.openContact(A1.id);
    b.go(6, at(C0, { dx: 0.008, dz: 0.006, dy: 0.030, dyaw: 0.04 }), { ease: 'cubic', noise: NOISE.low });
    b.go(2, at(C0, { dy: 0.047, dyaw: -0.025 }), { ease: 'cubic', noise: NOISE.low });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(A1.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.132, dyaw: 0.02 });
    b.go(5, lift, { ease: 'cubic', noise: NOISE.med, yawArc: 0.03 });

    b.markPhase('transfer');
    const HP = pA1.hoverPlace;
    b.go(7, at(HP, { dx: -0.050, dz: 0.035, dy: 0.095, dyaw: 0.15 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.05 });
    b.go(4, at(HP, { dx: 0.028, dz: -0.015, dy: -0.025, dyaw: -0.08 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(3, HP, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower');
    const winP = b.openContact(A1.id);
    b.go(6, pA1.contactPlace, { ease: 'cubic', noise: NOISE.low, yawArc: 0.045 });
    b.releaseHere(A1.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: 0.012, dz: -0.008, dy: 0.010, dyaw: 0.03 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== H ==============================
  b.beginCycle('H', 'H', 'rear-left pick');
  {
    const cyc = b.cur;
    const H0 = pH.hoverPick, C0 = pH.contactPick;
    b.go(8, at(H0, { dx: 0.032, dz: -0.026, dy: 0.012, dyaw: 0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.rear });
    b.hold(2, { noise: NOISE.rear, env: 'hill' });

    // first vacuum attempt lands beyond H's right edge (inward, so reach holds)
    const offH = offPose(pH, H, 0.108, 0.002, 0.24);
    graspMiss(b, H, pH, {
      label: 'miss-1', off: offH, beatText: 'H: first grasp lands past the right stem',
      preShift: { dx: -0.008, dz: 0.006, dyaw: -0.05 },
      nPre: 6, nFinal: 4, holdFrames: 6, rampFrames: 4, liftDy: 0.050, liftFrames: 4, liftHold: 2,
      scan: [
        { frames: 5, dx: 0.036, dz: -0.034, dy: 0.028, dyaw: -0.10, noise: NOISE.rear },
        { frames: 4, dx: 0.012, dz: -0.018, dy: 0.006, dyaw: 0.05, noise: NOISE.rear },
        { frames: 3, dx: 0, dz: 0, dy: 0.006, dyaw: 0.0, ease: 'cubic', noise: NOISE.rear },
        { hold: 1, noise: NOISE.rear },
      ],
    });

    // second attempt succeeds, with a short double-pump before contact
    b.markPhase('descend');
    const win = b.openContact(H.id);
    b.go(5, at(C0, { dx: 0.006, dz: -0.005, dy: 0.030, dyaw: 0.03 }), { ease: 'cubic', noise: NOISE.rear });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(H.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.132, dx: 0.006, dyaw: -0.03 });
    b.go(5, lift, { ease: 'cubic', noise: NOISE.med, yawArc: -0.04 });

    b.markPhase('transfer');
    const HP = pH.hoverPlace;
    b.go(6, at(HP, { dx: -0.035, dz: 0.040, dy: 0.110, dyaw: 0.16 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.05 });
    b.go(4, at(HP, { dx: 0.030, dz: -0.020, dy: -0.035, dyaw: -0.12 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(4, at(HP, { dx: -0.012, dz: 0.010, dy: 0.010, dyaw: 0.04 }), { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pH.contactPlace, { dx: 0.018, dy: 0.060, dz: 0.015, dyaw: 0.20 });
    b.go(6, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('H: abort placement, yaw still off');
    b.markPhase('recover');
    const reHover = at(HP, { dx: -0.030, dz: -0.015, dy: 0.030, dyaw: -0.09 });
    b.go(6, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(1, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(H.id);
    b.go(6, pH.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: 0.05 });
    b.releaseHere(H.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(6, at(HP, { dx: 0.012, dz: -0.010, dy: 0.008, dyaw: 0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== S ==============================
  b.beginCycle('S', 'S', 'front-left pick');
  {
    const cyc = b.cur;
    const H0 = pS.hoverPick, C0 = pS.contactPick;
    b.go(8, at(H0, { dx: -0.045, dz: 0.035, dy: 0.020, dyaw: 0.12 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });

    b.markPhase('descend');
    const win = b.openContact(S.id);
    b.go(5, at(C0, { dx: 0.006, dz: 0.005, dy: 0.028, dyaw: 0.03 }), { ease: 'cubic', noise: NOISE.low });
    b.go(2, at(C0, { dy: 0.044, dyaw: -0.025 }), { ease: 'cubic', noise: NOISE.low });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(S.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.132, dx: 0.008, dyaw: 0.03 });
    b.go(5, lift, { ease: 'cubic', noise: NOISE.med, yawArc: 0.03 });

    b.markPhase('transfer');
    const HP = pS.hoverPlace;
    b.go(6, at(HP, { dx: -0.045, dz: 0.040, dy: 0.100, dyaw: 0.16 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.05 });
    b.go(4, at(HP, { dx: 0.032, dz: -0.015, dy: -0.030, dyaw: -0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(3, at(HP, { dx: -0.008, dz: 0.006, dy: 0.006, dyaw: 0.03 }), { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pS.contactPlace, { dx: -0.020, dy: 0.058, dz: 0.012, dyaw: -0.19 });
    b.go(6, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('S: abort placement');
    b.markPhase('recover');
    const reHover = at(HP, { dx: 0.025, dz: -0.012, dy: 0.025, dyaw: 0.08 });
    b.go(5, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(1, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(S.id);
    b.go(6, pS.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: -0.04 });
    b.releaseHere(S.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: -0.010, dz: 0.008, dy: 0.010, dyaw: -0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== A2 ==============================
  b.beginCycle('A2', 'A2', 'rear-left pick');
  {
    const cyc = b.cur;
    const H0 = pA2.hoverPick, C0 = pA2.contactPick;
    b.go(8, at(H0, { dx: -0.032, dz: -0.030, dy: 0.012, dyaw: -0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.rear });
    b.hold(2, { noise: NOISE.rear, env: 'hill' });

    // first attempt lands outside the A's left leg (toward the shoulder)
    const offA2 = offPose(pA2, A2, -0.115, 0.004, 0.24);
    graspMiss(b, A2, pA2, {
      label: 'miss-1', off: offA2, beatText: 'A2: first grasp lands outside the left leg',
      preShift: { dx: 0.008, dz: 0.006, dyaw: -0.05 },
      nPre: 6, nFinal: 4, holdFrames: 5, rampFrames: 4, liftDy: 0.050, liftFrames: 4, liftHold: 2,
      scan: [
        { frames: 4, dx: -0.030, dz: -0.030, dy: 0.028, dyaw: 0.08, noise: NOISE.rear },
        { frames: 4, dx: 0, dz: 0, dy: 0.006, dyaw: 0.0, ease: 'cubic', noise: NOISE.rear },
        { hold: 1, noise: NOISE.rear },
      ],
    });

    b.markPhase('descend');
    const win = b.openContact(A2.id);
    b.go(5, at(C0, { dx: -0.004, dz: -0.005, dy: 0.030, dyaw: -0.03 }), { ease: 'cubic', noise: NOISE.rear });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(A2.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.133, dx: -0.008, dyaw: -0.02 });
    b.go(5, lift, { ease: 'cubic', noise: NOISE.med, yawArc: -0.03 });

    b.markPhase('transfer');
    const HP = pA2.hoverPlace;
    b.go(6, at(HP, { dx: 0.040, dz: 0.040, dy: 0.100, dyaw: -0.15 }), { ease: 'sine', noise: NOISE.strong, yawArc: 0.05 });
    b.go(4, at(HP, { dx: -0.030, dz: -0.020, dy: -0.035, dyaw: 0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(4, at(HP, { dx: 0.012, dz: 0.008, dy: 0.008, dyaw: -0.04 }), { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pA2.contactPlace, { dx: 0.018, dy: 0.060, dz: 0.012, dyaw: 0.18 });
    b.go(6, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('A2: abort placement');
    b.markPhase('recover');
    const reHover = at(HP, { dx: -0.028, dz: -0.012, dy: 0.028, dyaw: -0.08 });
    b.go(6, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(1, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(A2.id);
    b.go(6, pA2.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: 0.04 });
    b.releaseHere(A2.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: 0.010, dz: -0.008, dy: 0.010, dyaw: 0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(3, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  const park = SCHEDULE.arms.L.parkEnd;
  b.finishAtPark({ x: park.x, y: park.y, z: park.z, yaw: park.yaw }, 12, { noise: NOISE.med });
}

// ---------------------------------------------------------------------------
// Right arm: N, DOT, F, O1, O2
// ---------------------------------------------------------------------------
function buildRight(b, byId) {
  const N = byId.N, DOT = byId.DOT, F = byId.F, O1 = byId.O1, O2 = byId.O2;
  const pN = letterPoses(N), pDOT = letterPoses(DOT), pF = letterPoses(F), pO1 = letterPoses(O1), pO2 = letterPoses(O2);
  const start = { ...b.pose };

  // --- boot stutter ---
  b.hold(3, { noise: 0 });
  b.go(4, at(start, { dx: 0.018, dy: 0.022, dz: 0.030, dyaw: -0.12 }), { ease: 'out', noise: NOISE.low });
  b.hold(2, { noise: NOISE.low, env: 'hill' });
  b.go(3, start, { ease: 'cubic', noise: NOISE.low });
  b.beat('startup twitch');

  // ============================== N ==============================
  b.beginCycle('N', 'N', 'front-centre pick');
  {
    const cyc = b.cur;
    const H0 = pN.hoverPick, C0 = pN.contactPick;
    b.go(8, at(H0, { dx: -0.045, dz: -0.035, dy: 0.015, dyaw: -0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });

    // first attempt lands outside N's right edge
    const offN = offPose(pN, N, 0.088, -0.004, 0.30);
    graspMiss(b, N, pN, {
      label: 'miss-1', off: offN, beatText: 'N: first grasp misses right of the letter',
      preShift: { dx: -0.010, dz: -0.006, dyaw: -0.04 },
      nPre: 6, nFinal: 4, holdFrames: 6, rampFrames: 4, liftDy: 0.050, liftFrames: 4, liftHold: 2,
      scan: [
        { frames: 5, dx: -0.035, dz: 0.000, dy: 0.034, dyaw: 0.08, noise: NOISE.strong },
        { frames: 4, dx: 0.022, dz: -0.022, dy: 0.010, dyaw: -0.06, noise: NOISE.strong },
        { frames: 3, dx: 0, dz: 0, dy: 0.008, dyaw: 0.0, ease: 'cubic', noise: NOISE.med },
        { hold: 1, noise: NOISE.med },
      ],
    });

    // second attempt: small yaw wobble during descent, then seal
    b.markPhase('descend');
    const win = b.openContact(N.id);
    b.go(5, at(C0, { dx: 0.008, dz: 0.006, dy: 0.030, dyaw: 0.035 }), { ease: 'cubic', noise: NOISE.low });
    b.go(2, at(C0, { dy: 0.046, dyaw: -0.025 }), { ease: 'cubic', noise: NOISE.low });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(N.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.135, dyaw: 0.02 });
    b.go(6, lift, { ease: 'cubic', noise: NOISE.med, yawArc: 0.04 });

    b.markPhase('transfer');
    const HP = pN.hoverPlace;
    b.go(9, at(HP, { dx: -0.055, dz: 0.045, dy: 0.105, dyaw: 0.17 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.10 });
    b.go(6, HP, { ease: 'cubic', noise: NOISE.strong, arc: [0, -0.035, 0], yawArc: 0.06 });
    b.hold(3, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pN.contactPlace, { dx: 0.022, dz: 0.014, dy: 0.045, dyaw: 0.17 });
    b.go(7, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('N: abort placement');
    b.markPhase('recover');
    const reHover = at(HP, { dx: -0.026, dz: -0.016, dy: 0.070, dyaw: -0.10 });
    b.go(6, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(N.id);
    b.go(7, pN.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: 0.04 });
    b.releaseHere(N.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(6, at(HP, { dx: 0.012, dz: -0.010, dy: 0.010, dyaw: 0.05 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== DOT ==============================
  b.beginCycle('DOT', 'DOT', 'small yellow tile');
  {
    const cyc = b.cur;
    const H0 = pDOT.hoverPick, C0 = pDOT.contactPick;
    b.go(6, at(H0, { dx: 0.020, dz: -0.035, dy: 0.012, dyaw: 0.11 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(4, H0, { ease: 'cubic', noise: NOISE.rear });
    b.hold(2, { noise: NOISE.rear, env: 'hill' });

    // first attempt lands just right of the small dot, slightly forward
    const offDot = at(C0, { dx: 0.052, dz: -0.010, dyaw: 0.32 });
    graspMiss(b, DOT, pDOT, {
      label: 'miss-1', off: offDot, beatText: 'DOT: cup lands beside the small tile',
      preShift: { dx: -0.006, dz: 0.004, dyaw: -0.05 },
      nPre: 5, nFinal: 4, holdFrames: 5, rampFrames: 4, liftDy: 0.050, liftFrames: 4, liftHold: 2,
      stutter: [1, 0.50, 0.72, 0.34, 0.10, 0],
      scan: [
        { frames: 4, dx: 0.018, dz: -0.035, dy: 0.008, dyaw: -0.08, noise: NOISE.rear },
        { frames: 3, dx: 0, dz: 0, dy: 0.006, dyaw: 0.0, ease: 'cubic', noise: NOISE.rear },
        { hold: 1, noise: NOISE.rear },
      ],
    });

    b.markPhase('descend');
    const win = b.openContact(DOT.id);
    b.go(5, at(C0, { dx: 0.004, dz: -0.004, dy: 0.030, dyaw: -0.03 }), { ease: 'cubic', noise: NOISE.rear });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(DOT.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    b.go(4, at(C0, { dy: 0.132, dyaw: 0.02 }), { ease: 'cubic', noise: NOISE.med, yawArc: -0.03 });

    b.markPhase('transfer');
    const HP = pDOT.hoverPlace;
    b.go(8, at(HP, { dx: 0.055, dz: -0.035, dy: 0.090, dyaw: -0.14 }), { ease: 'sine', noise: NOISE.strong, yawArc: 0.08 });
    b.go(5, HP, { ease: 'cubic', noise: NOISE.strong, arc: [0, -0.022, 0], yawArc: -0.05 });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower');
    const winP = b.openContact(DOT.id);
    b.go(7, pDOT.contactPlace, { ease: 'cubic', noise: NOISE.low, yawArc: 0.04 });
    b.releaseHere(DOT.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: -0.010, dz: 0.008, dy: 0.010, dyaw: -0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== F ==============================
  b.beginCycle('F', 'F', 'front-right pick');
  {
    const cyc = b.cur;
    const H0 = pF.hoverPick, C0 = pF.contactPick;
    b.go(10, at(H0, { dx: 0.040, dz: -0.035, dy: 0.025, dyaw: 0.11 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });

    b.markPhase('descend');
    const win = b.openContact(F.id);
    b.go(6, at(C0, { dx: 0.008, dz: 0.006, dy: 0.028, dyaw: 0.035 }), { ease: 'cubic', noise: NOISE.low });
    b.go(2, at(C0, { dy: 0.045, dyaw: -0.03 }), { ease: 'cubic', noise: NOISE.low });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(F.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    const lift = at(C0, { dy: 0.132, dx: 0.012, dyaw: 0.02 });
    b.go(5, lift, { ease: 'cubic', noise: NOISE.med, yawArc: 0.04 });

    b.markPhase('transfer');
    const HP = pF.hoverPlace;
    b.go(7, at(HP, { dx: -0.070, dz: 0.045, dy: 0.085, dyaw: 0.20 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.06 });
    b.go(4, at(HP, { dx: 0.030, dz: -0.010, dy: 0.015, dyaw: -0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pF.contactPlace, { dx: 0.018, dz: -0.012, dy: 0.060, dyaw: 0.14 });
    b.go(6, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('F: abort placement');
    b.markPhase('recover');
    const reHover = at(HP, { dx: -0.028, dz: 0.012, dy: 0.050, dyaw: -0.08 });
    b.go(6, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(1, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(F.id);
    b.go(6, pF.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: 0.04 });
    b.releaseHere(F.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(6, at(HP, { dx: -0.012, dz: 0.010, dy: 0.010, dyaw: -0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== O1 ==============================
  b.beginCycle('O1', 'O1', 'rear-right pick');
  {
    const cyc = b.cur;
    const H0 = pO1.hoverPick, C0 = pO1.contactPick;
    b.go(6, at(H0, { dx: 0.020, dz: -0.030, dy: 0.012, dyaw: 0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(4, H0, { ease: 'cubic', noise: NOISE.rear });
    b.hold(2, { noise: NOISE.rear, env: 'hill' });

    // first attempt lands just right of the ring, slightly forward
    const offO1 = at(C0, { dx: 0.112, dz: -0.042, dyaw: -0.22 });
    graspMiss(b, O1, pO1, {
      label: 'miss-1', off: offO1, beatText: 'O1: first grasp lands beside the ring',
      preShift: { dx: -0.008, dz: 0.004, dyaw: 0.04 },
      nPre: 6, nFinal: 4, holdFrames: 5, rampFrames: 4, liftDy: 0.050, liftFrames: 4, liftHold: 2,
      scan: [
        { frames: 4, dx: -0.020, dz: -0.035, dy: 0.030, dyaw: -0.08, noise: NOISE.rear },
        { frames: 3, dx: 0, dz: 0, dy: 0.008, dyaw: 0.0, ease: 'cubic', noise: NOISE.rear },
        { hold: 1, noise: NOISE.rear },
      ],
    });

    b.markPhase('descend');
    const win = b.openContact(O1.id);
    b.go(5, at(C0, { dx: 0.004, dz: -0.004, dy: 0.030, dyaw: 0.025 }), { ease: 'cubic', noise: NOISE.rear });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(O1.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    b.go(4, at(C0, { dy: 0.132, dyaw: 0.02 }), { ease: 'cubic', noise: NOISE.med, yawArc: 0.04 });

    b.markPhase('transfer');
    const HP = pO1.hoverPlace;
    b.go(6, at(HP, { dx: 0.045, dz: 0.035, dy: 0.095, dyaw: -0.14 }), { ease: 'sine', noise: NOISE.strong, yawArc: 0.05 });
    b.go(4, at(HP, { dx: -0.020, dz: -0.020, dy: -0.020, dyaw: 0.07 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(4, HP, { ease: 'cubic', noise: NOISE.med });
    b.hold(2, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower');
    const winP = b.openContact(O1.id);
    b.go(6, pO1.contactPlace, { ease: 'cubic', noise: NOISE.low, yawArc: -0.04 });
    b.releaseHere(O1.id, { holdFrames: 4, rampFrames: 4 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: 0.012, dz: -0.010, dy: 0.010, dyaw: 0.03 }), { ease: 'out', noise: NOISE.med });
    b.hold(2, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  // ============================== O2 ==============================
  b.beginCycle('O2', 'O2', 'far rear-right pick');
  {
    const cyc = b.cur;
    const H0 = pO2.hoverPick, C0 = pO2.contactPick;
    b.go(9, at(H0, { dx: 0.012, dz: -0.030, dy: 0.012, dyaw: -0.10 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, H0, { ease: 'cubic', noise: NOISE.rear });
    b.hold(2, { noise: NOISE.rear, env: 'hill' });

    b.markPhase('descend');
    const win = b.openContact(O2.id);
    b.go(6, at(C0, { dx: 0.004, dz: -0.004, dy: 0.028, dyaw: -0.03 }), { ease: 'cubic', noise: NOISE.rear });
    b.go(2, at(C0, { dy: 0.045, dyaw: 0.03 }), { ease: 'cubic', noise: NOISE.low });
    b.go(6, C0, { ease: 'cubic', noise: NOISE.tiny });
    cyc.attempts++;
    b.attachHere(O2.id, { holdFrames: 5, rampFrames: 4 });
    b.closeContact(win);

    b.markPhase('lift');
    b.go(5, at(C0, { dy: 0.135, dx: 0.010, dyaw: 0.03 }), { ease: 'cubic', noise: NOISE.med, yawArc: -0.03 });

    b.markPhase('transfer');
    const HP = pO2.hoverPlace;
    b.go(7, at(HP, { dx: -0.045, dz: 0.050, dy: 0.085, dyaw: 0.17 }), { ease: 'sine', noise: NOISE.strong, yawArc: -0.08 });
    b.go(5, at(HP, { dx: 0.035, dz: -0.020, dy: -0.055, dyaw: -0.12 }), { ease: 'cubic', noise: NOISE.strong });
    b.go(5, HP, { ease: 'cubic', noise: NOISE.strong, yawArc: 0.04 });
    b.hold(3, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-1');
    const abort1 = at(pO2.contactPlace, { dx: -0.020, dz: 0.015, dy: 0.060, dyaw: -0.16 });
    b.go(6, abort1, { ease: 'sine', noise: NOISE.low });
    b.hold(3, { noise: NOISE.low, env: 'hill' });
    b.beat('O2: abort placement');
    b.markPhase('recover');
    const reHover = at(HP, { dx: 0.030, dz: -0.010, dy: 0.055, dyaw: 0.08 });
    b.go(6, reHover, { ease: 'cubic', noise: NOISE.strong });
    b.hold(1, { noise: NOISE.strong, env: 'hill' });

    b.markPhase('lower-2');
    const winP = b.openContact(O2.id);
    b.go(6, pO2.contactPlace, { ease: 'cubic', noise: NOISE.tiny, yawArc: -0.035 });
    b.releaseHere(O2.id, { holdFrames: 5, rampFrames: 5 });
    b.closeContact(winP);

    b.markPhase('retract');
    b.go(5, at(HP, { dx: -0.010, dz: 0.008, dy: 0.010, dyaw: -0.02 }), { ease: 'out', noise: NOISE.med });
    b.hold(3, { noise: NOISE.med, env: 'hill' });
    b.markPhase('settle');
    b.endCycle();
  }

  const park = SCHEDULE.arms.R.parkEnd;
  b.finishAtPark({ x: park.x, y: park.y, z: park.z, yaw: park.yaw }, 12, { noise: NOISE.med });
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
  if (w && (w.xy || w.y || w.yaw)) {
    const env = envelope(seg.env || 'hill', s);
    if (env !== 0) {
      const n = noiseAt(prog.side, f);
      x += n.x * (w.xy || 0) * env;
      y += n.y * (w.y || 0) * env;
      z += n.z * (w.xy || 0) * env;
      yaw += n.yaw * (w.yaw || 0) * env;
    }
  }
  return {
    frame: f, t: f / prog.fps, pos: [x, y, z], yaw,
    vacuum: prog.vac[f],
    phase: seg.phase || 'hold', cycleIndex: seg.cycleIndex ?? -1, segIndex: prog.segs.indexOf(seg),
  };
}

export function buildStrugglePrograms() {
  const byId = Object.fromEntries(LETTERS.map((l) => [l.id, l]));
  const mk = (side) => {
    const p = SCHEDULE.arms[side].parkStart;
    return new ArmProgram(side, STRUGGLE_FRAME_COUNT, { x: p.x, y: p.y, z: p.z, yaw: p.yaw });
  };
  const progs = { L: mk('L'), R: mk('R') };
  buildLeft(progs.L, byId);
  buildRight(progs.R, byId);

  for (const side of ['L', 'R']) {
    const p = progs[side];
    if (p.cur) throw new Error(`program ${side}: cycle still open at end`);
    if (p.f !== p.frameCount) throw new Error(`program ${side}: ends at frame ${p.f}, expected ${p.frameCount}`);
    for (const c of p.contactWindows) if (c.endFrame === null) throw new Error(`program ${side}: unclosed contact window for ${c.letterId}`);
    if (p.finishFrame === null) throw new Error(`program ${side}: no park finish`);
    for (const cyc of p.cycles) {
      if (cyc.attachFrame === null || cyc.releaseFrame === null) throw new Error(`program ${side}: cycle ${cyc.id} missing attach/release`);
      p.letterLinks[cyc.letterId] = { arm: side, attachFrame: cyc.attachFrame, releaseFrame: cyc.releaseFrame, cycleId: cyc.id };
    }
  }
  return { fps: STRUGGLE_FPS, duration: STRUGGLE_DURATION, frameCount: STRUGGLE_FRAME_COUNT, arms: progs };
}
