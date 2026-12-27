// Custom-text trajectory generator: layout -> unsteady/steady cup-target
// programs -> per-frame FR3 Jacobian IK -> validation. No ML, same solver.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  LETTER, ROBOT, SCHEDULE, FPS,
} from '../config.js';
import {
  solveIK, forwardKinematics, poseError, wrapAngle,
} from '../fr3_ik.js';
import {
  ArmBuilder, NOISE, GEN_FPS, mulberry32, hashString, evaluateProgram, padProgram,
} from './builder.js';
import {
  normalizeText, layoutRow, buildComposition, scatterMinGap, nextScale, MIN_SCALE, MAX_LETTERS,
  ROW_FILL, DEFAULT_MAX_ROW_WIDTH, glyphMetrics,
} from './glyphs.js';
import { validateTrajectory } from './validate.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..', '..');
const BASE_TRAJ_PATH = path.join(ROOT, 'src', 'trajectory.json');

const SIDES = ['L', 'R'];
const TH = LETTER.thickness;
const CUP_R = LETTER.cupDiameter / 2;
const HOLD_FRAMES = 30;
const IK_OPTS = {
  posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8,
  maxIter: 240, lambda: 1e-3, postureWeight: 0, maxStep: 0.35,
};

let _warm = null;
function warmStart() {
  if (_warm) return _warm;
  _warm = { L: null, R: null };
  try {
    const base = JSON.parse(fs.readFileSync(BASE_TRAJ_PATH, 'utf8'));
    for (const s of SIDES) if (base?.frames?.[0]?.arms?.[s]?.q) _warm[s] = base.frames[0].arms[s].q.slice();
  } catch (_) { /* fall through to seeds */ }
  return _warm;
}

const at = (p, o = {}) => ({
  x: p.x + (o.dx || 0), y: p.y + (o.dy || 0), z: p.z + (o.dz || 0), yaw: p.yaw + (o.dyaw || 0),
});

function letterPoses(def) {
  const [gx, gy] = def.gripLocal;
  const phi = def.pick.yaw, c = Math.cos(phi), s = Math.sin(phi);
  const hx = def.pick.x + gx * c - gy * s;
  const hz = def.pick.z - gx * s - gy * c;
  const px = def.place.x + gx;
  const pz = def.place.z - gy;
  const hoverY = TH + LETTER.pickClearance;
  return {
    contactPick: { x: hx, y: TH, z: hz, yaw: phi },
    hoverPick: { x: hx, y: hoverY, z: hz, yaw: phi },
    contactPlace: { x: px, y: TH, z: pz, yaw: def.place.yaw },
    hoverPlace: { x: px, y: hoverY, z: pz, yaw: def.place.yaw },
    hoverY, th: TH, rear: def.pick.z > 0.40,
  };
}

function missPose(def, P, inw) {
  const phi = def.pick.yaw, c = Math.cos(phi), s = Math.sin(phi);
  const dLocal = def.width / 2 + CUP_R * 0.75 + 0.010;
  const mount = ROBOT.mounts[def.side];
  const dy = (P.contactPick.y + ROBOT.toolLength) - (mount[1] + 0.333);
  let best = null;
  for (const sgn of [1, -1]) {
    const dx = sgn * dLocal * c;
    const dz = -sgn * dLocal * s - 0.024;
    const off = at(P.contactPick, { dx, dz, dyaw: sgn * 0.22 });
    const rr = Math.hypot(off.x - mount[0], off.z - mount[2], dy);
    const inwardBonus = (sgn * c * inw > 0) ? 0.012 : 0; // prefer inward when reach is similar
    if (!best || rr - inwardBonus < best.score) best = { sgn, off, dx, dz, score: rr - inwardBonus };
  }
  const { sgn, off, dx, dz } = best;
  const preShift = { dx: -dx * 0.10, dz: -dz * 0.10 + 0.002, dyaw: -sgn * 0.05 };
  return { off, preShift };
}

function planFlags(k, rng) {
  const miss = new Array(k).fill(false), abort = new Array(k).fill(false);
  if (k <= 0) return { miss, abort };
  if (k === 1) { miss[0] = true; abort[0] = true; return { miss, abort }; }
  const shuffle = (arr) => {
    const a = arr.slice();
    for (let i = a.length - 1; i > 0; i--) { const j = Math.floor(rng() * (i + 1)); [a[i], a[j]] = [a[j], a[i]]; }
    return a;
  };
  const m = k <= 2 ? 1 : Math.max(1, Math.round(k * 0.42));
  const a = k <= 2 ? 1 : Math.min(k - m, Math.max(1, Math.round(k * 0.6)));
  const idx = shuffle([...Array(k).keys()]);
  const missSet = new Set(idx.slice(0, m));
  for (const i of missSet) miss[i] = true;
  const rest = shuffle(idx.filter((i) => !missSet.has(i)));
  for (const i of rest.slice(0, a)) abort[i] = true;
  return { miss, abort };
}

function buildArm({ side, defs, style, seed, noiseGain, stagger = 7, tempo = 1 }) {
  const unsteady = style !== 'steady';
  const s = side === 'L' ? -1 : 1;
  const inw = -s; // world +x for L, -x for R: toward the centre, shorter reach
  const sched = SCHEDULE.arms[side];
  const parkStart = { pos: [sched.parkStart.x, sched.parkStart.y, sched.parkStart.z], yaw: sched.parkStart.yaw };
  const parkEnd = { x: sched.parkEnd.x, y: sched.parkEnd.y, z: sched.parkEnd.z, yaw: sched.parkEnd.yaw };
  const startPose = { x: parkStart.pos[0], y: parkStart.pos[1], z: parkStart.pos[2], yaw: parkStart.yaw };
  const b = new ArmBuilder({ side, frameCount: null, startPose, seed, noiseGain: unsteady ? noiseGain : 0, tempo });
  const N = (name) => (unsteady ? NOISE[name] : 0);

  if (!defs.length) {
    b.phase = 'parkStart';
    b.hold(1, { noise: 0, env: 'flat' });
    b.finishFrame = 0;
    b.flags = { miss: [], abort: [] };
    b.beat('idle');
    return b;
  }

  const totalK = defs.length;
  let rngSeed = seed >>> 0;
  for (const d of defs) rngSeed = (Math.imul(rngSeed, 31) + d.ch.codePointAt(0)) >>> 0;
  rngSeed = (rngSeed ^ (side === 'L' ? 0x51ed270b : 0x2f9b13c7)) >>> 0;
  const flags = unsteady ? planFlags(totalK, mulberry32(rngSeed)) : { miss: new Array(totalK).fill(false), abort: new Array(totalK).fill(false) };
  b.flags = flags;

  // Startup: a small uncertain twitch for the unsteady policy, plain hold for steady.
  const start = { ...b.pose };
  if (unsteady) {
    b.hold(3, { noise: 0 });
    b.go(4, at(start, { dx: s * 0.018, dy: 0.022, dz: 0.030, dyaw: -s * 0.12 }), { ease: 'out', noise: N('low') });
    b.hold(2, { noise: N('low'), env: 'hill' });
    b.go(3, start, { ease: 'cubic', noise: N('low') });
    b.beat('startup twitch');
  } else {
    b.hold(4, { noise: 0 });
  }
  // Stagger the right arm so mirrored cycles never hover over adjacent row
  // slots at the same instant.
  if (side === 'R') b.hold(unsteady ? stagger : Math.max(4, Math.round(stagger * 0.72)), { noise: 0 });

  for (let i = 0; i < totalK; i++) {
    const def = defs[i];
    const P = letterPoses(def);
    const H0 = P.hoverPick, C0 = P.contactPick, HP = P.hoverPlace, CP = P.contactPlace;
    const pickN = P.rear ? N('rear') : N('med');
    const pickLow = P.rear ? N('rear') : N('low');
    const hasMiss = flags.miss[i], hasAbort = flags.abort[i];
    const cyc = b.beginCycle(def.id, def.id, `${def.ch}${P.rear ? ', rear' : ''}`);

    // ---------- approach + optional failed grasp ----------
    if (unsteady) {
      // Always approach and hover over the target first.
      b.go(8, at(H0, { dx: inw * 0.032, dz: -0.028, dy: 0.012, dyaw: inw * 0.10 }), { ease: 'cubic', noise: N('strong') });
      b.go(5, H0, { ease: 'cubic', noise: pickN });
      b.hold(2, { noise: pickN, env: 'hill' });
      if (hasMiss) {
        const miss = missPose(def, P, inw);
        cyc.missed = 1;
        const win = b.openContact(def.id);
        b.markPhase('miss-1');
        b.beat('first grasp misses');
        const pre = at(miss.off, { dy: 0.040, ...miss.preShift });
        b.go(6, pre, { ease: 'cubic', noise: pickLow });
        b.go(4, miss.off, { ease: 'cubic', noise: N('tiny') });
        const h0 = b.f;
        b.hold(5, { noise: 0 });
        b.vacRamp(h0, h0 + 4, 0, 1, 'sine');
        b.go(4, at(miss.off, { dy: 0.050 }), { ease: 'cubic', noise: pickLow });
        b.hold(2, { noise: pickLow, env: 'hill' });
        b.closeContact(win);
        b.vacHold(h0 + 4, b.f - 1, 1);
        const s0 = b.f;
        [1, 0.50, 0.72, 0.34, 0.10, 0].forEach((v, ii) => b.setVac(s0 + ii, v));
        b.beat('slip, tile still on table');
        // scan hop before returning to the hover pose
        const scan1 = at(H0, { dx: inw * 0.030, dz: -0.034, dy: 0.028, dyaw: inw * 0.08 });
        b.go(5, scan1, { ease: 'cubic', noise: pickN });
        b.go(4, at(H0, { dy: 0.006 }), { ease: 'cubic', noise: pickN });
        b.hold(1, { noise: pickN, env: 'hill' });
        b.markPhase('descend');
      }
    } else {
      b.go(13, H0, { ease: 'sine', arc: [0, 0.020, 0] });
      b.hold(1, { noise: 0 });
    }

    // ---------- descend + grip ----------
    b.markPhase('descend');
    const win = b.openContact(def.id);
    if (unsteady) {
      b.go(5, at(C0, { dx: inw * 0.006, dz: -0.005, dy: 0.030, dyaw: inw * 0.03 }), { ease: 'cubic', noise: pickLow });
      b.go(2, at(C0, { dy: 0.045, dyaw: -inw * 0.03 }), { ease: 'cubic', noise: pickLow });
      b.go(6, C0, { ease: 'cubic', noise: N('tiny') });
    } else {
      b.go(12, C0, { ease: 'sine' });
    }
    cyc.attempts++;
    b.attachHere(def.id, { holdFrames: unsteady ? 5 : 4, rampFrames: unsteady ? 4 : 3 });
    b.closeContact(win);

    // ---------- lift ----------
    b.markPhase('lift');
    const lift = unsteady ? at(C0, { dy: 0.132, dx: inw * 0.004, dyaw: inw * 0.015 }) : at(C0, { dy: 0.134 });
    if (unsteady) b.go(7, lift, { ease: 'cubic', noise: N('med'), yawArc: inw * 0.02 });
    else b.go(8, lift, { ease: 'sine' });

    // ---------- transfer ----------
    b.markPhase('transfer');
    if (unsteady) {
      // Lateral overshoot stays on the arm's own side of the row; inward
      // swings would put the wrist into the other arm's centre slot.
      b.go(7, at(HP, { dx: s * 0.042, dz: 0.040, dy: 0.100, dyaw: s * 0.16 }), { ease: 'sine', noise: N('strong'), yawArc: -s * 0.05 });
      b.go(4, at(HP, { dx: s * 0.008, dz: -0.018, dy: -0.032, dyaw: -s * 0.10 }), { ease: 'cubic', noise: N('strong') });
      b.go(4, HP, { ease: 'cubic', noise: N('med') });
      b.hold(2, { noise: N('strong'), env: 'hill' });
    } else {
      b.go(17, HP, { ease: 'sine', arc: [0, 0.085, 0] });
      b.hold(2, { noise: 0 });
    }

    // ---------- lower, optional abort, release ----------
    let winP = null;
    if (unsteady && hasAbort) {
      cyc.aborted = true;
      b.markPhase('lower-1');
      const abort1 = at(CP, { dx: s * 0.012, dz: 0.012, dy: 0.058, dyaw: s * 0.18 });
      b.go(6, abort1, { ease: 'sine', noise: N('low') });
      b.hold(3, { noise: N('low'), env: 'hill' });
      b.beat('abort placement, yaw still off');
      b.markPhase('recover');
      const reHover = at(HP, { dx: s * 0.006, dz: -0.012, dy: 0.028, dyaw: -s * 0.08 });
      b.go(6, reHover, { ease: 'cubic', noise: N('strong') });
      b.hold(1, { noise: N('strong'), env: 'hill' });
      b.markPhase('lower-2');
      winP = b.openContact(def.id);
      b.go(6, CP, { ease: 'cubic', noise: N('tiny'), yawArc: s * 0.04 });
      b.releaseHere(def.id, { holdFrames: 4, rampFrames: 4 });
    } else {
      b.markPhase('lower');
      winP = b.openContact(def.id);
      if (unsteady) b.go(6, CP, { ease: 'cubic', noise: N('low'), yawArc: -s * 0.04 });
      else b.go(9, CP, { ease: 'sine' });
      b.releaseHere(def.id, { holdFrames: 4, rampFrames: unsteady ? 4 : 3 });
    }

    // ---------- retract + settle ----------
    b.markPhase('retract');
    if (unsteady) {
      b.go(5, at(HP, { dx: s * 0.008, dz: 0.010, dy: 0.010, dyaw: s * 0.02 }), { ease: 'out', noise: N('med') });
      b.hold(2, { noise: N('med'), env: 'hill' });
    } else {
      b.go(5, at(HP, { dy: 0.012 }), { ease: 'sine' });
      b.hold(2, { noise: 0 });
    }
    b.markPhase('settle');
    if (winP) b.closeContact(winP);
    b.endCycle();
  }

  b.finishAtPark(parkEnd, unsteady ? 12 : 13, { ease: unsteady ? 'cubic' : 'sine', noise: unsteady ? N('med') : 0 });
  return b;
}

function solveArm(side, prog) {
  let warm = warmStart()[side];
  if (!warm) {
    const ev0 = evaluateProgram(prog, 0);
    const r0 = solveIK(side, { pos: ev0.pos, yaw: ev0.yaw }, undefined, { ...IK_OPTS, maxIter: 400 });
    if (!r0.converged) return { ok: false, reason: `no start pose for ${side}` };
    warm = r0.q.slice();
  }
  const qs = [], fks = [], iter = [];
  let maxPos = 0, maxRot = 0, iterSum = 0, iterMax = 0;
  for (let f = 0; f < prog.frameCount; f++) {
    const ev = evaluateProgram(prog, f);
    const target = { pos: ev.pos, yaw: ev.yaw };
    let r = solveIK(side, target, warm, IK_OPTS);
    if (!r.converged) r = solveIK(side, target, warm, { ...IK_OPTS, maxIter: 500, maxStep: 0.5 });
    if (!r.converged) {
      return { ok: false, reason: `IK miss ${side} frame ${f} (${ev.phase}): ${r.posErr.toExponential(1)} m` };
    }
    const fk = r.fk || forwardKinematics(side, r.q);
    const pe = poseError(side, r.q, target, fk);
    maxPos = Math.max(maxPos, pe.posErr); maxRot = Math.max(maxRot, pe.rotErr);
    iterSum += r.iter; iterMax = Math.max(iterMax, r.iter);
    qs.push(r.q.slice()); fks.push(fk); iter.push(r.iter);
    warm = r.q.slice();
  }
  return { ok: true, qs, fks, iter, maxPos, maxRot, meanIter: iterSum / prog.frameCount, iterMax };
}

function buildTrajectory({ comp, programs, solved, input, seed, attempt, noiseGain }) {
  const totalFrames = programs.totalFrames;
  const links = {};
  for (const side of SIDES) Object.assign(links, programs.arms[side].letterLinks);
  const frames = [];
  for (let f = 0; f < totalFrames; f++) {
    const t = +(f / FPS).toFixed(6);
    const arms = {};
    for (const side of SIDES) {
      const ev = evaluateProgram(programs.arms[side], f);
      const q = solved[side].qs[f];
      const fk = solved[side].fks[f];
      const yaw = wrapAngle(fk.yaw);
      const cycleId = ev.cycleIndex >= 0 ? programs.arms[side].cycles[ev.cycleIndex].id : null;
      arms[side] = {
        q: q.slice(), vacuum: +ev.vacuum.toFixed(6),
        tip: fk.tip.map((v) => +v.toFixed(9)), yaw: +yaw.toFixed(9),
        phase: ev.phase, cycle: cycleId,
        target: ev.pos.map((v) => +v.toFixed(9)), targetYaw: +wrapAngle(ev.yaw).toFixed(9),
        fk, yawCmd: yaw, res: { posErr: solved[side].maxPos, rotErr: solved[side].maxRot },
      };
    }
    const letters = {};
    for (const def of comp.defs) {
      const link = links[def.id];
      const side = link.side;
      const fk = arms[side].fk;
      const pick = { pos: [def.pick.x, TH / 2, def.pick.z], yaw: def.pick.yaw, held: false };
      const place = { pos: [def.place.x, TH / 2, def.place.z], yaw: def.place.yaw, held: false };
      let st;
      if (f < link.attachFrame) st = pick;
      else if (f < link.releaseFrame) {
        const [gx, gy] = def.gripLocal; const phi = fk.yaw; const c = Math.cos(phi), s = Math.sin(phi);
        st = { pos: [fk.tip[0] - (gx * c - gy * s), fk.tip[1] - TH / 2, fk.tip[2] - (-gx * s - gy * c)], yaw: wrapAngle(phi), held: true };
      } else st = place;
      letters[def.id] = { pos: st.pos.map((v) => +v.toFixed(9)), yaw: +st.yaw.toFixed(9), held: st.held };
    }
    frames.push({ t, arms, letters });
  }

  const cyclesOut = {}, contactOut = {}, beats = [];
  for (const side of SIDES) {
    const prog = programs.arms[side];
    cyclesOut[side] = prog.cycles.map((c) => ({
      id: c.id, letterId: c.letterId, attempts: c.attempts, missed: c.missed || 0, aborted: !!c.aborted,
      startFrame: c.startFrame, endFrame: c.endFrame, attachFrame: c.attachFrame, releaseFrame: c.releaseFrame,
      start: +(c.startFrame / FPS).toFixed(4), end: +(c.endFrame / FPS).toFixed(4),
      attach: +(c.attachFrame / FPS).toFixed(4), release: +(c.releaseFrame / FPS).toFixed(4),
      phases: c.phases,
    }));
    contactOut[side] = prog.contactWindows.map((w) => ({
      letterId: w.letterId, startFrame: w.startFrame, endFrame: w.endFrame,
      start: +(w.startFrame / FPS).toFixed(4), end: +(w.endFrame / FPS).toFixed(4),
    }));
    for (const bt of prog.beats) beats.push({ t: bt.t, frame: bt.f, side, text: bt.text });
  }
  beats.sort((a, b) => a.frame - b.frame || (a.side < b.side ? -1 : 1));

  const attempts = {}, aborts = {};
  for (const side of SIDES) {
    const cs = programs.arms[side].cycles;
    attempts[side] = cs.map((c) => ({ id: c.id, ch: comp.defs.find((d) => d.id === c.letterId).ch, attempts: c.attempts }));
    aborts[side] = cs.filter((c) => c.aborted).map((c) => c.id);
  }
  const stats = {
    text: input.text, style: input.style, palette: input.palette, seed, attempt, scale: comp.scale, noiseGain,
    duration: +(totalFrames / FPS).toFixed(3), frameCount: totalFrames,
    finishTimes: { L: +(programs.arms.L.finishFrame / FPS).toFixed(3), R: +(programs.arms.R.finishFrame / FPS).toFixed(3) },
    failedAttempts: SIDES.reduce((n, s) => n + programs.arms[s].cycles.filter((c) => c.missed).length, 0),
    abortedPlacements: SIDES.reduce((n, s) => n + programs.arms[s].cycles.filter((c) => c.aborted).length, 0),
    attempts, aborts,
    rowWidth: +comp.rowWidth.toFixed(4),
    cameraZoom: +comp.camera.zoom.toFixed(3),
    ik: Object.fromEntries(SIDES.map((s) => [s, { maxPosErr: solved[s].maxPos, maxRotErr: solved[s].maxRot, meanIter: +solved[s].meanIter.toFixed(2), maxIter: solved[s].iterMax }])),
  };
  const letterDefs = comp.defs.map((d) => ({
    id: d.id, index: d.index, side: d.side, ch: d.ch, color: d.color,
    width: d.width, depth: d.depth, gripLocal: d.gripLocal, sealedRadius: d.sealedRadius,
    pick: d.pick, place: d.place, scale: d.scale, disc: false,
  }));
  const rich = {
    name: 'generated', version: 1, text: input.text, style: input.style, palette: input.palette,
    word: input.text, fps: FPS, duration: stats.duration, frameCount: totalFrames,
    scale: comp.scale, rowWidth: stats.rowWidth,
    camera: comp.camera, letterDefs, cycles: cyclesOut, contactWindows: contactOut, beats, frames, stats,
  };
  return rich;
}

function stripForDisk(rich) {
  return {
    ...rich,
    frames: rich.frames.map((fr) => ({
      t: fr.t,
      arms: {
        L: stripArm(fr.arms.L), R: stripArm(fr.arms.R),
      },
      letters: fr.letters,
    })),
  };
}
function stripArm(a) {
  return {
    q: a.q.map((v) => +v.toFixed(10)), vacuum: a.vacuum, tip: a.tip, yaw: a.yaw,
    phase: a.phase, cycle: a.cycle, target: a.target, targetYaw: a.targetYaw,
  };
}

// Main entry. Returns { ok, trajectory, validation, error }.
export function generateTrajectory({ text, style = 'unsteady', palette = 'split', seed = 1 } = {}) {
  const norm = normalizeText(text);
  if (!norm.ok) return { ok: false, code: 'BAD_TEXT', error: norm.error };
  if (!['unsteady', 'steady'].includes(style)) return { ok: false, code: 'BAD_STYLE', error: 'Unknown motion style.' };
  if (!['split', 'blue', 'gold'].includes(palette)) return { ok: false, code: 'BAD_PALETTE', error: 'Unknown palette.' };
  const n = norm.letterCount;
  const preferred = n <= 2 ? 1.22 : n <= 4 ? 1.10 : 1.0;
  const natural = layoutRow(norm.text, preferred);
  let scale0 = preferred;
  if (natural.rowWidth > DEFAULT_MAX_ROW_WIDTH) scale0 *= DEFAULT_MAX_ROW_WIDTH / natural.rowWidth;
  scale0 = Math.min(preferred, +scale0.toFixed(3));
  if (scale0 < MIN_SCALE) {
    return { ok: false, code: 'TOO_WIDE', error: `"${norm.text}" is too wide for the table. Trim a letter or two.` };
  }

  const input = { text: norm.text, style, palette };
  const attemptLog = [];
  let lastErrors = [];
  const staggerSeq = style === 'unsteady' ? [7, 23, 41] : [6, 18, 30];
  let bestScale = scale0;
  for (let attempt = 0; attempt < 18; attempt++) {
    const scaleIdx = Math.floor(attempt / staggerSeq.length);
    let scale = scale0;
    for (let k = 0; k < scaleIdx; k++) scale = nextScale(scale);
    if (scale < MIN_SCALE) break;
    const stagger = staggerSeq[attempt % staggerSeq.length];
    const tempo = attempt < 9 ? 1 : attempt < 15 ? 1.2 : 1.42;
    const attemptSeed = (seed + attempt * 7717) >>> 0;
    const noiseGain = style === 'unsteady' ? Math.max(0.55, 1 - attempt * 0.035) : 0;
    const comp = buildComposition(norm.text, { scale, palette });
    const tag = `s${scale}/st${stagger}`;
    const sg = scatterMinGap(comp.defs);
    if (sg.overlap || sg.gap < 0.02) {
      lastErrors = [`scatter tiles too close (${sg.a}/${sg.b})`];
      attemptLog.push(`${tag}: scatter gap ${sg.gap.toFixed(3)} (${sg.a}/${sg.b})`);
      continue;
    }
    if (comp.rowWidth > DEFAULT_MAX_ROW_WIDTH + 0.005) {
      lastErrors = ['row too wide for the camera'];
      attemptLog.push(`${tag}: row too wide (${comp.rowWidth.toFixed(2)} m)`);
      continue;
    }
    const arms = {
      L: buildArm({ side: 'L', defs: comp.arms.L, style, seed: attemptSeed, noiseGain, stagger, tempo }),
      R: buildArm({ side: 'R', defs: comp.arms.R, style, seed: attemptSeed + 13, noiseGain, stagger, tempo }),
    };
    const finishFrames = { L: arms.L.finishFrame ?? 0, R: arms.R.finishFrame ?? 0 };
    const totalFrames = Math.max(finishFrames.L, finishFrames.R) + HOLD_FRAMES;
    const programs = { arms, finishFrames, totalFrames };
    for (const side of SIDES) {
      const b = arms[side];
      for (const c of b.cycles) {
        if (c.attachFrame === null || c.releaseFrame === null) throw new Error('internal: cycle missing attach/release');
        b.letterLinks[c.letterId] = { arm: side, side, attachFrame: c.attachFrame, releaseFrame: c.releaseFrame, cycleId: c.id, cycleIndex: b.cycles.indexOf(c) };
      }
      padProgram(b, totalFrames);
    }
    const solved = {};
    let ok = true, reason = '';
    for (const side of SIDES) {
      const res = solveArm(side, arms[side]);
      if (!res.ok) { ok = false; reason = res.reason; break; }
      solved[side] = res;
    }
    if (!ok) {
      attemptLog.push(`${tag}: ${reason}`);
      lastErrors = [reason];
      continue;
    }
    const rich = buildTrajectory({ comp, programs, solved, input, seed: attemptSeed, attempt, noiseGain });
    const val = validateTrajectory(rich);
    if (val.ok) {
      const disk = stripForDisk(rich);
      disk.stats = {
        ...disk.stats,
        validation: {
          minMargin: +val.stats.minMargin.toFixed(4), maxStep: +val.stats.maxStep.toFixed(4),
          minInterCenter: +val.stats.minInterCenter.toFixed(4), minInterSurface: +val.stats.minInterSurface.toFixed(4),
          minOther: +val.stats.minOther.toFixed(4), minLetterGap: +val.stats.minLetterGap.toFixed(4),
          minLinkY: +val.stats.minLinkY.toFixed(4), minToolY: +val.stats.minToolY.toFixed(4), minTipY: +val.stats.minTipY.toFixed(5),
          maxSwitchJump: +val.stats.maxSwitchJump.toExponential(2), overlaps: val.stats.overlaps,
        },
        attemptsLog: attemptLog,
        stagger, tempo,
      };
      return { ok: true, trajectory: disk, validation: val, comp };
    }
    attemptLog.push(`${tag}: invalid: ${val.errors.slice(0, 2).join(' / ')}`);
    lastErrors = val.errors;
    bestScale = scale;
  }
  return {
    ok: false, code: 'GENERATION_FAILED',
    error: 'Could not lay out a clean take for that text. Try fewer or narrower letters.',
    details: { errors: lastErrors, attempts: attemptLog },
  };
}

export { evaluateProgram, MAX_LETTERS, normalizeText, layoutRow, buildComposition, scatterMinGap, buildArm, solveArm, warmStart, HOLD_FRAMES };
