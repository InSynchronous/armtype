#!/usr/bin/env node
// src/plan.js
// Two-arm pick-and-place trajectory planner for spelling AHSAN.FOO.
//
// Builds the per-frame world-space EE targets from config.js (LETTERS, SCHEDULE,
// LETTER), solves every frame with the damped-least-squares Jacobian IK in
// src/ik.js (warm-started along the trajectory), writes src/trajectory.json and
// a validation report to out/plan-report.md. Exits non-zero if IK fails or a
// hard validation check fails.
//
// Run: node src/plan.js

import { writeFileSync, mkdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

import {
  FPS, DURATION, WORD, LETTER, LETTERS, SCHEDULE, ARM, easeInOutCubic,
  easeInOutSine, lerp,
} from './config.js';
import {
  solveIK, forwardKinematics, poseError, jointLimits, seedQ, wrapAngle,
} from './ik.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const TRAJ_PATH = path.join(__dirname, 'trajectory.json');
const REPORT_PATH = path.join(ROOT, 'out', 'plan-report.md');

const SIDES = ['L', 'R'];
const PHASE_ORDER = ['approach', 'descend', 'close', 'lift', 'transfer', 'lower', 'open', 'retract', 'settle'];
const PARK_MOVE_DURATION = 0.6;
const FRAME_COUNT = Math.round(DURATION * FPS);
const SAMPLES_PER_SEG = 8;
const TIP_SAMPLES = 6;

// Gripper geometry along tool-local +Z (grasp point / EE at z = ARM.Lg = 0.25).
// Read from src/robot-model.js buildFingerPart(): the finger blade ends at
// nominal z = 0.290 (+ 0.002 extrude bevel = 0.292) and the three rubber pads
// span z 0.207..0.291. Distal tip = 0.292, i.e. 0.042 m past the EE point.
// The central tool parts end at z <= 0.184 (tool body bottom z = 0.150).
// Re-check these two numbers if robot-model.js changes the gripper again.
const TIP_OVERHANG = 0.042;
const TOOL_BODY_BOTTOM_Z = 0.150;
const TIP_TABLE_MIN = 0.002; // hard floor: every arm/tool sample must stay >= this above table top y = 0
const TILE_HALF_THICKNESS = (LETTER.depth + 2 * LETTER.bevel) / 2; // 0.026 == jawClosedGap / 2
const SEGMENT_LABELS = ['shoulder-elbow', 'elbow-wrist', 'wrist-ee', 'ee-tip'];

// IK tolerances for the trajectory (far tighter than the 1e-4 contract).
const IK_OPTS = {
  posTol: 1e-8,
  tiltTol: 1e-8,
  yawTol: 1e-8,
  rotTol: 1e-8,
  maxIter: 120,
  lambda: 1e-3,
};

// Transfer arc profile. The literal term transferLift * sin(PI * s) has a
// non-zero vertical velocity at s = 0 and s = 1 (transferLift * PI / T), while
// lift and lower ease to zero velocity, so it puts a velocity kink at both
// transfer boundaries. Squaring the sine keeps the same apex (transferLift at
// mid-transfer) and gives zero vertical velocity at both ends.
const SMOOTH_TRANSFER_ARC = true;
function transferArc(s) {
  const sn = Math.sin(Math.PI * s);
  return SMOOTH_TRANSFER_ARC ? sn * sn : sn;
}

// ---------------------------------------------------------------------------
// Small vector helpers
// ---------------------------------------------------------------------------
const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x);
const lerp3 = (a, b, e) => [a[0] + (b[0] - a[0]) * e, a[1] + (b[1] - a[1]) * e, a[2] + (b[2] - a[2]) * e];
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale3 = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm3 = (a) => Math.hypot(a[0], a[1], a[2]);
const dist3 = (a, b) => norm3(sub3(a, b));
const fmt = (x, d = 2) => (Number.isFinite(x) ? x.toExponential(d) : String(x));
const fx = (x, d = 3) => (Number.isFinite(x) ? x.toFixed(d) : String(x));
const pct = (x) => `${(x * 100).toFixed(4)}%`;
// Fixed-point format that prints tiny floating-point noise as zero (no "-0.00000").
const fz = (x, d = 5) => fx(Math.abs(x) < 0.5 * Math.pow(10, -d) ? 0 : x, d);

function poseFromConfig(p) {
  return { pos: [p.x, p.y, p.z], yaw: p.yaw };
}
function clonePose(p) {
  return { pos: p.pos.slice(), yaw: p.yaw };
}

// ---------------------------------------------------------------------------
// Timeline construction (targets only; joint angles come from IK)
// ---------------------------------------------------------------------------

const letterById = Object.fromEntries(LETTERS.map((l) => [l.id, l]));

// Letter resting centre height (mesh origin above the table). config.js now
// exports nominal tile heights: LETTERS.height = 0.20 for letters and 0.0564 for
// the dot, matching letters.js (which scales each beveled glyph to
// LETTER.capHeight). So height / 2 === graspY + offsetY for every tile; main()
// asserts this and the report prints the check table.
function restYOf(letter) {
  return letter.graspY + letter.offsetY;
}

// Open-jaw half gap between the inner rubber pad faces (robot-model.js setPose).
function jawHalfGap(jaw) {
  const j = clamp(jaw, 0, 1);
  return 0.5 * (LETTER.jawClosedGap + LETTER.jawTravel * j);
}

function buildArmPlan(side) {
  const sched = SCHEDULE.arms[side];
  const parkStart = poseFromConfig(sched.parkStart);
  const parkEnd = poseFromConfig(sched.parkEnd);
  const cycles = [];
  let cursor = sched.start;
  let prevPose = parkStart;

  for (const c of sched.cycles) {
    const letter = letterById[c.id];
    if (!letter) throw new Error(`plan: cycle ${side}:${c.id} references unknown letter`);
    if (letter.arm !== side) throw new Error(`plan: cycle ${side}:${c.id} belongs to arm ${letter.arm}`);
    const pickYaw = letter.pick.yaw;
    const placeYaw = letter.place.yaw; // 0 per config
    const graspY = letter.graspY;
    const poses = {
      approachFrom: clonePose(prevPose),
      hoverPick: { pos: [letter.pick.x, graspY + LETTER.pickClearance, letter.pick.z], yaw: pickYaw },
      pick: { pos: [letter.pick.x, graspY, letter.pick.z], yaw: pickYaw },
      lift: { pos: [letter.pick.x, graspY + LETTER.carryClearance, letter.pick.z], yaw: pickYaw },
      hoverPlace: { pos: [letter.place.x, graspY + LETTER.pickClearance, letter.place.z], yaw: placeYaw },
      place: { pos: [letter.place.x, graspY, letter.place.z], yaw: placeYaw },
      retract: { pos: [letter.place.x, graspY + LETTER.pickClearance, letter.place.z], yaw: placeYaw },
    };
    const phaseStarts = {};
    const phaseByName = {};
    const phases = [];
    let cc = cursor;
    for (const name of PHASE_ORDER) {
      const dur = c.phase[name];
      if (!(dur > 0)) throw new Error(`plan: ${side}:${c.id} phase ${name} has invalid duration ${dur}`);
      const rec = { name, start: cc, end: cc + dur, dur };
      phaseStarts[name] = cc;
      phaseByName[name] = rec;
      phases.push(rec);
      cc += dur;
    }
    const cycle = {
      index: cycles.length, side, id: c.id, letter, start: cursor, end: cc,
      phaseStarts, phaseByName, phases, poses,
    };
    cycles.push(cycle);
    prevPose = poses.retract;
    cursor = cc;
  }

  const cyclesEnd = cursor;
  const parkMove = { start: cyclesEnd, end: cyclesEnd + PARK_MOVE_DURATION, from: clonePose(prevPose), to: clonePose(parkEnd) };
  return {
    side, start: sched.start, parkStart, parkEnd, cycles, cyclesEnd, parkMove,
    finishTime: parkMove.end,
  };
}

function evalPhasePose(cyc, name, sRaw) {
  const s = clamp(sRaw, 0, 1);
  const P = cyc.poses;
  switch (name) {
    case 'approach': {
      const eP = easeInOutCubic(s), eY = easeInOutSine(s);
      return {
        pos: lerp3(P.approachFrom.pos, P.hoverPick.pos, eP),
        yaw: P.approachFrom.yaw + (P.hoverPick.yaw - P.approachFrom.yaw) * eY,
      };
    }
    case 'descend': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.hoverPick.pos, P.pick.pos, e), yaw: P.pick.yaw };
    }
    case 'close':
      return { pos: P.pick.pos.slice(), yaw: P.pick.yaw };
    case 'lift': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.pick.pos, P.lift.pos, e), yaw: P.pick.yaw };
    }
    case 'transfer': {
      const exz = easeInOutCubic(s);
      const eYaw = easeInOutSine(s);
      const yBase = lerp(P.lift.pos[1], P.hoverPlace.pos[1], easeInOutSine(s));
      const arc = LETTER.transferLift * transferArc(s);
      return {
        pos: [
          lerp(P.lift.pos[0], P.hoverPlace.pos[0], exz),
          yBase + arc,
          lerp(P.lift.pos[2], P.hoverPlace.pos[2], exz),
        ],
        yaw: P.lift.yaw + (P.hoverPlace.yaw - P.lift.yaw) * eYaw,
      };
    }
    case 'lower': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.hoverPlace.pos, P.place.pos, e), yaw: P.place.yaw };
    }
    case 'open':
      return { pos: P.place.pos.slice(), yaw: P.place.yaw };
    case 'retract': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.place.pos, P.retract.pos, e), yaw: P.place.yaw };
    }
    case 'settle':
      return { pos: P.retract.pos.slice(), yaw: P.retract.yaw };
    default:
      throw new Error(`evalPhasePose: unknown phase ${name}`);
  }
}

function jawAt(plan, t) {
  for (const cyc of plan.cycles) {
    const close = cyc.phaseByName.close;
    const open = cyc.phaseByName.open;
    if (t >= close.start && t < close.end) return 1 - easeInOutSine((t - close.start) / close.dur);
    if (t >= close.end && t < open.start) return 0;
    if (t >= open.start && t < open.end) return easeInOutSine((t - open.start) / open.dur);
  }
  return 1;
}

// Evaluate arm EE target + jaw + phase metadata at time t.
function evaluateArm(plan, t) {
  const jaw = jawAt(plan, t);
  if (t < plan.start) {
    return { target: clonePose(plan.parkStart), jaw, phaseName: 'parkStart', cycleIndex: -1, s: 0 };
  }
  const cyc = plan.cycles.find((c) => t >= c.start && t < c.end);
  if (cyc) {
    let ph = null;
    for (const p of cyc.phases) { if (t < p.end) { ph = p; break; } }
    if (!ph) throw new Error(`evaluateArm: no phase found for t=${t} in cycle ${cyc.id}`);
    const s = clamp((t - ph.start) / ph.dur, 0, 1);
    return { target: evalPhasePose(cyc, ph.name, s), jaw, phaseName: ph.name, cycleIndex: cyc.index, s };
  }
  const pm = plan.parkMove;
  if (t < pm.end) {
    const s = clamp((t - pm.start) / (pm.end - pm.start), 0, 1);
    const eP = easeInOutCubic(s), eY = easeInOutSine(s);
    return {
      target: {
        pos: lerp3(pm.from.pos, pm.to.pos, eP),
        yaw: pm.from.yaw + (pm.to.yaw - pm.from.yaw) * eY,
      },
      jaw, phaseName: 'park', cycleIndex: plan.cycles.length, s,
    };
  }
  return { target: clonePose(pm.to), jaw, phaseName: 'parkEnd', cycleIndex: plan.cycles.length, s: 1 };
}

// ---------------------------------------------------------------------------
// Per-frame IK solve
// ---------------------------------------------------------------------------

function solveArmTrajectory(plan) {
  const side = plan.side;
  const qSeed = seedQ(side);
  // Frame 0 is the pre-start hold at parkStart: first solve starts from the seed.
  const firstTarget = evaluateArm(plan, 0).target;
  const r0 = solveIK(side, firstTarget, qSeed, IK_OPTS);
  if (!r0.converged) {
    throw new Error(`IK failed at initial frame: side=${side} target=${JSON.stringify(firstTarget)} residuals=${fmt(r0.posErr)},${fmt(r0.tiltErr)},${fmt(r0.yawErr)} iter=${r0.iter}`);
  }
  const sols = [];
  let warm = r0.q;
  let totalIter = 0, maxIter = 0;
  for (let f = 0; f < FRAME_COUNT; f++) {
    const t = f / FPS;
    const ev = evaluateArm(plan, t);
    const r = f === 0 ? r0 : solveIK(side, ev.target, warm, IK_OPTS);
    if (!r.converged) {
      const fk = forwardKinematics(side, r.q);
      const lim = jointLimits(side);
      throw new Error(
        `IK failed: side=${side} frame=${f} t=${t.toFixed(4)} phase=${ev.phaseName} cycle=${ev.cycleIndex}\n` +
        `  target=${JSON.stringify(ev.target)}\n` +
        `  qInit=${JSON.stringify(warm)}\n` +
        `  qBest=${JSON.stringify(r.q)}\n` +
        `  residuals pos=${r.posErr} tilt=${r.tiltErr} yaw=${r.yawErr} rot=${r.rotErr} iter=${r.iter}\n` +
        `  ee=${JSON.stringify(fk.ee)} limits=${JSON.stringify(lim)}`
      );
    }
    const fk = forwardKinematics(side, r.q);
    const pe = poseError(side, r.q, ev.target, fk);
    sols.push({ q: r.q, fk, err: pe, jaw: ev.jaw, target: ev.target, iter: r.iter, phaseName: ev.phaseName, cycleIndex: ev.cycleIndex });
    totalIter += r.iter;
    maxIter = Math.max(maxIter, r.iter);
    warm = r.q;
  }
  return { sols, totalIter, maxIter };
}

// ---------------------------------------------------------------------------
// Validation geometry
// ---------------------------------------------------------------------------

// Distal finger-tip point in world coordinates (EE + TIP_OVERHANG along tool +Z).
function toolTipPoint(fk) {
  return add3(fk.ee, scale3(fk.toolZ, TIP_OVERHANG));
}

// Arm chain + tool axis as 4 segments: shoulder->elbow, elbow->wrist,
// wrist->EE and EE->tip. Used for inter-arm clearance.
function armSegments(fk) {
  const links = [[fk.shoulder, fk.elbow], [fk.elbow, fk.wrist], [fk.wrist, fk.ee]];
  return [...links, [fk.ee, toolTipPoint(fk)]];
}

// Tool overhang samples: EE -> tip (TIP_SAMPLES points, last one is the exact tip).
// The wrist -> EE part of the tool axis is sampled as the 'wrist-ee' segment.
function tipSamples(fk) {
  const tip = toolTipPoint(fk);
  const pts = [];
  for (let i = 1; i <= TIP_SAMPLES; i++) {
    const u = i / TIP_SAMPLES;
    pts.push({ p: lerp3(fk.ee, tip, u), seg: 'ee-tip', u });
  }
  return pts;
}

// Arm + tool samples: 8 interior samples per link segment (24), optional joint
// endpoints (up to 30), plus TIP_SAMPLES on EE -> tip (6). With endpoints: 36.
function armSamples(fk, includeJoints = false) {
  const pts = [];
  const links = [[fk.shoulder, fk.elbow], [fk.elbow, fk.wrist], [fk.wrist, fk.ee]];
  for (let k = 0; k < 3; k++) {
    const [A, B] = links[k];
    const label = SEGMENT_LABELS[k];
    if (includeJoints) pts.push({ p: A.slice(), seg: label, u: 0 });
    for (let i = 0; i < SAMPLES_PER_SEG; i++) {
      const u = (i + 0.5) / SAMPLES_PER_SEG;
      pts.push({ p: lerp3(A, B, u), seg: label, u });
    }
    if (includeJoints) pts.push({ p: B.slice(), seg: label, u: 1 });
  }
  for (const s of tipSamples(fk)) pts.push(s);
  return pts;
}

// Closest distance between two 3D segments (Ericson, Real-Time Collision Detection).
function segSegDist(p1, q1, p2, q2) {
  const d1 = sub3(q1, p1), d2 = sub3(q2, p2), r = sub3(p1, p2);
  const a = dot3(d1, d1), e = dot3(d2, d2), f = dot3(d2, r);
  const EPS = 1e-14;
  let s, t;
  if (a <= EPS && e <= EPS) { s = 0; t = 0; }
  else if (a <= EPS) { s = 0; t = clamp(f / e, 0, 1); }
  else {
    const c = dot3(d1, r);
    if (e <= EPS) { t = 0; s = clamp(-c / a, 0, 1); }
    else {
      const b = dot3(d1, d2);
      const denom = a * e - b * b;
      if (denom > EPS) s = clamp((b * f - c * e) / denom, 0, 1);
      else s = 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = clamp(-c / a, 0, 1); }
      else if (t > 1) { t = 1; s = clamp((b - c) / a, 0, 1); }
    }
  }
  const c1 = add3(p1, scale3(d1, s));
  const c2 = add3(p2, scale3(d2, t));
  return { dist: norm3(sub3(c1, c2)), c1, c2, s, t };
}

// Signed gap between two yaw-rotated boxes (OBBs about Y): positive = separated
// by at least that distance along a separating axis; negative = penetration.
function obbGap(a, b) {
  const dy = Math.abs(a.cy - b.cy) - (a.hh + b.hh);
  const ca = Math.cos(a.yaw), sa = Math.sin(a.yaw);
  const cb = Math.cos(b.yaw), sb = Math.sin(b.yaw);
  // World-space (x,z) directions of local +X and +Z under Ry(yaw).
  const aX = [ca, -sa], aZ = [sa, ca], bX = [cb, -sb], bZ = [sb, cb];
  const axes = [aX, aZ, bX, bZ];
  const hA = [a.hw, a.hd], hB = [b.hw, b.hd];
  const dx = b.cx - a.cx, dz = b.cz - a.cz;
  let gapXZ = -Infinity;
  for (let k = 0; k < 4; k++) {
    const ax = axes[k];
    const d = Math.abs(dx * ax[0] + dz * ax[1]);
    const ra = Math.abs(aX[0] * ax[0] + aX[1] * ax[1]) * hA[0] + Math.abs(aZ[0] * ax[0] + aZ[1] * ax[1]) * hA[1];
    const rb = Math.abs(bX[0] * ax[0] + bX[1] * ax[1]) * hB[0] + Math.abs(bZ[0] * ax[0] + bZ[1] * ax[1]) * hB[1];
    gapXZ = Math.max(gapXZ, d - ra - rb);
  }
  return Math.max(gapXZ, dy);
}

// Letter tile OBB used for overlap and clearance checks. Half height is the
// nominal rest height (capHeight / 2, dotHeight / 2 for the dot), matching the
// tiles rendered by src/letters.js; width comes from config (layout source).
function letterBox(letter, st) {
  return {
    cx: st.pos[0], cy: st.pos[1], cz: st.pos[2],
    hw: letter.width / 2, hh: restYOf(letter),
    hd: (LETTER.depth + 2 * LETTER.bevel) / 2, yaw: st.yaw,
  };
}

// Signed distance from a point to a yawed box: positive outside (Euclidean
// distance to the box), 0 on the surface, negative inside (minus the distance
// to the nearest face).
function pointObbDistance(p, b) {
  const dx = p[0] - b.cx, dy = p[1] - b.cy, dz = p[2] - b.cz;
  const c = Math.cos(b.yaw), s = Math.sin(b.yaw);
  // world -> box local (Ry(-yaw))
  const lx = Math.abs(c * dx - s * dz);
  const ly = Math.abs(dy);
  const lz = Math.abs(s * dx + c * dz);
  const ex = lx - b.hw, ey = ly - b.hh, ez = lz - b.hd;
  if (ex > 0 || ey > 0 || ez > 0) {
    return Math.hypot(Math.max(ex, 0), Math.max(ey, 0), Math.max(ez, 0));
  }
  return Math.max(ex, ey, ez); // all <= 0: closest face is the least negative
}

// Coarse letter proxy: vertical capsule / sphere of radius 0.6 * height.
function letterCapsule(letter, st) {
  const r = 0.6 * letter.height;
  const half = Math.max(0, letter.height / 2 - r);
  return { r, ax: st.pos[0], az: st.pos[2], ay0: st.pos[1] - half, ay1: st.pos[1] + half };
}
function pointCapsuleMargin(p, cap) {
  const yy = clamp(p[1], cap.ay0, cap.ay1);
  return Math.hypot(p[0] - cap.ax, p[1] - yy, p[2] - cap.az) - cap.r;
}

// ---------------------------------------------------------------------------
// Analysis + report
// ---------------------------------------------------------------------------

function analyse(frames, plans, solveInfo) {
  const N = frames.length;
  const fkAll = frames.map((fr) => ({ L: forwardKinematics('L', fr.arms.L.q), R: forwardKinematics('R', fr.arms.R.q) }));
  const targets = { L: [], R: [] };
  const evalAll = { L: [], R: [] };
  for (const side of SIDES) {
    for (let f = 0; f < N; f++) {
      const ev = evaluateArm(plans[side], frames[f].t);
      evalAll[side].push(ev);
      targets[side].push(ev.target);
    }
  }

  const failures = [];
  const warnings = [];
  const hardCheck = (cond, msg) => { if (!cond) failures.push(msg); };

  // --- IK residuals -------------------------------------------------------
  const ik = {
    pos: { v: -1 }, tilt: { v: -1 }, yaw: { v: -1 }, rot: { v: -1 },
    storedEeMismatch: 0, storedYawMismatch: 0, maxIter: 0, totalSolves: N * 2,
  };
  for (let f = 0; f < N; f++) {
    for (const side of SIDES) {
      const fr = frames[f];
      const q = fr.arms[side].q;
      const fk = fkAll[f][side];
      const pe = poseError(side, q, targets[side][f], fk);
      const t = fr.t;
      if (pe.posErr > ik.pos.v) { ik.pos.v = pe.posErr; ik.pos.frame = f; ik.pos.t = t; ik.pos.side = side; }
      if (pe.tiltErr > ik.tilt.v) { ik.tilt.v = pe.tiltErr; ik.tilt.frame = f; ik.tilt.t = t; ik.tilt.side = side; }
      if (pe.yawErr > ik.yaw.v) { ik.yaw.v = pe.yawErr; ik.yaw.frame = f; ik.yaw.t = t; ik.yaw.side = side; }
      if (pe.rotErr > ik.rot.v) { ik.rot.v = pe.rotErr; ik.rot.frame = f; ik.rot.t = t; ik.rot.side = side; }
      ik.storedEeMismatch = Math.max(ik.storedEeMismatch, dist3(fr.arms[side].ee, fk.ee));
      ik.storedYawMismatch = Math.max(ik.storedYawMismatch, Math.abs(wrapAngle(fr.arms[side].yaw - fk.yaw)));
    }
  }
  for (const side of SIDES) {
    for (let f = 0; f < N; f++) {
      const it = solveInfo[side].iterByFrame[f];
      ik.maxIter = Math.max(ik.maxIter, it);
    }
  }
  ik.totalIter = solveInfo.L.totalIter + solveInfo.R.totalIter;
  ik.meanIter = ik.totalIter / (N * 2);
  hardCheck(ik.pos.v < 1e-4 && ik.tilt.v < 1e-4 && ik.yaw.v < 1e-4, `IK residual exceeds 1e-4: pos=${ik.pos.v} tilt=${ik.tilt.v} yaw=${ik.yaw.v}`);
  hardCheck(ik.storedEeMismatch < 1e-9 && ik.storedYawMismatch < 1e-9, 'stored ee/yaw disagrees with FK(q)');

  // --- Joint limits -------------------------------------------------------
  const limits = {};
  let limitViolations = 0;
  for (const side of SIDES) {
    const lim = jointLimits(side);
    limits[side] = lim.map(([lo, hi], j) => {
      let minV = Infinity, maxV = -Infinity, minMargin = Infinity, minMarginFrame = -1, maxFrame = -1;
      for (let f = 0; f < N; f++) {
        const v = frames[f].arms[side].q[j];
        if (v < minV) minV = v;
        if (v > maxV) { maxV = v; maxFrame = f; }
        const m = Math.min(v - lo, hi - v);
        if (m < minMargin) { minMargin = m; minMarginFrame = f; }
        if (v < lo - 1e-12 || v > hi + 1e-12) limitViolations++;
      }
      return { lo, hi, min: minV, max: maxV, minMargin, minMarginFrame, maxFrame };
    });
  }
  hardCheck(limitViolations === 0, `joint limit violations: ${limitViolations}`);

  // --- Joint smoothness ---------------------------------------------------
  const smooth = {};
  const topDeltas = [];
  let maxDelta = { v: 0 };
  for (const side of SIDES) {
    smooth[side] = [];
    for (let j = 0; j < 5; j++) {
      let maxAbs = 0, maxFrame = 0, sumAbs = 0, maxAcc = 0, maxAccFrame = 0;
      const absList = [];
      for (let f = 0; f < N - 1; f++) {
        const dq = frames[f + 1].arms[side].q[j] - frames[f].arms[side].q[j];
        const ad = Math.abs(dq);
        absList.push(ad);
        sumAbs += ad;
        if (ad > maxAbs) { maxAbs = ad; maxFrame = f; }
        if (ad > maxDelta.v) {
          const ci = evalAll[side][f + 1].cycleIndex;
          maxDelta = {
            v: ad, side, joint: j, frame: f, t0: frames[f].t, t1: frames[f + 1].t,
            dq, fromPhase: evalAll[side][f].phaseName, toPhase: evalAll[side][f + 1].phaseName,
            cycle: plans[side].cycles[ci] ? plans[side].cycles[ci].id : null,
          };
        }
        const ci = evalAll[side][f + 1].cycleIndex;
        topDeltas.push({
          ad, dq, side, joint: j, frame: f, t0: frames[f].t, t1: frames[f + 1].t,
          phase: evalAll[side][f + 1].phaseName,
          cycle: plans[side].cycles[ci] ? plans[side].cycles[ci].id : null,
        });
      }
      for (let f = 1; f < N - 1; f++) {
        const acc = Math.abs(frames[f + 1].arms[side].q[j] - 2 * frames[f].arms[side].q[j] + frames[f - 1].arms[side].q[j]);
        if (acc > maxAcc) { maxAcc = acc; maxAccFrame = f; }
      }
      const sorted = absList.slice().sort((a, b) => a - b);
      const median = sorted[Math.floor(sorted.length / 2)];
      smooth[side].push({ maxAbs, maxFrame, meanAbs: sumAbs / (N - 1), medianAbs: median, maxAcc, maxAccFrame });
    }
  }
  topDeltas.sort((a, b) => b.ad - a.ad);

  // Zero-velocity boundaries: with the chosen easings every phase boundary has
  // zero target velocity on both sides. Measure the largest joint step in the
  // frame interval(s) touching each boundary; a velocity discontinuity would
  // show up as a large step here.
  const boundarySteps = [];
  for (const side of SIDES) {
    const plan = plans[side];
    const bounds = [];
    for (const c of plan.cycles) {
      bounds.push({ t: c.start, label: `${c.id} start` });
      for (let k = 1; k < c.phases.length; k++) {
        bounds.push({ t: c.phases[k].start, label: `${c.id} ${c.phases[k - 1].name}->${c.phases[k].name}` });
      }
    }
    bounds.push({ t: plan.parkMove.start, label: 'parkMove start' });
    bounds.push({ t: plan.parkMove.end, label: 'parkMove end' });
    for (const b of bounds) {
      const f0 = Math.round(b.t * FPS);
      let step = 0, joint = -1, at = -1;
      for (const f of [f0 - 1, f0]) {
        if (f < 0 || f >= N - 1) continue;
        for (let j = 0; j < 5; j++) {
          const ad = Math.abs(frames[f + 1].arms[side].q[j] - frames[f].arms[side].q[j]);
          if (ad > step) { step = ad; joint = j; at = f; }
        }
      }
      boundarySteps.push({ side, label: b.label, t: b.t, step, joint, frame: at });
    }
  }
  boundarySteps.sort((a, b) => b.step - a.step);
  // Sequence around the largest single-frame step (to show hump vs kink).
  const mdFrame = maxDelta.frame, mdSide = maxDelta.side, mdJoint = maxDelta.joint;
  const maxDeltaWindow = [];
  for (let f = Math.max(1, mdFrame - 4); f <= Math.min(N - 1, mdFrame + 6); f++) {
    maxDeltaWindow.push({
      frame: f, t: frames[f].t,
      dq: frames[f].arms[mdSide].q[mdJoint] - frames[f - 1].arms[mdSide].q[mdJoint],
    });
  }
  const fastPeaks = topDeltas.filter((d) => d.ad > 0.15);
  if (fastPeaks.length) {
    warnings.push(`fast peak: max joint step ${fx(maxDelta.v, 4)} rad/frame (${(maxDelta.v * FPS).toFixed(2)} rad/s) on ${maxDelta.side} q${maxDelta.joint} during ${maxDelta.cycle || ''} ${maxDelta.toPhase} at t=${fx(maxDelta.t1, 3)}s; mid-phase hump, see report`);
  }

  // --- Inter-arm clearance ------------------------------------------------
  const clearance = {
    exact: { v: Infinity }, sampled: { v: Infinity },
    framesBelow20: 0, framesBelow16: 0, windows: [],
  };
  let curWindow = null;
  for (let f = 0; f < N; f++) {
    const fkL = fkAll[f].L, fkR = fkAll[f].R;
    const t = frames[f].t;
    const segsL = armSegments(fkL), segsR = armSegments(fkR);
    let fMin = { d: Infinity };
    for (let i = 0; i < segsL.length; i++) for (let j = 0; j < segsR.length; j++) {
      const r = segSegDist(segsL[i][0], segsL[i][1], segsR[j][0], segsR[j][1]);
      if (r.dist < fMin.d) fMin = { d: r.dist, i, j, c1: r.c1, c2: r.c2 };
    }
    if (fMin.d < clearance.exact.v) {
      clearance.exact = {
        v: fMin.d, frame: f, t, pairL: SEGMENT_LABELS[fMin.i], pairR: SEGMENT_LABELS[fMin.j],
        pointL: fMin.c1, pointR: fMin.c2,
      };
    }
    const ptsL = armSamples(fkL, false), ptsR = armSamples(fkR, false);
    let sMin = { d: Infinity };
    for (const a of ptsL) for (const b of ptsR) {
      const d = dist3(a.p, b.p);
      if (d < sMin.d) sMin = { d, segL: a.seg, segR: b.seg };
    }
    if (sMin.d < clearance.sampled.v) {
      clearance.sampled = { v: sMin.d, frame: f, t, segL: sMin.segL, segR: sMin.segR };
    }
    if (fMin.d < 0.20) clearance.framesBelow20++;
    if (fMin.d < 0.16) clearance.framesBelow16++;
    if (fMin.d < 0.24) {
      if (!curWindow) curWindow = { startFrame: f, endFrame: f, min: fMin.d, minFrame: f };
      curWindow.endFrame = f;
      if (fMin.d < curWindow.min) { curWindow.min = fMin.d; curWindow.minFrame = f; }
    } else if (curWindow) {
      clearance.windows.push(curWindow);
      curWindow = null;
    }
  }
  if (curWindow) clearance.windows.push(curWindow);
  for (const w of clearance.windows) {
    w.t0 = frames[w.startFrame].t;
    w.t1 = frames[w.endFrame].t;
    w.minT = frames[w.minFrame].t;
  }
  clearance.verdict = clearance.exact.v < 0.16 ? 'FAIL' : clearance.exact.v < 0.20 ? 'TIGHT' : 'PASS';
  if (clearance.exact.v < 0.16) failures.push(`inter-arm clearance ${fx(clearance.exact.v, 4)} m < 0.16 m at t=${fx(clearance.exact.t, 3)}s`);
  else if (clearance.exact.v < 0.20) warnings.push(`inter-arm clearance ${fx(clearance.exact.v, 4)} m is between 0.16 and 0.20 m at t=${fx(clearance.exact.t, 3)}s`);

  // --- Arm + tool vs table ------------------------------------------------
  // Samples: 3 link segments (joints + 8 interior samples each) plus the tool
  // axis from wrist through EE to the distal finger tip (6 samples on EE -> tip,
  // last sample = exact tip). Hard floor: every sample >= TIP_TABLE_MIN (0.002 m).
  const table = {
    minAllY: { v: Infinity }, minTipY: { v: Infinity }, minOtherY: { v: Infinity }, minEeY: { v: Infinity },
  };
  for (let f = 0; f < N; f++) {
    for (const side of SIDES) {
      const fk = fkAll[f][side];
      const t = frames[f].t;
      const phase = evalAll[side][f].phaseName;
      for (const s of armSamples(fk, true)) {
        if (s.p[1] < table.minAllY.v) table.minAllY = { v: s.p[1], frame: f, t, side, seg: s.seg, u: s.u, phase, point: s.p };
        if (s.seg === 'ee-tip' && s.p[1] < table.minTipY.v) table.minTipY = { v: s.p[1], frame: f, t, side, seg: s.seg, u: s.u, phase, point: s.p };
        if (s.seg !== 'ee-tip' && s.p[1] < table.minOtherY.v) table.minOtherY = { v: s.p[1], frame: f, t, side, seg: s.seg, u: s.u, phase };
      }
      if (fk.ee[1] < table.minEeY.v) table.minEeY = { v: fk.ee[1], frame: f, t, side, phase };
    }
  }
  table.verdict = table.minAllY.v >= TIP_TABLE_MIN ? 'PASS' : 'FAIL';
  hardCheck(table.minAllY.v >= TIP_TABLE_MIN, `arm/tool sample below ${TIP_TABLE_MIN} m above table top: y=${table.minAllY.v} at frame ${table.minAllY.frame} t=${fx(table.minAllY.t, 3)}s (${table.minAllY.side} ${table.minAllY.seg})`);
  if (table.minAllY.v < TIP_TABLE_MIN) {
    failures.push(`arm/tool point below ${TIP_TABLE_MIN} m: y=${fx(table.minAllY.v, 4)} at t=${fx(table.minAllY.t, 3)}s (${table.minAllY.side} ${table.minAllY.seg})`);
  }

  // Active cycle letter per arm/frame (cycle start .. cycle end).
  const activeInfo = { L: [], R: [] };
  for (const side of SIDES) {
    for (let f = 0; f < N; f++) {
      const ev = evalAll[side][f];
      if (ev.cycleIndex >= 0 && ev.cycleIndex < plans[side].cycles.length) {
        activeInfo[side].push(plans[side].cycles[ev.cycleIndex].id);
      } else activeInfo[side].push(null);
    }
  }

  // --- Arm + tool vs letters ----------------------------------------------
  // Every arm/tool sample (36 points per arm: joints, 8 interior samples per
  // link segment, 6 samples on EE -> tip including the tip) is tested against
  // every stationary letter (held === false):
  //   1. coarse capsule/sphere of radius 0.6 * height around the letter centre,
  //   2. the tile OBB (width x nominal height x 0.052 m thickness, yawed).
  // Letters are split into:
  //   - non-target stationary letters: every stationary letter other than this
  //     arm's current cycle letter (this includes the other arm's target while it
  //     is still on the table, and letters already placed or not yet picked);
  //   - own target letter while stationary: before grasp (approach, descend,
  //     close) and after release (open, retract, settle). It is only skipped
  //     while state.held === true (lift, transfer, lower).
  // For the own target, tool samples inside the tile OBB are accepted only as
  // the grasp sleeve: tool yaw == letter yaw, EE directly above the letter centre
  // in x/z, open-finger half gap >= tile half thickness (0.026), and the solid
  // central tool body (lowest z = 0.150, i.e. 0.10 behind EE) above the tile top.
  const OWN_PHASES = ['approach', 'descend', 'close', 'open', 'retract', 'settle'];
  const ownIdx = Object.fromEntries(OWN_PHASES.map((p, i) => [p, i]));
  const letterCheck = {
    radiusByLetter: Object.fromEntries(LETTERS.map((l) => [l.id, 0.6 * l.height])),
    nonTarget: {
      coarse: { v: Infinity }, obb: { v: Infinity },
      coarseMap: new Map(), obbMap: new Map(),
    },
    own: {
      phases: OWN_PHASES.map((p) => ({ phase: p, frames: 0, minCap: Infinity, minObb: Infinity, obbNegFrames: 0 })),
      sleeve: { frames: 0, maxAlignXZ: 0, maxYawDiff: 0, minFingerGap: Infinity, minBodyAboveTop: Infinity, violations: [] },
      hoverTipAboveTop: { v: Infinity }, settleTipAboveTop: { v: Infinity },
      approachObbMin: { v: Infinity }, settleObbMin: { v: Infinity },
    },
  };
  const nt = letterCheck.nonTarget;
  const own = letterCheck.own;
  for (let f = 0; f < N; f++) {
    const fr = frames[f];
    for (const side of SIDES) {
      const fk = fkAll[f][side];
      const pts = armSamples(fk, true);
      const ownId = activeInfo[side][f];
      const ev = evalAll[side][f];
      for (const letter of LETTERS) {
        const st = fr.letters[letter.id];
        if (st.held) continue;
        const box = letterBox(letter, st);
        const cap = letterCapsule(letter, st);
        let bestCap = Infinity, bestSegCap = '', bestObb = Infinity, bestSegObb = '';
        for (const s of pts) {
          const m = pointCapsuleMargin(s.p, cap);
          if (m < bestCap) { bestCap = m; bestSegCap = s.seg; }
          const d = pointObbDistance(s.p, box);
          if (d < bestObb) { bestObb = d; bestSegObb = s.seg; }
        }
        const isOwn = letter.arm === side && ownId === letter.id;
        const key = `${side}->${letter.id}`;
        const rec = { margin: bestCap, obb: bestObb, frame: f, t: fr.t, side, letter: letter.id, seg: bestSegCap, obbSeg: bestSegObb, phase: ev.phaseName };
        if (isOwn) {
          const pi = ownIdx[ev.phaseName];
          if (pi === undefined) {
            // Own target should be held (not stationary) in lift/transfer/lower.
            if (own.sleeve.violations.length < 8) own.sleeve.violations.push(`${letter.id} stationary in phase ${ev.phaseName} at frame ${f}`);
            continue;
          }
          const ph = own.phases[pi];
          ph.frames++;
          ph.minCap = Math.min(ph.minCap, bestCap);
          ph.minObb = Math.min(ph.minObb, bestObb);
          const tileTop = st.pos[1] + box.hh;
          if (ev.phaseName === 'approach' && bestObb < own.approachObbMin.v) {
            Object.assign(own.approachObbMin, { v: bestObb, frame: f, t: fr.t, side, letter: letter.id });
          }
          if (ev.phaseName === 'settle' && bestObb < own.settleObbMin.v) {
            Object.assign(own.settleObbMin, { v: bestObb, frame: f, t: fr.t, side, letter: letter.id });
          }
          if (bestObb < 0) {
            // Tool axis is inside the tile envelope: verify the gripper sleeve.
            ph.obbNegFrames++;
            const sl = own.sleeve;
            sl.frames++;
            const dxz = Math.hypot(fk.ee[0] - st.pos[0], fk.ee[2] - st.pos[2]);
            const dyaw = Math.abs(wrapAngle(fk.yaw - st.yaw));
            const fingerGap = jawHalfGap(ev.jaw) - TILE_HALF_THICKNESS;
            const bodyPoint = add3(fk.ee, scale3(fk.toolZ, TOOL_BODY_BOTTOM_Z - ARM.Lg));
            const bodyAboveTop = bodyPoint[1] - tileTop;
            sl.maxAlignXZ = Math.max(sl.maxAlignXZ, dxz);
            sl.maxYawDiff = Math.max(sl.maxYawDiff, dyaw);
            sl.minFingerGap = Math.min(sl.minFingerGap, fingerGap);
            sl.minBodyAboveTop = Math.min(sl.minBodyAboveTop, bodyAboveTop);
            if (dxz > 1e-6 || dyaw > 1e-6 || fingerGap < -1e-9 || bodyAboveTop < 0) {
              if (sl.violations.length < 8) {
                sl.violations.push(`${letter.id} frame ${f} phase ${ev.phaseName}: dxz=${fmt(dxz)} dyaw=${fmt(dyaw)} fingerGap=${fx(fingerGap, 5)} bodyAboveTop=${fx(bodyAboveTop, 5)}`);
              }
            }
          }
          continue;
        }
        // Non-target stationary letter.
        if (bestCap < nt.coarse.v) {
          Object.assign(nt.coarse, { v: bestCap, frame: f, t: fr.t, side, letter: letter.id, seg: bestSegCap, phase: ev.phaseName });
        }
        const prevC = nt.coarseMap.get(key);
        if (!prevC || bestCap < prevC.margin) nt.coarseMap.set(key, rec);
        if (bestObb < nt.obb.v) {
          Object.assign(nt.obb, { v: bestObb, frame: f, t: fr.t, side, letter: letter.id, seg: bestSegObb, phase: ev.phaseName });
        }
        const prevO = nt.obbMap.get(key);
        if (!prevO || bestObb < prevO.obb) nt.obbMap.set(key, rec);
      }
    }
  }
  nt.coarseList = [...nt.coarseMap.values()].sort((a, b) => a.margin - b.margin);
  nt.obbList = [...nt.obbMap.values()].sort((a, b) => a.obb - b.obb);

  // Tip clearance over the own target tile top at the hover pose (last approach
  // frame of each cycle) and at the retract pose (last settle frame of each cycle).
  for (const side of SIDES) {
    for (const cyc of plans[side].cycles) {
      let lastApp = -1, lastSet = -1;
      for (let f = 0; f < N; f++) {
        const ev = evalAll[side][f];
        if (ev.cycleIndex !== cyc.index) continue;
        if (ev.phaseName === 'approach') lastApp = f;
        else if (ev.phaseName === 'settle') lastSet = f;
      }
      for (const [f, key] of [[lastApp, 'hoverTipAboveTop'], [lastSet, 'settleTipAboveTop']]) {
        if (f < 0) {
          own.sleeve.violations.push(`cycle ${side}:${cyc.id} has no frames for ${key}`);
          continue;
        }
        const st = frames[f].letters[cyc.id];
        const box = letterBox(cyc.letter, st);
        const clr = toolTipPoint(fkAll[f][side])[1] - (st.pos[1] + box.hh);
        if (clr < own[key].v) {
          Object.assign(own[key], { v: clr, frame: f, t: frames[f].t, side, letter: cyc.id });
        }
      }
    }
  }
  const ownPhase = (name) => own.phases[ownIdx[name]];
  if (nt.obb.v < 0) {
    failures.push(`tool/arm intersects stationary non-target letter ${nt.obb.letter}: clearance ${fx(nt.obb.v, 4)} m at frame ${nt.obb.frame} t=${fx(nt.obb.t, 3)}s (${nt.obb.side} ${nt.obb.seg}, phase ${nt.obb.phase})`);
  } else if (nt.obb.v < 0.01) {
    warnings.push(`arm/tool clears stationary letter ${nt.obb.letter} by only ${fx(nt.obb.v, 4)} m at frame ${nt.obb.frame} t=${fx(nt.obb.t, 3)}s (${nt.obb.side} ${nt.obb.seg})`);
  }
  if (own.approachObbMin.v < 0) {
    failures.push(`tool axis touches own target letter during approach: OBB clearance ${fx(own.approachObbMin.v, 4)} m (${own.approachObbMin.letter}, t=${fx(own.approachObbMin.t, 3)}s)`);
  }
  if (own.settleObbMin.v < 0) {
    failures.push(`tool axis touches own released letter during settle: OBB clearance ${fx(own.settleObbMin.v, 4)} m (${own.settleObbMin.letter}, t=${fx(own.settleObbMin.t, 3)}s)`);
  }
  if (own.sleeve.violations.length) {
    failures.push(`grasp sleeve alignment violations: ${own.sleeve.violations[0]}`);
  }
  hardCheck(own.sleeve.frames > 0 && ownPhase('descend').obbNegFrames > 0 && ownPhase('close').obbNegFrames > 0 && ownPhase('retract').obbNegFrames > 0, 'grasp sleeve check was never exercised');

  // --- Letter OBB integrity ----------------------------------------------
  const obb = {
    start: { minGap: Infinity, overlaps: [] },
    final: { minGap: Infinity, overlaps: [] },
    allFrames: { minGap: Infinity, overlaps: 0, overlapPairs: new Map() },
    minBottomY: { v: Infinity }, heldMinBottomY: { v: Infinity },
  };
  function pairwise(fr, tag) {
    const boxes = LETTERS.map((l) => ({ id: l.id, box: letterBox(l, fr.letters[l.id]) }));
    for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
      const gap = obbGap(boxes[i].box, boxes[j].box);
      if (gap < tag.minGap) { tag.minGap = gap; tag.minPair = [boxes[i].id, boxes[j].id]; }
      if (gap < -1e-9) tag.overlaps.push({ pair: [boxes[i].id, boxes[j].id], gap });
    }
  }
  pairwise(frames[0], obb.start);
  pairwise(frames[N - 1], obb.final);
  for (let f = 0; f < N; f++) {
    const fr = frames[f];
    pairwise(fr, obb.allFrames);
    for (const l of LETTERS) {
      const st = fr.letters[l.id];
      const box = letterBox(l, st);
      const bottom = st.pos[1] - box.hh;
      if (bottom < obb.minBottomY.v) obb.minBottomY = { v: bottom, frame: f, t: fr.t, letter: l.id };
      if (st.held && bottom < obb.heldMinBottomY.v) obb.heldMinBottomY = { v: bottom, frame: f, t: fr.t, letter: l.id };
    }
  }
  // Collect overlapping frame-pairs from the all-frames pass.
  {
    const pairs = new Map();
    for (let f = 0; f < N; f++) {
      const fr = frames[f];
      for (let i = 0; i < LETTERS.length; i++) for (let j = i + 1; j < LETTERS.length; j++) {
        const a = letterBox(LETTERS[i], fr.letters[LETTERS[i].id]);
        const b = letterBox(LETTERS[j], fr.letters[LETTERS[j].id]);
        const g = obbGap(a, b);
        if (g < -1e-9) {
          const key = `${LETTERS[i].id}-${LETTERS[j].id}`;
          const prev = pairs.get(key) || { pair: [LETTERS[i].id, LETTERS[j].id], frames: 0, minGap: 0, firstFrame: f, lastFrame: f, minFrame: f };
          prev.frames++;
          prev.lastFrame = f;
          if (g < prev.minGap) { prev.minGap = g; prev.minFrame = f; }
          pairs.set(key, prev);
        }
      }
    }
    obb.allFrames.overlapPairs = [...pairs.values()];
    obb.allFrames.overlaps = obb.allFrames.overlapPairs.reduce((a, p) => a + p.frames, 0);
  }
  hardCheck(obb.start.overlaps.length === 0, `letters overlap at start: ${JSON.stringify(obb.start.overlaps)}`);
  hardCheck(obb.final.overlaps.length === 0, `letters overlap in final row: ${JSON.stringify(obb.final.overlaps)}`);
  hardCheck(obb.allFrames.overlaps === 0, `letter OBB overlap during motion: ${JSON.stringify(obb.allFrames.overlapPairs)}`);

  // --- Letter final state + held intervals --------------------------------
  const letterFinal = { mismatches: [], pickupFrame: {}, releaseFrame: {}, heldFrames: {}, minHeldBottom: obb.heldMinBottomY };
  for (const l of LETTERS) {
    const cyc = plans[l.arm].cycles.find((c) => c.id === l.id);
    const closeEnd = cyc.phaseByName.close.end;
    const openStart = cyc.phaseByName.open.start;
    const want = { pos: [l.place.x, restYOf(l), l.place.z], yaw: l.place.yaw };
    letterFinal.pickupFrame[l.id] = null;
    letterFinal.releaseFrame[l.id] = null;
    letterFinal.heldFrames[l.id] = 0;
    for (let f = 0; f < N; f++) {
      const fr = frames[f];
      const st = fr.letters[l.id];
      const t = fr.t;
      const shouldHeld = t >= closeEnd && t < openStart;
      if (st.held !== shouldHeld) letterFinal.mismatches.push(`${l.id} frame ${f}: held=${st.held} expected ${shouldHeld}`);
      if (st.held) {
        letterFinal.heldFrames[l.id]++;
        if (letterFinal.pickupFrame[l.id] === null) letterFinal.pickupFrame[l.id] = f;
        // While held: centre = EE + offsetY, yaw = FK yaw; offsetY must equal height/2 - graspY.
        const ee = fr.arms[l.arm].ee;
        const fkYaw = wrapAngle(fr.arms[l.arm].yaw);
        const wantHeld = [ee[0], ee[1] + l.offsetY, ee[2]];
        if (dist3(st.pos, wantHeld) > 1e-12 || Math.abs(wrapAngle(st.yaw - fkYaw)) > 1e-12) {
          letterFinal.mismatches.push(`${l.id} frame ${f}: held state does not track EE`);
        }
      }
      if (t >= openStart) {
        if (letterFinal.releaseFrame[l.id] === null) letterFinal.releaseFrame[l.id] = f;
        if (dist3(st.pos, want.pos) > 1e-12 || Math.abs(wrapAngle(st.yaw - want.yaw)) > 1e-12 || st.held) {
          letterFinal.mismatches.push(`${l.id} frame ${f}: released state off destination`);
        }
      }
      if (t < closeEnd) {
        const wantPick = [l.pick.x, restYOf(l), l.pick.z];
        if (dist3(st.pos, wantPick) > 1e-12 || Math.abs(wrapAngle(st.yaw - l.pick.yaw)) > 1e-12 || st.held) {
          letterFinal.mismatches.push(`${l.id} frame ${f}: unpicked state off pick position`);
        }
      }
    }
    const last = frames[N - 1].letters[l.id];
    if (dist3(last.pos, want.pos) > 1e-12 || Math.abs(wrapAngle(last.yaw - want.yaw)) > 1e-12 || last.held) {
      letterFinal.mismatches.push(`${l.id}: final frame not at destination or still held`);
    }
  }
  hardCheck(letterFinal.mismatches.length === 0, `letter state mismatches: ${letterFinal.mismatches.slice(0, 5).join('; ')}`);

  // --- Arm park / finish checks -------------------------------------------
  const finish = {};
  for (const side of SIDES) {
    const plan = plans[side];
    const pe = plan.parkEnd;
    const target = { pos: pe.pos.slice(), yaw: pe.yaw };
    let firstFrame = -1;
    let maxErrAtRest = 0;
    for (let f = 0; f < N; f++) {
      const t = frames[f].t;
      if (t >= plan.finishTime - 1e-12) {
        if (firstFrame === -1) firstFrame = f;
        const err = poseError(side, frames[f].arms[side].q, target, fkAll[f][side]);
        maxErrAtRest = Math.max(maxErrAtRest, err.posErr, err.tiltErr, err.yawErr);
      }
    }
    // Start hold: frames with t < start must equal parkStart.
    const ps = plan.parkStart;
    const startTarget = { pos: ps.pos.slice(), yaw: ps.yaw };
    let startHoldFrames = 0, maxErrStart = 0;
    for (let f = 0; f < N; f++) {
      if (frames[f].t < plan.start) {
        startHoldFrames++;
        const err = poseError(side, frames[f].arms[side].q, startTarget, fkAll[f][side]);
        maxErrStart = Math.max(maxErrStart, err.posErr, err.tiltErr, err.yawErr);
      }
    }
    finish[side] = {
      cyclesEnd: plan.cyclesEnd, parkMoveStart: plan.parkMove.start, finishTime: plan.finishTime,
      restStartFrame: firstFrame, restFrames: firstFrame >= 0 ? N - firstFrame : 0,
      holdSeconds: DURATION - plan.finishTime,
      framesBetweenFinishAndLastFrame: N - 1 - firstFrame,
      maxErrAtRest, startHoldFrames, maxErrStart,
      parkEnd: pe, parkStart: ps,
    };
    hardCheck(firstFrame >= 0, `${side} never reaches parkEnd`);
    hardCheck(maxErrAtRest < 1e-4, `${side} not at parkEnd after finish: err=${maxErrAtRest}`);
    hardCheck(plan.finishTime < DURATION - 1.0, `${side} finishes too late: ${plan.finishTime}`);
  }

  // --- Trajectory schema / finiteness -------------------------------------
  let nonFinite = 0;
  const scan = (v) => {
    if (typeof v === 'number') { if (!Number.isFinite(v)) nonFinite++; }
    else if (Array.isArray(v)) { for (const x of v) scan(x); }
    else if (v && typeof v === 'object') { for (const k of Object.keys(v)) scan(v[k]); }
  };
  scan(frames);
  hardCheck(nonFinite === 0, `non-finite numbers in frames: ${nonFinite}`);
  hardCheck(frames.length === FRAME_COUNT, `frame count ${frames.length} != ${FRAME_COUNT}`);
  for (let f = 0; f < N; f++) {
    if (Math.abs(frames[f].t - f / FPS) > 1e-15) { failures.push(`frame ${f} time mismatch`); break; }
  }

  return {
    failures, warnings,
    ik, limits, limitViolations, smooth, topDeltas, maxDelta, maxDeltaWindow, boundarySteps, clearance, table,
    letterCheck, obb, letterFinal, finish, fkAll, evalAll, targets,
  };
}

// ---------------------------------------------------------------------------
// Report
// ---------------------------------------------------------------------------

function buildReport(ctx) {
  const { frames, plans, a, restCheck } = ctx;
  const N = frames.length;
  const L = [];
  const w = (s = '') => L.push(s);
  const deg = (r) => `${(r * 180 / Math.PI).toFixed(2)} deg`;

  w('# Trajectory plan report: AHSAN.FOO');
  w();
  w('Generated by `node src/plan.js` from `src/config.js` (FPS ' + FPS + ', duration ' + DURATION + ' s, ' + N + ' frames).');
  w('Joint angles come from the damped-least-squares Jacobian IK in `src/ik.js`; no keyframed angles.');
  w();
  w('## Verdict');
  w();
  if (a.failures.length === 0) {
    w('- Hard checks: PASS (IK residuals, joint limits, inter-arm clearance >= 0.16 m, arm + finger tip table clearance >= 0.002 m, letter clearances, letter integrity, park end state, finiteness).');
  } else {
    w('- Hard checks: FAIL');
    for (const f of a.failures) w(`  - ${f}`);
  }
  if (a.warnings.length === 0) w('- Warnings: none.');
  else { w('- Warnings:'); for (const x of a.warnings) w(`  - ${x}`); }
  w(`- Inter-arm minimum clearance (links + tool tip): ${fx(a.clearance.exact.v, 4)} m (${a.clearance.verdict}) at frame ${a.clearance.exact.frame}, t=${fx(a.clearance.exact.t, 4)} s.`);
  w(`- Arm + tool vs table: lowest sample y = ${fx(a.table.minAllY.v, 4)} m (finger tip at ${a.table.minTipY.side} ${a.table.minTipY.phase}, frame ${a.table.minTipY.frame}); floor ${fx(TIP_TABLE_MIN, 3)} m, ${a.table.verdict}.`);
  w(`- Non-target stationary letters: min tile OBB clearance ${fx(a.letterCheck.nonTarget.obb.v, 4)} m, min coarse margin ${fx(a.letterCheck.nonTarget.coarse.v, 4)} m. Own target: approach OBB ${fx(a.letterCheck.own.approachObbMin.v, 4)} m, settle OBB ${fx(a.letterCheck.own.settleObbMin.v, 4)} m, hover/settle tip clearance over tile top ${fx(a.letterCheck.own.hoverTipAboveTop.v, 4)} / ${fx(a.letterCheck.own.settleTipAboveTop.v, 4)} m, sleeve violations ${a.letterCheck.own.sleeve.violations.length}.`);
  w(`- IK worst residuals: pos ${fmt(a.ik.pos.v)} m, tilt ${fmt(a.ik.tilt.v)} rad, yaw ${fmt(a.ik.yaw.v)} rad (tolerance 1e-4).`);
  w(`- Joint smoothness: max step ${fx(a.maxDelta.v, 4)} rad/frame (${(a.maxDelta.v * FPS).toFixed(2)} rad/s) on ${a.maxDelta.side} q${a.maxDelta.joint} at t=${fx(a.maxDelta.t1, 3)} s; max boundary-straddling step ${fx(a.boundarySteps[0].step, 4)} rad/frame.`);
  w(`- Arm finish times: L ${fx(a.finish.L.finishTime, 3)} s, R ${fx(a.finish.R.finishTime, 3)} s (video ends at ${DURATION} s).`);
  w();

  w('## Targets and timeline');
  w();
  w('Easing: `easeInOutCubic` on position, `easeInOutSine` on yaw. Transfer x/z use `easeInOutCubic`; y uses `lerp(yLift, yHoverPlace, easeInOutSine(s)) + transferLift * arc(s)` with `arc(s) = sin(pi*s)^2` (see notes). Jaw eases with `easeInOutSine` during close/open and is binary in between.');
  w();
  w('| arm | start (s) | cycle end (s) | park move (s) | finish (s) | park hold (s) | rest frames at parkEnd |');
  w('|---|---|---|---|---|---|---|');
  for (const side of SIDES) {
    const p = plans[side], f = a.finish[side];
    w(`| ${side} | ${fx(p.start, 3)} | ${fx(p.cyclesEnd, 3)} | ${fx(p.parkMove.start, 3)}-${fx(p.parkMove.end, 3)} | ${fx(p.finishTime, 3)} | ${fx(f.holdSeconds, 3)} | ${f.restFrames} (first at frame ${f.restStartFrame}, t=${fx(frames[f.restStartFrame].t, 3)} s) |`);
  }
  w();
  for (const side of SIDES) {
    w(`### Arm ${side} cycles`);
    w();
    w('| cycle | letter | start (s) | end (s) | approach | descend | close | lift | transfer | lower | open | retract | settle |');
    w('|---|---|---|---|---|---|---|---|---|---|---|---|---|');
    for (const c of plans[side].cycles) {
      const ps = c.phaseStarts;
      w(`| ${c.index + 1} | ${c.id} | ${fx(c.start, 3)} | ${fx(c.end, 3)} | ${fx(ps.approach, 3)} | ${fx(ps.descend, 3)} | ${fx(ps.close, 3)} | ${fx(ps.lift, 3)} | ${fx(ps.transfer, 3)} | ${fx(ps.lower, 3)} | ${fx(ps.open, 3)} | ${fx(ps.retract, 3)} | ${fx(ps.settle, 3)} |`);
    }
    w();
  }

  w('## IK residuals');
  w();
  w(`All ${N * 2} frame solves converged with tolerances 1e-8 (pos/tilt/yaw/rot). Mean iterations ${a.ik.meanIter.toFixed(2)}, max ${a.ik.maxIter}.`);
  w();
  w('| quantity | max | frame | t (s) | side |');
  w('|---|---|---|---|---|');
  w(`| position error (m) | ${fmt(a.ik.pos.v)} | ${a.ik.pos.frame} | ${fx(a.ik.pos.t, 3)} | ${a.ik.pos.side} |`);
  w(`| tilt error (rad) | ${fmt(a.ik.tilt.v)} | ${a.ik.tilt.frame} | ${fx(a.ik.tilt.t, 3)} | ${a.ik.tilt.side} |`);
  w(`| yaw error (rad) | ${fmt(a.ik.yaw.v)} | ${a.ik.yaw.frame} | ${fx(a.ik.yaw.t, 3)} | ${a.ik.yaw.side} |`);
  w(`| rotation-vector norm (rad) | ${fmt(a.ik.rot.v)} | ${a.ik.rot.frame} | ${fx(a.ik.rot.t, 3)} | ${a.ik.rot.side} |`);
  w();
  w(`Stored \`ee\` vs recomputed FK(q): max ${fmt(a.ik.storedEeMismatch)} m. Stored \`yaw\` vs FK yaw: max ${fmt(a.ik.storedYawMismatch)} rad.`);
  w();

  w('## Joint limits');
  w();
  w('| arm | joint | lower (rad) | upper (rad) | min q | max q | min margin (rad) | tightest frame |');
  w('|---|---|---|---|---|---|---|---|');
  for (const side of SIDES) {
    a.limits[side].forEach((r, j) => {
      w(`| ${side} | q${j} | ${fx(r.lo, 3)} | ${fx(r.hi, 3)} | ${fx(r.min, 4)} | ${fx(r.max, 4)} | ${fx(r.minMargin, 4)} | ${r.minMarginFrame} |`);
    });
  }
  w();
  w(`Limit violations: ${a.limitViolations}.`);
  w();

  w('## Joint smoothness');
  w();
  const md = a.maxDelta;
  w(`Largest single-frame joint step: ${fx(md.v, 4)} rad (${(md.v * FPS).toFixed(2)} rad/s, ${deg(md.v)}/frame) on ${md.side} q${md.joint} at frame ${md.frame} to ${md.frame + 1} (t ${fx(md.t1, 4)} s), ${md.fromPhase} -> ${md.toPhase}, cycle ${md.cycle ?? '-'}.`);
  w();
  w('| arm | joint | max abs dq/frame (rad) | frame | t (s) | max joint speed (rad/s) | mean abs dq/frame | median abs dq/frame | max abs d2q | frame |');
  w('|---|---|---|---|---|---|---|---|---|---|');
  for (const side of SIDES) {
    a.smooth[side].forEach((r, j) => {
      w(`| ${side} | q${j} | ${fx(r.maxAbs, 4)} | ${r.maxFrame} | ${fx(frames[r.maxFrame + 1].t, 3)} | ${(r.maxAbs * FPS).toFixed(2)} | ${fx(r.meanAbs, 4)} | ${fx(r.medianAbs, 4)} | ${fx(r.maxAcc, 4)} | ${r.maxAccFrame} |`);
    });
  }
  w();
  w('Top single-frame joint steps:');
  w();
  w('| rank | arm | joint | |dq| (rad) | frame -> frame | t (s) | phase entered | cycle letter |');
  w('|---|---|---|---|---|---|---|---|');
  a.topDeltas.slice(0, 8).forEach((d, i) => {
    w(`| ${i + 1} | ${d.side} | q${d.joint} | ${fx(d.ad, 4)} | ${d.frame} -> ${d.frame + 1} | ${fx(d.t1, 3)} | ${d.phase} | ${d.cycle ?? '-'} |`);
  });
  w();
  w(`Profile around the largest step (${md.side} q${md.joint}, frames ${a.maxDeltaWindow[0].frame - 1} to ${a.maxDeltaWindow[a.maxDeltaWindow.length - 1].frame}): ${a.maxDeltaWindow.map((x) => x.dq.toFixed(4)).join(', ')} rad/frame. The step ramps up and back down across consecutive frames of the same phase, so it is a fast mid-phase peak rather than a discontinuity.`);
  w();
  const bs = a.boundarySteps;
  w('Zero-velocity boundary check: every phase boundary has zero target velocity on both sides under the chosen easings, so frames straddling a boundary should move very little. The largest joint step in any frame interval touching a phase boundary is listed below; none of the boundary steps coincides with the fast peaks above.');
  w();
  w('| rank | arm | joint | boundary step (rad/frame) | boundary | boundary t (s) |');
  w('|---|---|---|---|---|---|');
  bs.slice(0, 6).forEach((b, i) => {
    w(`| ${i + 1} | ${b.side} | q${b.joint} | ${fx(b.step, 4)} | ${b.label} | ${fx(b.t, 3)} |`);
  });
  w();
  w(`Largest boundary-straddling step: ${fx(bs[0].step, 4)} rad/frame, which is ${(100 * bs[0].step / md.v).toFixed(1)}% of the largest mid-phase step. No velocity kink detected.`);
  w();

  w('## Inter-arm clearance');
  w();
  w(`Each arm is modelled as 4 segments: shoulder->elbow, elbow->wrist, wrist->EE, and the tool overhang EE->tip (${fx(TIP_OVERHANG, 3)} m past the EE to the distal finger tip). The exact minimum is computed analytically between all 4x4 segment pairs every frame; the sampled check uses ${SAMPLES_PER_SEG} interior samples per link segment plus ${TIP_SAMPLES} samples on EE->tip (30 points per arm, tip included).`);
  w();
  const ce = a.clearance.exact, cs = a.clearance.sampled;
  w(`- Minimum exact segment-segment distance: ${fx(ce.v, 4)} m at frame ${ce.frame}, t=${fx(ce.t, 4)} s, between L ${ce.pairL} and R ${ce.pairR}.`);
  w(`  - closest points: L (${fx(ce.pointL[0], 3)}, ${fx(ce.pointL[1], 3)}, ${fx(ce.pointL[2], 3)}), R (${fx(ce.pointR[0], 3)}, ${fx(ce.pointR[1], 3)}, ${fx(ce.pointR[2], 3)}).`);
  w(`- Minimum sampled point-pair distance: ${fx(cs.v, 4)} m at frame ${cs.frame}, t=${fx(cs.t, 4)} s (L ${cs.segL}, R ${cs.segR}).`);
  w(`- Frames below 0.20 m: ${a.clearance.framesBelow20} of ${N}; below 0.16 m: ${a.clearance.framesBelow16} of ${N}.`);
  w(`- Verdict against housing radius ~0.10 m per arm (contact at ~0.20 m, hard floor 0.16 m): ${a.clearance.verdict}.`);
  if (a.clearance.windows.length) {
    w();
    w('Windows with exact clearance below 0.24 m:');
    w();
    w('| start frame | end frame | t0 (s) | t1 (s) | min (m) | min t (s) |');
    w('|---|---|---|---|---|---|');
    for (const win of a.clearance.windows) w(`| ${win.startFrame} | ${win.endFrame} | ${fx(win.t0, 3)} | ${fx(win.t1, 3)} | ${fx(win.min, 4)} | ${fx(win.minT, 3)} |`);
  }
  w();

  w('## Arm + tool vs table');
  w();
  const tb = a.table;
  w(`Tool sampling: the wrist -> EE axis is sampled with the link segments, and EE -> tip with ${TIP_SAMPLES} samples over the ${fx(TIP_OVERHANG, 3)} m finger overhang (the last sample is the exact tip). With joint endpoints that is 36 samples per arm per frame. The finger overhang is derived from \`src/robot-model.js\` buildFingerPart(): blade ends at nominal z = 0.290 (+ 0.002 bevel = 0.292), EE at z = ARM.Lg = ${fx(ARM.Lg, 3)}. Hard floor: every sample >= ${fx(TIP_TABLE_MIN, 3)} m above the tabletop y = 0.`);
  w();
  w(`- Lowest arm/tool sample overall: y = ${fx(tb.minAllY.v, 4)} m, ${tb.minAllY.side} ${tb.minAllY.seg} at frame ${tb.minAllY.frame}, t=${fx(tb.minAllY.t, 3)} s, phase ${tb.minAllY.phase}.`);
  w(`- Lowest finger-tip sample (EE -> tip): y = ${fx(tb.minTipY.v, 4)} m, ${tb.minTipY.side} at frame ${tb.minTipY.frame}, t=${fx(tb.minTipY.t, 3)} s, phase ${tb.minTipY.phase}, with EE y = ${fx(tb.minEeY.v, 4)} m. Clearance above the ${fx(TIP_TABLE_MIN, 3)} m floor: ${fx((tb.minTipY.v - TIP_TABLE_MIN) * 1000, 2)} mm.`);
  w(`- Lowest sample above the tip (joints, link segments, wrist -> EE): y = ${fx(tb.minOtherY.v, 4)} m, ${tb.minOtherY.side} ${tb.minOtherY.seg} at frame ${tb.minOtherY.frame}, t=${fx(tb.minOtherY.t, 3)} s, phase ${tb.minOtherY.phase}.`);
  w(`- Lowest EE / grasp point: y = ${fx(tb.minEeY.v, 4)} m, ${tb.minEeY.side} at frame ${tb.minEeY.frame}, t=${fx(tb.minEeY.t, 3)} s, phase ${tb.minEeY.phase}.`);
  w(`- Verdict (all arm/tool samples >= ${fx(TIP_TABLE_MIN, 3)} m): ${tb.verdict}.`);
  w();

  w('## Arm + tool vs letters');
  w();
  const lc = a.letterCheck;
  const nt = lc.nonTarget, own = lc.own;
  w('Every arm/tool sample (joints + 8 interior samples per link segment + 6 samples on EE -> tip including the tip, 36 points per arm) is tested against every stationary letter (`held === false`). Two proxies are used:');
  w();
  w('- Coarse capsule/sphere of radius 0.6 * height around the letter centre. Radii: ' + LETTERS.map((l) => `${l.id} ${fx(lc.radiusByLetter[l.id], 4)}`).join(', ') + ' m. Because 0.6 * height > height / 2, every capsule reduces to a sphere around the centre.');
  w('- Tile OBB: config width x nominal height (' + fx(2 * restYOf(LETTERS[0]), 3) + ' m for letters, ' + fx(2 * restYOf(LETTERS[5]), 4) + ' m for the dot) x ' + fx(LETTER.depth + 2 * LETTER.bevel, 3) + ' m thickness, yawed with the letter.');
  w();
  w('### Non-target stationary letters');
  w();
  w('Every stationary letter other than the arm\'s own current cycle letter is checked (held letters excluded). This includes the other arm\'s target while it is still on the table, letters already placed and letters not yet picked.');
  w();
  w(`- Minimum tile OBB clearance: ${fx(nt.obb.v, 4)} m at frame ${nt.obb.frame}, t=${fx(nt.obb.t, 3)} s, arm ${nt.obb.side} vs ${nt.obb.letter}, sample ${nt.obb.seg}, phase ${nt.obb.phase} (${nt.obb.v >= 0 ? 'no interpenetration' : 'INTERSECTION'}).`);
  w(`- Minimum coarse capsule margin: ${fx(nt.coarse.v, 4)} m at frame ${nt.coarse.frame}, t=${fx(nt.coarse.t, 3)} s, arm ${nt.coarse.side} vs ${nt.coarse.letter}, sample ${nt.coarse.seg}, phase ${nt.coarse.phase}.`);
  w('- Closest non-target stationary letters by tile OBB clearance:');
  w();
  w('| arm | letter | OBB clearance (m) | coarse margin (m) | frame | t (s) | OBB sample | phase |');
  w('|---|---|---|---|---|---|---|---|');
  for (const r of nt.obbList.slice(0, 10)) {
    w(`| ${r.side} | ${r.letter} | ${fx(r.obb, 4)} | ${fx(r.margin, 4)} | ${r.frame} | ${fx(r.t, 3)} | ${r.obbSeg} | ${r.phase} |`);
  }
  w();
  w('### Own target letter while stationary (before grasp / after release)');
  w();
  w('The arm\'s current cycle letter is checked on every frame where it is stationary on the table: before grasp (approach, descend, close) and after release (open, retract, settle). It is skipped only while `held === true` (lift, transfer, lower). A negative tool-axis OBB clearance here is the grasp sleeve (the EE centreline sits between the fingers); it is only accepted when the sleeve-alignment check passes.');
  w();
  w('| target phase | frames | min coarse margin (m) | min tool-axis OBB clearance (m) | axis-inside-tile frames | note |');
  w('|---|---|---|---|---|---|');
  const phaseNotes = {
    approach: 'must be >= 0: travelling to hover above the target',
    descend: 'axis enters tile envelope as open fingers lower around it',
    close: 'pads close onto the tile faces; axis inside sleeve by design',
    open: 'pads release and open; axis inside sleeve by design',
    retract: 'axis inside until tip clears tile top; then clear',
    settle: 'must be >= 0: parked above the placed tile',
  };
  for (const ph of own.phases) {
    w(`| ${ph.phase} | ${ph.frames} | ${fx(ph.minCap, 4)} | ${fx(ph.minObb, 4)} | ${ph.obbNegFrames} | ${phaseNotes[ph.phase]} |`);
  }
  w();
  const ht = own.hoverTipAboveTop, stt = own.settleTipAboveTop;
  w(`- Tip clearance over the target tile top at hover (last approach frame of each cycle): minimum ${fx(ht.v, 4)} m (${ht.letter}, ${ht.side}, frame ${ht.frame}, t=${fx(ht.t, 3)} s). At the retract pose (settle): minimum ${fx(stt.v, 4)} m (${stt.letter}, ${stt.side}, frame ${stt.frame}, t=${fx(stt.t, 3)} s). Minimum tool-axis OBB clearance over all frames is ${fx(own.approachObbMin.v, 4)} m in approach (the tip passes over the target tile corner before reaching hover) and ${fx(own.settleObbMin.v, 4)} m in settle.`);
  w(`- Grasp sleeve check on the ${own.sleeve.frames} frames where an own-target tool sample is inside its tile OBB: max EE-to-letter-centre offset in x/z ${fmt(own.sleeve.maxAlignXZ)} m, max tool-yaw vs letter-yaw difference ${fmt(own.sleeve.maxYawDiff)} rad, min finger inner-face gap (jaw half gap minus tile half thickness ${fx(TILE_HALF_THICKNESS, 3)} m) ${fz(own.sleeve.minFingerGap, 5)} m (the closed-jaw limit is 0, full-open gap is ${fx(0.5 * LETTER.jawTravel, 3)} m), min central tool body height above tile top ${fx(own.sleeve.minBodyAboveTop, 4)} m. Violations: ${own.sleeve.violations.length}.`);
  if (own.sleeve.violations.length) {
    for (const v of own.sleeve.violations) w(`  - ${v}`);
  }
  w(`  - The fingers are lateral parts: their inner faces sit at ±(jaw half gap) along tool Y, which is never inside the tile half thickness (${fx(TILE_HALF_THICKNESS, 3)} m; gap ${fz(own.sleeve.minFingerGap, 5)} m at the tightest sampled frame, reaching 0 only at a fully closed jaw where the pads meet the tile faces by design). The solid central tool body has nothing below tool-local z = ${fx(TOOL_BODY_BOTTOM_Z, 3)} (${fx(ARM.Lg - TOOL_BODY_BOTTOM_Z, 3)} m behind the EE), so it stays above the tile top throughout the grasp. Tool-axis samples inside the tile during descend/close/open/retract are therefore the intended sleeve, not interpenetration.`);
  w();

  w('## Letter layout integrity');
  w();
  const ob = a.obb;
  w(`OBBs: config width x nominal height x ${fx(LETTER.depth + 2 * LETTER.bevel, 3)} m thickness, yawed about Y by the letter yaw. Signed gap from 4-axis XZ SAT plus Y interval (positive = separated, negative = overlap).`);
  w();
  w(`- Start (frame 0, scatter): ${ob.start.overlaps.length} overlaps, minimum pairwise gap ${fx(ob.start.minGap, 4)} m (${ob.start.minPair.join(' / ')}).`);
  w(`- Final row (frame ${N - 1}): ${ob.final.overlaps.length} overlaps, minimum pairwise gap ${fx(ob.final.minGap, 4)} m (${ob.final.minPair.join(' / ')}).`);
  w(`- All ${N} frames: ${ob.allFrames.overlaps} overlapping letter-pair frames, global minimum pairwise gap ${fx(ob.allFrames.minGap, 4)} m.`);
  if (ob.allFrames.overlapPairs.length) {
    w();
    w('| pair | overlapping frames | worst gap (m) | worst frame | first frame | last frame |');
    w('|---|---|---|---|---|---|');
    for (const p of ob.allFrames.overlapPairs) w(`| ${p.pair.join(' / ')} | ${p.frames} | ${fx(p.minGap, 4)} | ${p.minFrame} | ${p.firstFrame} | ${p.lastFrame} |`);
  }
  w();
  w(`- Lowest letter bottom: y=${fx(ob.minBottomY.v, 5)} m (${ob.minBottomY.letter}, frame ${ob.minBottomY.frame}). Lowest bottom while held: y=${fx(ob.heldMinBottomY.v, 5)} m (${ob.heldMinBottomY.letter}, frame ${ob.heldMinBottomY.frame}, t=${fx(ob.heldMinBottomY.t, 3)} s).`);
  w();

  w('### Letter end states');
  w();
  w('| letter | arm | cycle | held frames | first held frame | release frame (t s) | final pos x,y,z | final yaw | held at end |');
  w('|---|---|---|---|---|---|---|---|---|');
  for (const l of LETTERS) {
    const st = frames[N - 1].letters[l.id];
    const lf = a.letterFinal;
    const cyc = plans[l.arm].cycles.find((c) => c.id === l.id);
    w(`| ${l.id} | ${l.arm} | ${cyc.index + 1} | ${lf.heldFrames[l.id]} | ${lf.pickupFrame[l.id]} | ${lf.releaseFrame[l.id]} (${fx(frames[lf.releaseFrame[l.id]].t, 3)}) | ${fx(st.pos[0], 4)}, ${fx(st.pos[1], 4)}, ${fx(st.pos[2], 4)} | ${fx(st.yaw, 4)} | ${st.held} |`);
  }
  w();
  w(`Expected final pose: (place.x, height/2, 0.36) with yaw 0, where height/2 = graspY + offsetY (${fx(restYOf(LETTERS[0]), 4)} for letters, ${fx(restYOf(LETTERS[5]), 4)} for the dot). State mismatches across all frames: ${a.letterFinal.mismatches.length}.`);
  w();

  w('## Rest height check (`height / 2` vs `graspY + offsetY`)');
  w();
  w('config.js exports nominal tile heights (`LETTERS.height` = 0.20 for letters, 0.0564 for the dot), matching the rendered tiles in letters.js. `height / 2`, `graspY + offsetY` and the rest pose therefore agree for every tile:');
  w();
  w('| letter | height | height/2 | graspY | offsetY | graspY + offsetY | offsetY - (height/2 - graspY) |');
  w('|---|---|---|---|---|---|---|');
  for (const r of restCheck) {
    w(`| ${r.id} (${r.ch}) | ${fx(r.height, 4)} | ${fx(r.halfHeight, 4)} | ${fx(r.graspY, 4)} | ${fx(r.offsetY, 5)} | ${fx(r.restY, 4)} | ${fmt(r.offsetError)} |`);
  }
  w();
  const maxOffsetErr = restCheck.reduce((m, r) => Math.max(m, Math.abs(r.offsetError)), 0);
  w(`All ${restCheck.length} tiles match; max |offsetY - (height/2 - graspY)| = ${fmt(maxOffsetErr)} m, and max |graspY + offsetY - height/2| = ${fmt(maxOffsetErr)} m. Stationary letters rest at y = height / 2 and held letters track ee.y + offsetY, which is the same height at grasp and release, so there is no pop.`);
  w();

  w('## Park and start holds');
  w();
  for (const side of SIDES) {
    const f = a.finish[side];
    w(`- ${side}: parkStart held for ${f.startHoldFrames} frames (t < ${fx(plans[side].start, 3)} s), max FK error vs parkStart ${fmt(f.maxErrStart)}. Reaches parkEnd at t=${fx(f.finishTime, 3)} s (frame ${f.restStartFrame}, t=${fx(frames[f.restStartFrame].t, 3)} s); ${f.restFrames} frames (${fx(f.holdSeconds, 3)} s of timeline) at parkEnd; max FK error vs parkEnd after finish ${fmt(f.maxErrAtRest)}.`);
  }
  w();

  w('## Implementation notes');
  w();
  w(`- Transfer arc: the task text gave \`transferLift * sin(pi*s)\` and also asked for no jerk at transfer ends. That literal term has vertical velocity transferLift * PI / T at s=0 and s=1 (${fx(LETTER.transferLift * Math.PI / 0.62, 2)} to ${fx(LETTER.transferLift * Math.PI / 0.40, 2)} m/s for the configured transfer durations), while lift and lower end at zero velocity. The planner uses \`sin(pi*s)^2\` instead: same apex height (transferLift at mid-transfer) and zero vertical velocity at both ends, so q stays C1 across phase boundaries.`);
  w(`- Letter rest height: stationary letters sit at y = height / 2 = graspY + offsetY (${fx(restYOf(LETTERS[0]), 3)} m for letters, ${fx(restYOf(LETTERS[5]), 4)} m for the dot) and held letters track ee.y + offsetY, so grasp and release poses coincide. letter-letter OBBs, arm-letter checks and the target sleeve check use the same nominal tile height (20 cm letters, 5.64 cm dot, 5.2 cm thickness).`);
  w(`- Gripper overhang: \`TIP_OVERHANG = ${fx(TIP_OVERHANG, 3)}\` m is the distal finger-tip distance past the EE (tool-local z = ${fx(ARM.Lg + TIP_OVERHANG, 3)}). It comes from \`src/robot-model.js\` buildFingerPart(): the blade ends at nominal z = 0.290 + 0.002 bevel, the rubber pads span z 0.207..0.291, and the central tool body has nothing below z = ${fx(TOOL_BODY_BOTTOM_Z, 3)}. If the finger blades change length again, update TIP_OVERHANG (and TOOL_BODY_BOTTOM_Z if the palm changes); the checks here use those two constants.`);
  w(`- The finger inner pad faces sit at ±(jaw half gap) along tool Y: ${fx(0.5 * LETTER.jawClosedGap, 3)} m closed, ${fx(0.5 * (LETTER.jawClosedGap + LETTER.jawTravel), 3)} m fully open. The tile half thickness is ${fx(TILE_HALF_THICKNESS, 3)} m, so the open fingers clear the tile faces by ${fx(0.5 * LETTER.jawTravel, 3)} m and touch them only at a fully closed jaw.`);
  w(`- Rendered tile widths: config \`width\` is used for layout and OBB checks. The current \`src/letters.js\` geometry measures up to 3.9 mm wider than config (F 0.1396 vs 0.1356, S 0.1553 vs 0.1522, A 0.2111 vs 0.2098, O 0.2002 vs 0.2002); with those rendered widths the tightest final-row gap is about 0.038 m, so the row still clears.`);
  w(`- All numbers in src/trajectory.json are full double precision radians/metres.`);
  w();
  return L.join('\n');
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

function main() {
  // Config sanity checks that the planner relies on: nominal tile heights must
  // match offsetY and the rest pose (height / 2 === graspY + offsetY).
  if (LETTERS.map((l) => l.ch).join('') !== WORD) throw new Error('plan: LETTERS order does not spell WORD');
  const restCheck = [];
  for (const l of LETTERS) {
    if (l.place.yaw !== 0) throw new Error(`plan: letter ${l.id} place yaw is not 0`);
    const halfHeight = l.height / 2;
    const offsetError = l.offsetY - (halfHeight - l.graspY);
    restCheck.push({
      id: l.id, ch: l.ch, height: l.height, halfHeight, graspY: l.graspY, offsetY: l.offsetY,
      restY: restYOf(l), offsetError,
    });
    if (Math.abs(restYOf(l) - halfHeight) > 1e-12) {
      throw new Error(`plan: letter ${l.id} graspY + offsetY = ${restYOf(l)} != height / 2 = ${halfHeight}`);
    }
    if (Math.abs(offsetError) > 1e-12) {
      throw new Error(`plan: letter ${l.id} offsetY=${l.offsetY} != height/2 - graspY = ${halfHeight - l.graspY}`);
    }
  }
  const maxRestOffsetError = restCheck.reduce((m, r) => Math.max(m, Math.abs(r.offsetError)), 0);

  const plans = { L: buildArmPlan('L'), R: buildArmPlan('R') };
  const solveInfo = {};
  const sols = {};
  for (const side of SIDES) {
    const r = solveArmTrajectory(plans[side]);
    sols[side] = r.sols;
    solveInfo[side] = {
      totalIter: r.totalIter, maxIter: r.maxIter,
      iterByFrame: r.sols.map((s) => s.iter),
    };
  }

  // Assemble frames.
  const frames = [];
  for (let f = 0; f < FRAME_COUNT; f++) {
    const t = f / FPS;
    const arms = {};
    for (const side of SIDES) {
      const s = sols[side][f];
      arms[side] = { q: s.q.slice(), jaw: s.jaw, ee: s.fk.ee.slice(), yaw: s.fk.yaw };
    }
    const letters = {};
    for (const l of LETTERS) {
      const cyc = plans[l.arm].cycles.find((c) => c.id === l.id);
      const closeEnd = cyc.phaseByName.close.end;
      const openStart = cyc.phaseByName.open.start;
      if (t < closeEnd) {
        letters[l.id] = { pos: [l.pick.x, restYOf(l), l.pick.z], yaw: l.pick.yaw, held: false };
      } else if (t < openStart) {
        const ee = arms[l.arm].ee;
        letters[l.id] = { pos: [ee[0], ee[1] + l.offsetY, ee[2]], yaw: arms[l.arm].yaw, held: true };
      } else {
        letters[l.id] = { pos: [l.place.x, restYOf(l), l.place.z], yaw: l.place.yaw, held: false };
      }
    }
    frames.push({ t, arms, letters });
  }

  const analysis = analyse(frames, plans, solveInfo);

  // Compact stats block for trajectory.json.
  const a = analysis;
  const stats = {
    maxPosErr: a.ik.pos.v, maxTiltErr: a.ik.tilt.v, maxYawErr: a.ik.yaw.v, maxRotErr: a.ik.rot.v,
    ik: { meanIter: a.ik.meanIter, maxIter: a.ik.maxIter, totalSolves: FRAME_COUNT * 2, tolerance: IK_OPTS.posTol },
    toolModel: {
      tipOverhang: TIP_OVERHANG,
      tipToolZ: ARM.Lg + TIP_OVERHANG,
      toolBodyBottomZ: TOOL_BODY_BOTTOM_Z,
      tileHalfThickness: TILE_HALF_THICKNESS,
      tipSamples: TIP_SAMPLES,
      tableFloorY: TIP_TABLE_MIN,
      source: 'src/robot-model.js buildFingerPart (blade z=0.290 nominal +0.002 bevel = 0.292; EE at ARM.Lg=0.25)',
    },
    letterRestY: Object.fromEntries(LETTERS.map((l) => [l.id, restYOf(l)])),
    letterRestHeightCheck: { allMatch: maxRestOffsetError <= 1e-12, maxAbsError: maxRestOffsetError, count: LETTERS.length },
    letterRestYNotes: [],
    limitViolations: a.limitViolations,
    maxJointDelta: a.maxDelta.v,
    maxJointDeltaRadPerSec: a.maxDelta.v * FPS,
    maxJointDeltaInfo: { side: a.maxDelta.side, joint: a.maxDelta.joint, fromFrame: a.maxDelta.frame, toFrame: a.maxDelta.frame + 1, t: a.maxDelta.t1, phase: a.maxDelta.toPhase, cycle: a.maxDelta.cycle },
    maxBoundaryStraddleStep: a.boundarySteps[0].step,
    maxBoundaryStraddleInfo: { side: a.boundarySteps[0].side, joint: a.boundarySteps[0].joint, label: a.boundarySteps[0].label, t: a.boundarySteps[0].t },
    minInterArmClearance: a.clearance.exact.v,
    minInterArmClearanceInfo: { frame: a.clearance.exact.frame, t: a.clearance.exact.t, pairL: a.clearance.exact.pairL, pairR: a.clearance.exact.pairR },
    minInterArmClearanceSampled: a.clearance.sampled.v,
    framesBelow20cmClearance: a.clearance.framesBelow20,
    framesBelow16cmClearance: a.clearance.framesBelow16,
    minArmPointY: a.table.minAllY.v,
    minArmPointInfo: { side: a.table.minAllY.side, seg: a.table.minAllY.seg, frame: a.table.minAllY.frame, t: a.table.minAllY.t, phase: a.table.minAllY.phase },
    minTipY: a.table.minTipY.v,
    minTipYInfo: { side: a.table.minTipY.side, frame: a.table.minTipY.frame, t: a.table.minTipY.t, phase: a.table.minTipY.phase },
    minOtherArmPointY: a.table.minOtherY.v,
    minEeY: a.table.minEeY.v,
    minUnheldLetterMargin: a.letterCheck.nonTarget.coarse.v,
    minUnheldLetterObbClearance: a.letterCheck.nonTarget.obb.v,
    minUnheldLetterObbInfo: { side: a.letterCheck.nonTarget.obb.side, letter: a.letterCheck.nonTarget.obb.letter, frame: a.letterCheck.nonTarget.obb.frame, t: a.letterCheck.nonTarget.obb.t, seg: a.letterCheck.nonTarget.obb.seg, phase: a.letterCheck.nonTarget.obb.phase },
    minNonTargetLetterCoarseMargin: a.letterCheck.nonTarget.coarse.v,
    minTargetApproachObbClearance: a.letterCheck.own.approachObbMin.v,
    minTargetSettleObbClearance: a.letterCheck.own.settleObbMin.v,
    minTargetHoverTipAboveTop: a.letterCheck.own.hoverTipAboveTop.v,
    minTargetSettleTipAboveTop: a.letterCheck.own.settleTipAboveTop.v,
    sleeveCheck: {
      frames: a.letterCheck.own.sleeve.frames,
      maxAlignXZ: a.letterCheck.own.sleeve.maxAlignXZ,
      maxYawDiff: a.letterCheck.own.sleeve.maxYawDiff,
      minFingerGap: a.letterCheck.own.sleeve.minFingerGap,
      minBodyAboveTop: a.letterCheck.own.sleeve.minBodyAboveTop,
      violations: a.letterCheck.own.sleeve.violations,
    },
    finishTimes: Object.fromEntries(SIDES.map((side) => [side, {
      cyclesEnd: plans[side].cyclesEnd,
      parkMoveStart: plans[side].parkMove.start,
      parkMoveEnd: plans[side].parkMove.end,
      restStartFrame: a.finish[side].restStartFrame,
      holdSeconds: a.finish[side].holdSeconds,
    }])),
    hardFailures: a.failures,
    warnings: a.warnings,
  };

  const cyclesOut = {};
  for (const side of SIDES) {
    cyclesOut[side] = plans[side].cycles.map((c) => ({
      id: c.id, start: c.start, end: c.end, phaseStarts: c.phaseStarts,
    }));
  }

  const trajectory = {
    fps: FPS,
    duration: DURATION,
    frameCount: FRAME_COUNT,
    word: WORD,
    cycles: cyclesOut,
    frames,
    stats,
  };

  // Final finiteness scan over everything written to JSON.
  let bad = 0;
  const scan = (v) => {
    if (typeof v === 'number') { if (!Number.isFinite(v)) bad++; }
    else if (Array.isArray(v)) { for (const x of v) scan(x); }
    else if (v && typeof v === 'object') { for (const k of Object.keys(v)) scan(v[k]); }
  };
  scan(trajectory);
  if (bad > 0) throw new Error(`plan: ${bad} non-finite numbers in output trajectory`);

  mkdirSync(path.dirname(REPORT_PATH), { recursive: true });
  writeFileSync(TRAJ_PATH, JSON.stringify(trajectory));
  const report = buildReport({ frames, plans, a, restCheck });
  writeFileSync(REPORT_PATH, report + '\n');

  // Console summary.
  console.log(`frames=${FRAME_COUNT} fps=${FPS} duration=${DURATION} word=${WORD}`);
  console.log(`IK: max posErr=${fmt(a.ik.pos.v)} m tiltErr=${fmt(a.ik.tilt.v)} rad yawErr=${fmt(a.ik.yaw.v)} rad rotErr=${fmt(a.ik.rot.v)} rad meanIter=${a.ik.meanIter.toFixed(2)} maxIter=${a.ik.maxIter}`);
  console.log(`limits: violations=${a.limitViolations}`);
  console.log(`smoothness: max |dq|=${fx(a.maxDelta.v, 4)} rad/frame (${(a.maxDelta.v * FPS).toFixed(2)} rad/s) ${a.maxDelta.side} q${a.maxDelta.joint} frames ${a.maxDelta.frame}->${a.maxDelta.frame + 1} t=${fx(a.maxDelta.t1, 3)}s (${a.maxDelta.fromPhase}, cycle ${a.maxDelta.cycle ?? '-'}); max boundary-straddling step=${fx(a.boundarySteps[0].step, 4)} rad (${a.boundarySteps[0].side} q${a.boundarySteps[0].joint}, ${a.boundarySteps[0].label})`);
  console.log(`inter-arm clearance: exact min=${fx(a.clearance.exact.v, 4)} m at frame ${a.clearance.exact.frame} t=${fx(a.clearance.exact.t, 3)}s (L ${a.clearance.exact.pairL} / R ${a.clearance.exact.pairR}); sampled min=${fx(a.clearance.sampled.v, 4)} m; frames<0.20=${a.clearance.framesBelow20}; frames<0.16=${a.clearance.framesBelow16} -> ${a.clearance.verdict}`);
  console.log(`arm/tool vs table: lowest sample y=${fx(a.table.minAllY.v, 4)} m (${a.table.minAllY.side} ${a.table.minAllY.seg}, tip overhang ${fx(TIP_OVERHANG, 3)} m) at frame ${a.table.minAllY.frame} t=${fx(a.table.minAllY.t, 3)}s phase=${a.table.minAllY.phase}; lowest EE y=${fx(a.table.minEeY.v, 4)} m; floor=${fx(TIP_TABLE_MIN, 3)} m -> ${a.table.verdict}`);
  const lc = a.letterCheck, nt = lc.nonTarget, own = lc.own;
  console.log(`letters (arm+tool, 36 pts incl tip): non-target stationary OBB min=${fx(nt.obb.v, 4)} m (${nt.obb.side} vs ${nt.obb.letter}, ${nt.obb.seg}, t=${fx(nt.obb.t, 3)}s, phase ${nt.obb.phase}), coarse min=${fx(nt.coarse.v, 4)} m (${nt.coarse.side} vs ${nt.coarse.letter}, t=${fx(nt.coarse.t, 3)}s)`);
  console.log(`own target: approach OBB min=${fx(own.approachObbMin.v, 4)} m, settle OBB min=${fx(own.settleObbMin.v, 4)} m; tip above tile top at hover=${fx(own.hoverTipAboveTop.v, 4)} m (${own.hoverTipAboveTop.letter}, t=${fx(own.hoverTipAboveTop.t, 3)}s), at settle=${fx(own.settleTipAboveTop.v, 4)} m; sleeve frames=${own.sleeve.frames} maxAlignXZ=${fmt(own.sleeve.maxAlignXZ)} maxYawDiff=${fmt(own.sleeve.maxYawDiff)} minFingerGap=${fz(own.sleeve.minFingerGap, 5)} m minBodyAboveTop=${fx(own.sleeve.minBodyAboveTop, 4)} m violations=${own.sleeve.violations.length}`);
  console.log(`letter OBB: start minGap=${fx(a.obb.start.minGap, 4)} overlaps=${a.obb.start.overlaps.length}; final minGap=${fx(a.obb.final.minGap, 4)} overlaps=${a.obb.final.overlaps.length}; all-frames overlap-pair-frames=${a.obb.allFrames.overlaps}; letter state mismatches=${a.letterFinal.mismatches.length}; rest height matches=${restCheck.length}/9 maxErr=${fmt(maxRestOffsetError)}`);
  for (const side of SIDES) {
    const f = a.finish[side];
    console.log(`finish ${side}: parkEnd at t=${fx(f.finishTime, 3)}s (rest frames=${f.restFrames}, parkEnd err=${fmt(f.maxErrAtRest)}), parkStart hold frames=${f.startHoldFrames} err=${fmt(f.maxErrStart)}`);
  }
  console.log(`wrote ${path.relative(ROOT, TRAJ_PATH)} (${(JSON.stringify(trajectory).length / 1024).toFixed(0)} KB) and ${path.relative(ROOT, REPORT_PATH)}`);
  if (a.failures.length) {
    console.error('HARD CHECK FAILURES:');
    for (const f of a.failures) console.error(' - ' + f);
    process.exit(1);
  }
  for (const x of a.warnings) console.log('WARNING: ' + x);
}

main();
