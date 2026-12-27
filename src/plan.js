#!/usr/bin/env node
// src/plan.js
// Two-arm Franka FR3 vacuum pick-and-place planner for spelling AHSAN.FOO
// from flat glyph tiles. World: metres, Y up, bench top at y = 0.
//
// Pipeline
//   1. Build the per-arm target timeline from config.js (LETTERS, SCHEDULE,
//      LETTER): approach, descend, grip, lift, transfer, lower, release,
//      retract, settle, then a 0.6 s park move, then hold to 14 s.
//   2. For each arm, enumerate every IK branch at parkStart with a large
//      multi-seed search (src/fr3_ik.js), then propagate each branch along the
//      frame-by-frame target path with warm-started Levenberg-Marquardt. A
//      branch that converges on every frame is a "lift"; lifts that die at a
//      joint limit or fold are dropped with their failure frame recorded.
//   3. Pick the best pair of lifts (one per arm) by joint-limit margin,
//      smoothness, elbow height and inter-arm clearance; re-solve all 420
//      frames along the winner and fail loudly if any frame does not converge.
//   4. Validate everything (IK residuals, limits, smoothness, inter-arm
//      clearance, bench clearance, arm/tool vs letters, letter OBB gaps, letter
//      states, vacuum, park/finish) and write src/trajectory.json plus
//      out/plan-report.md. Exits non-zero on any hard failure.
//
// Run: node src/plan.js

import { writeFileSync, mkdirSync, readFileSync, existsSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  FPS, DURATION, WORD, LETTER, LETTERS, SCHEDULE, ROW, ROBOT, FR3_FLANGE_Z,
  easeInOutCubic, easeInOutSine, lerp,
} from './config.js';
import {
  solveIK, forwardKinematics, poseError, findSolutions, seedCandidates, wrapAngle, clamp,
} from './fr3_ik.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT = path.resolve(__dirname, '..');
const TRAJ_PATH = path.join(__dirname, 'trajectory.json');
const REPORT_PATH = path.join(ROOT, 'out', 'plan-report.md');
const FONT_PATH = path.join(ROOT, 'assets', 'fonts', 'Poppins-ExtraBold.typeface.json');

const SIDES = ['L', 'R'];
const PHASE_ORDER = ['approach', 'descend', 'grip', 'lift', 'transfer', 'lower', 'release', 'retract', 'settle'];
const CONTACT_PHASES = new Set(['descend', 'grip', 'release', 'retract']); // tool lip intentionally at the target tile
const PARK_MOVE_DURATION = 0.6;
const FRAME_COUNT = Math.round(DURATION * FPS);
const TIME_EPS = 1e-9;
const LAYER_STEP = 2; // frames between propagation layers

// Hard validation floors
const AIM_TOL = 1e-8;              // planner solve tolerance (contract 1e-4)
const HARD_IK_TOL = 1e-4;
const BENCH_FLOOR = 0.005;         // m, lowest arm/tool surface above bench top y = 0
const INTER_ARM_CENTER_MIN = 0.20; // m, capsule centreline distance
const INTER_ARM_SURFACE_MIN = 0.03; // m, capsule surface-to-surface gap
const STRADDLE_HARD_MAX = 0.25;    // rad/frame across a phase boundary (smoothness guard)
const FINISH_DEADLINE = 12.4;      // s, both arms parked
const LETTER_GAP_CUTOFF = 0.12;    // m, exact-search cutoff for far capsule/letter pairs

// Planner IK options (continuation uses pure LM; posture bias is documented in fr3_ik.js)
const IK_OPTS = {
  posTol: AIM_TOL, tiltTol: AIM_TOL, yawTol: AIM_TOL, rotTol: AIM_TOL,
  maxIter: 150, lambda: 1e-3, postureWeight: 0, maxStep: 0.35,
};

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const scale3 = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm3 = (a) => Math.hypot(a[0], a[1], a[2]);
const lerp3 = (a, b, e) => [a[0] + (b[0] - a[0]) * e, a[1] + (b[1] - a[1]) * e, a[2] + (b[2] - a[2]) * e];
const fmt = (x, d = 2) => (Number.isFinite(x) ? x.toExponential(d) : String(x));
const fx = (x, d = 3) => (Number.isFinite(x) ? x.toFixed(d) : String(x));
const fz = (x, d = 5) => fx(Math.abs(x) < 0.5 * 10 ** -d ? 0 : x, d);

const clamp01 = (x) => Math.min(1, Math.max(0, x));

// ---------------------------------------------------------------------------
// Timeline: targets, vacuum and letter states
// ---------------------------------------------------------------------------

function buildArmPlan(side) {
  const sched = SCHEDULE.arms[side];
  const parkStart = { pos: [sched.parkStart.x, sched.parkStart.y, sched.parkStart.z], yaw: sched.parkStart.yaw };
  const parkEnd = { pos: [sched.parkEnd.x, sched.parkEnd.y, sched.parkEnd.z], yaw: sched.parkEnd.yaw };
  const th = LETTER.thickness;
  const byId = Object.fromEntries(LETTERS.map((l) => [l.id, l]));
  const cycles = [];
  let cursor = sched.start;
  let prev = parkStart;
  for (const c of sched.cycles) {
    const L = byId[c.id];
    if (!L) throw new Error(`plan: cycle ${side}:${c.id} references unknown letter`);
    if (L.arm !== side) throw new Error(`plan: cycle ${side}:${c.id} belongs to arm ${L.arm}`);
    const [gx, gy] = L.gripLocal;
    const phi = L.pick.yaw;
    const cp = Math.cos(phi), sp = Math.sin(phi);
    // cup contact point over the pick: centre + Ry(yaw) * [gx, 0, -gy]
    const hx = L.pick.x + gx * cp - gy * sp;
    const hz = L.pick.z - gx * sp - gy * cp;
    const px = L.place.x + gx, pz = L.place.z - gy;
    const poses = {
      approachFrom: { pos: prev.pos.slice(), yaw: prev.yaw },
      hoverPick: { pos: [hx, th + LETTER.pickClearance, hz], yaw: phi },
      contactPick: { pos: [hx, th, hz], yaw: phi },
      lift: { pos: [hx, th + LETTER.carryClearance, hz], yaw: phi },
      hoverPlace: { pos: [px, th + LETTER.pickClearance, pz], yaw: L.place.yaw },
      contactPlace: { pos: [px, th, pz], yaw: L.place.yaw },
      retract: { pos: [px, th + LETTER.pickClearance, pz], yaw: L.place.yaw },
    };
    const phases = {};
    const phaseList = [];
    let cc = cursor;
    for (const name of PHASE_ORDER) {
      const dur = c.phase[name];
      if (!(dur > 0)) throw new Error(`plan: ${side}:${c.id} phase ${name} has invalid duration ${dur}`);
      const rec = { name, start: cc, end: cc + dur, dur };
      phases[name] = rec;
      phaseList.push(rec);
      cc += dur;
    }
    cycles.push({
      index: cycles.length, id: c.id, side, letter: L, start: cursor, end: cc,
      phases, phaseList, poses, gripEnd: phases.grip.end, releaseStart: phases.release.start,
    });
    prev = poses.retract;
    cursor = cc;
  }
  const parkMove = { start: cursor, end: cursor + PARK_MOVE_DURATION, from: { pos: prev.pos.slice(), yaw: prev.yaw }, to: parkEnd };
  return { side, start: sched.start, parkStart, parkEnd, cycles, cyclesEnd: cursor, parkMove, finishTime: parkMove.end };
}

function evalPhasePose(cyc, name, sRaw) {
  const s = clamp01(sRaw);
  const P = cyc.poses;
  switch (name) {
    case 'approach': {
      const eP = easeInOutCubic(s), eY = easeInOutSine(s);
      return { pos: lerp3(P.approachFrom.pos, P.hoverPick.pos, eP), yaw: P.approachFrom.yaw + (P.hoverPick.yaw - P.approachFrom.yaw) * eY };
    }
    case 'descend': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.hoverPick.pos, P.contactPick.pos, e), yaw: P.contactPick.yaw };
    }
    case 'grip':
      return { pos: P.contactPick.pos.slice(), yaw: P.contactPick.yaw };
    case 'lift': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.contactPick.pos, P.lift.pos, e), yaw: P.lift.yaw };
    }
    case 'transfer': {
      const exz = easeInOutCubic(s), eY = easeInOutSine(s);
      const yb = lerp(P.lift.pos[1], P.hoverPlace.pos[1], eY);
      const arc = LETTER.transferLift * Math.sin(Math.PI * s) ** 2;
      return {
        pos: [lerp(P.lift.pos[0], P.hoverPlace.pos[0], exz), yb + arc, lerp(P.lift.pos[2], P.hoverPlace.pos[2], exz)],
        yaw: lerp(P.lift.yaw, P.hoverPlace.yaw, eY),
      };
    }
    case 'lower': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.hoverPlace.pos, P.contactPlace.pos, e), yaw: P.contactPlace.yaw };
    }
    case 'release':
      return { pos: P.contactPlace.pos.slice(), yaw: P.contactPlace.yaw };
    case 'retract': {
      const e = easeInOutCubic(s);
      return { pos: lerp3(P.contactPlace.pos, P.retract.pos, e), yaw: P.retract.yaw };
    }
    case 'settle':
      return { pos: P.retract.pos.slice(), yaw: P.retract.yaw };
    default:
      throw new Error(`evalPhasePose: unknown phase ${name}`);
  }
}

// Evaluate the commanded cup-tip target { pos, yaw } and phase metadata at t.
function evaluateArm(plan, t) {
  const tc = t + TIME_EPS;
  if (tc < plan.start) {
    return { target: { pos: plan.parkStart.pos.slice(), yaw: plan.parkStart.yaw }, phase: 'parkStart', cycleIndex: -1, s: 0 };
  }
  for (const cyc of plan.cycles) {
    if (tc < cyc.end) {
      for (const ph of cyc.phaseList) {
        if (tc < ph.end) {
          const s = clamp01((t - ph.start) / ph.dur);
          return { target: evalPhasePose(cyc, ph.name, s), phase: ph.name, cycleIndex: cyc.index, s };
        }
      }
    }
  }
  const pm = plan.parkMove;
  if (tc < pm.end) {
    const s = clamp01((t - pm.start) / (pm.end - pm.start));
    return {
      target: { pos: lerp3(pm.from.pos, pm.to.pos, easeInOutCubic(s)), yaw: lerp(pm.from.yaw, pm.to.yaw, easeInOutSine(s)) },
      phase: 'park', cycleIndex: plan.cycles.length, s,
    };
  }
  return { target: { pos: pm.to.pos.slice(), yaw: pm.to.yaw }, phase: 'parkEnd', cycleIndex: plan.cycles.length, s: 1 };
}

// Vacuum command 0..1 at time t: sine ramp 0->1 over grip, hold, sine 1->0 over release.
function vacuumAt(plan, t) {
  const tc = t + TIME_EPS;
  for (const cyc of plan.cycles) {
    const { start: gs, end: ge } = cyc.phases.grip;
    const { start: rs, end: re } = cyc.phases.release;
    if (tc >= gs && tc < ge) return easeInOutSine((t - gs) / (ge - gs));
    if (tc >= ge && tc < rs) return 1;
    if (tc >= rs && tc < re) return 1 - easeInOutSine((t - rs) / (re - rs));
  }
  return 0;
}

// Letter pose + held flag at time t given the arm states (tip, commanded yaw, FK).
//   before grip end : resting at pick pose
//   [gripEnd, releaseStart) : held; centre = tip - [0, th/2, 0] - Ry(phi) * [gx, 0, -gy], yaw = phi
//   from releaseStart : resting at place pose (centre [place.x, th/2, place.z], yaw place.yaw)
function letterStateAt(letter, plan, armState, t) {
  const th = LETTER.thickness;
  const cyc = plan.cycles.find((c) => c.id === letter.id);
  const pickPose = { pos: [letter.pick.x, th / 2, letter.pick.z], yaw: letter.pick.yaw };
  const placePose = { pos: [letter.place.x, th / 2, letter.place.z], yaw: letter.place.yaw };
  if (!cyc) return { ...pickPose, held: false };
  const tc = t + TIME_EPS;
  if (tc < cyc.gripEnd) return { ...pickPose, held: false };
  if (tc < cyc.releaseStart) {
    const phi = armState.yaw; // commanded tool yaw for the frame
    const [gx, gy] = letter.gripLocal;
    const c = Math.cos(phi), s = Math.sin(phi);
    // Ry(phi) * [gx, 0, -gy] = [gx*c - gy*s, 0, -gx*s - gy*c]
    const off = [gx * c - gy * s, 0, -gx * s - gy * c];
    const tip = armState.tip;
    return {
      pos: [tip[0] - off[0], tip[1] - th / 2, tip[2] - off[2]],
      yaw: phi,
      held: true,
    };
  }
  return { ...placePose, held: false };
}

// ---------------------------------------------------------------------------
// Capsule chain (collision proxies) built from FK joint frames
// ---------------------------------------------------------------------------
// Points: [shoulder (j2), elbow (j4), forearm/wrist roll (j5), wrist (j7), flange, tip]
// Segments and ROBOT.linkRadii: shoulder-elbow, elbow-forearm, forearm-wrist,
// wrist-flange, flange-tip (tool body + cup).
const SEG_LABELS = ['shoulder-elbow', 'elbow-forearm', 'forearm-wrist', 'wrist-flange', 'flange-tip'];
const TOOL_SEG = 4;
const CUP_RADIUS = ROBOT.cupDiameter / 2;
const TOOL_RADIUS = ROBOT.linkRadii[TOOL_SEG];

function fkCapsules(fk) {
  const J = fk.joints;
  return [J[1].origin, J[3].origin, J[4].origin, J[6].origin, fk.flangePos, fk.tip];
}
const toolLipRadius = () => CUP_RADIUS; // sphere at the cup lip
const toolTaperRadius = (s) => TOOL_RADIUS * (1 - s) * (1 - s); // cup body tapers to the lip plane (own tile contact)

// ---------------------------------------------------------------------------
// Geometry: segment-segment distance, point/segment to OBB, 2D OBB gap
// ---------------------------------------------------------------------------

// Exact closest points between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection).
function segSegClosest(p1, q1, p2, q2) {
  const d1 = sub3(q1, p1), d2 = sub3(q2, p2), r = sub3(p1, p2);
  const a = dot3(d1, d1), e = dot3(d2, d2), f = dot3(d2, r);
  const EPS = 1e-18;
  let s, t;
  if (a <= EPS && e <= EPS) { s = 0; t = 0; }
  else if (a <= EPS) { s = 0; t = clamp(f / e, 0, 1); }
  else {
    const c = dot3(d1, r);
    if (e <= EPS) { t = 0; s = clamp(-c / a, 0, 1); }
    else {
      const b = dot3(d1, d2);
      const denom = a * e - b * b;
      s = denom > EPS ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = clamp(-c / a, 0, 1); }
      else if (t > 1) { t = 1; s = clamp((b - c) / a, 0, 1); }
    }
  }
  const c1 = add3(p1, scale3(d1, s));
  const c2 = add3(p2, scale3(d2, t));
  return { dist: norm3(sub3(c1, c2)), c1, c2, s, t };
}

// OBB: { c:[x,y,z], yaw, cs: cos(yaw), sn: sin(yaw), hx, hy, hz }; world = c + Ry(yaw) * local.
// Ry(yaw)*[lx,ly,lz] = [cs*lx + sn*lz, ly, -sn*lx + cs*lz]; inverse: lx = cs*dx - sn*dz, lz = sn*dx + cs*dz.
function makeBox(center, yaw, hx, hy, hz) {
  return { c: center.slice(), yaw, cs: Math.cos(yaw), sn: Math.sin(yaw), hx, hy, hz, rBound: Math.hypot(hx, hy, hz) };
}
function pointBoxDist(p, box) {
  const dx = p[0] - box.c[0], dy = p[1] - box.c[1], dz = p[2] - box.c[2];
  const lx = box.cs * dx - box.sn * dz;
  const lz = box.sn * dx + box.cs * dz;
  const ex = Math.max(0, Math.abs(lx) - box.hx);
  const ey = Math.max(0, Math.abs(dy) - box.hy);
  const ez = Math.max(0, Math.abs(lz) - box.hz);
  const inside = ex === 0 && ey === 0 && ez === 0;
  return { dist: Math.hypot(ex, ey, ez), inside };
}

// Distance between segment a-b and an OBB with an optional radius profile r(s).
// Returns the minimum of dist(axis(s), box) - r(s) over s in [0,1] (negative = penetration).
function segBoxClearance(a, b, box, radiusFn, cutoff = 0) {
  const mid = scale3(add3(a, b), 0.5);
  const halfLen = 0.5 * norm3(sub3(b, a));
  const rMax = Math.max(radiusFn(0), radiusFn(0.5), radiusFn(1));
  const dMid = pointBoxDist(mid, box).dist;
  const lowerBound = dMid - halfLen - rMax;
  if (lowerBound > cutoff) return { clearance: lowerBound, exact: false, inside: false };
  const f = (s) => {
    const p = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s];
    const q = pointBoxDist(p, box);
    return { v: q.dist - radiusFn(s), inside: q.inside };
  };
  // dense scan (handles the taper) then golden-section refine in the bracketing interval
  const NS = 48;
  let bestS = 0, bestV = Infinity, bestInside = false;
  for (let i = 0; i <= NS; i++) {
    const s = i / NS;
    const r = f(s);
    if (r.v < bestV) { bestV = r.v; bestS = s; bestInside = r.inside || bestV < 0; }
  }
  let lo = Math.max(0, bestS - 1 / NS), hi = Math.min(1, bestS + 1 / NS);
  const gr = (Math.sqrt(5) - 1) / 2;
  let x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo);
  let f1 = f(x1), f2 = f(x2);
  for (let it = 0; it < 42; it++) {
    if (f1.v < f2.v) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = f(x1); }
    else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = f(x2); }
  }
  const fs = f((lo + hi) / 2);
  if (fs.v < bestV) { bestV = fs.v; bestInside = fs.inside; }
  return { clearance: bestV, exact: true, inside: bestInside || bestV < -1e-12 };
}

// 2D convex rectangle separation in the XZ plane (same y-band).
// Returns { gap, depth, overlap } where gap >= 0 when disjoint.
function rectXZRelation(A, B) {
  // in-plane unit axes in world XZ: local x -> (cs, -sn), local z -> (sn, cs)
  const uA = [A.cs, -A.sn], wA = [A.sn, A.cs];
  const uB = [B.cs, -B.sn], wB = [B.sn, B.cs];
  const dx = B.c[0] - A.c[0], dz = B.c[2] - A.c[2];
  const axes = [uA, wA, uB, wB];
  let maxSep = -Infinity;
  for (const ax of axes) {
    const rA = Math.abs(ax[0] * uA[0] + ax[1] * uA[1]) * A.hx + Math.abs(ax[0] * wA[0] + ax[1] * wA[1]) * A.hz;
    const rB = Math.abs(ax[0] * uB[0] + ax[1] * uB[1]) * B.hx + Math.abs(ax[0] * wB[0] + ax[1] * wB[1]) * B.hz;
    const sep = Math.abs(dx * ax[0] + dz * ax[1]) - (rA + rB);
    if (sep > maxSep) maxSep = sep;
  }
  if (maxSep < 0) return { gap: 0, depth: -maxSep, overlap: true };
  // disjoint: exact Euclidean distance = min over edge pairs
  const corners = (O, u, w) => {
    const out = [];
    for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
      const lx = sx * O.hx, lz = sz * O.hz;
      out.push([O.c[0] + O.cs * lx + O.sn * lz, O.c[2] - O.sn * lx + O.cs * lz]);
    }
    return [[out[0], out[1]], [out[1], out[3]], [out[3], out[2]], [out[2], out[0]]]; // edges
  };
  const eA = corners(A, uA, wA), eB = corners(B, uB, wB);
  let best = Infinity;
  for (const [a1, a2] of eA) for (const [b1, b2] of eB) {
    const d1 = [a2[0] - a1[0], a2[1] - a1[1]], d2 = [b2[0] - b1[0], b2[1] - b1[1]];
    const r = [a1[0] - b1[0], a1[1] - b1[1]];
    const a = d1[0] * d1[0] + d1[1] * d1[1], e = d2[0] * d2[0] + d2[1] * d2[1];
    const f = d2[0] * r[0] + d2[1] * r[1], c = d1[0] * r[0] + d1[1] * r[1], b = d1[0] * d2[0] + d1[1] * d2[1];
    const denom = a * e - b * b;
    let s = denom > 1e-18 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
    let t = (b * s + f) / e;
    if (t < 0) { t = 0; s = clamp(-c / a, 0, 1); } else if (t > 1) { t = 1; s = clamp((b - c) / a, 0, 1); }
    const cx = a1[0] + s * d1[0], cz = a1[1] + s * d1[1];
    const ex = b1[0] + t * d2[0], ez = b1[1] + t * d2[1];
    const dist = Math.hypot(cx - ex, cz - ez);
    if (dist < best) best = dist;
  }
  return { gap: best, depth: 0, overlap: false };
}

// 3D gap between two flat letter boxes (always horizontal, yawed about +Y).
function flatBoxGap(A, B) {
  const vgap = Math.abs(B.c[1] - A.c[1]) - (A.hy + B.hy);
  const rel = rectXZRelation(A, B);
  if (vgap > 0) {
    if (rel.overlap) return { gap: vgap, vertical: vgap, planar: 0, overlap: false, footprintOverlap: true, mode: 'vertical' };
    return { gap: Math.hypot(vgap, rel.gap), vertical: vgap, planar: rel.gap, overlap: false, footprintOverlap: false, mode: 'diagonal' };
  }
  if (rel.overlap) return { gap: -Math.min(rel.depth, -vgap + 1e9), vertical: vgap, planar: 0, overlap: true, footprintOverlap: true, mode: 'box-overlap', depth: rel.depth };
  return { gap: rel.gap, vertical: vgap, planar: rel.gap, overlap: false, footprintOverlap: false, mode: 'planar' };
}

// ---------------------------------------------------------------------------
// IK branch enumeration and lift propagation
// ---------------------------------------------------------------------------

const _rootSeedCache = {};
function rootSeeds() {
  // 1600 deterministic scatter seeds + a structured grid over the rolled
  // branches (q2 around 0, q4 around 0, q5 across its range, q7 across its range)
  const seeds = seedCandidates(1600);
  for (const q0 of [-2.4, -1.6, -0.8, 0, 0.8, 1.6, 2.4])
    for (const q1 of [-1.2, -0.4, 0.4, 1.2])
      for (const q3 of [-2.8, -2.0, -1.2, -0.4])
        for (const q5 of [1.0, 2.2, 3.4, 4.4])
          for (const q6 of [-2.4, -1.2, 0, 1.2, 2.4])
            seeds.push({ q: [q0, q1, 0, q3, 0, q5, q6], label: 'grid' });
  return seeds;
}

function stepCostOf(dq) {
  return 0.25 * (dq / 0.25) ** 2 + (dq > 0.22 ? 40 * (dq - 0.22) ** 2 : 0);
}

// Propagate every parkStart IK branch through the timeline. Returns
// { lifts, rootCount, layers, failures } where lifts[] hold a complete
// frame-by-frame joint path qs[f] (f = 0..FRAME_COUNT-1) plus statistics.
function propagateLifts(side, plan) {
  const lim = ROBOT.limits;
  const frames = [];
  for (let f = 0; f < FRAME_COUNT; f += LAYER_STEP) frames.push(f);
  if (frames[frames.length - 1] !== FRAME_COUNT - 1) frames.push(FRAME_COUNT - 1);

  const ev0 = evaluateArm(plan, 0);
  const roots = findSolutions(side, ev0.target, { seedList: rootSeeds() });
  let layer = roots.solutions.map((s, i) => ({
    q: s.q.slice(), parent: null, steps: [], root: i, rootQ: s.q.slice(), death: null,
  }));
  const rootCount = layer.length;
  const layerSizes = [layer.length];
  const failsAt = {};
  let lastNodes = [];

  const walk = (qStart, fa, fb) => {
    let q = qStart;
    const steps = [];
    const dir = fb > fa ? 1 : -1;
    for (let f = fa + dir; ; f += dir) {
      const ev = evaluateArm(plan, f / FPS);
      const r = solveIK(side, ev.target, q, IK_OPTS);
      if (!r.converged) return { ok: false, failF: f, phase: ev.phase, cyc: plan.cycles[ev.cycleIndex]?.id || null };
      let dq = 0, dj = 0;
      for (let j = 0; j < 7; j++) { const d = Math.abs(r.q[j] - q[j]); if (d > dq) { dq = d; dj = j; } }
      steps.push({ f, dq, dj, q: r.q.slice() });
      q = r.q;
      if (f === fb) break;
    }
    return { ok: true, q, steps };
  };

  for (let k = 1; k < frames.length; k++) {
    const fa = frames[k - 1], fb = frames[k];
    const next = [];
    for (const node of layer) {
      const w = walk(node.q, fa, fb);
      if (!w.ok) {
        const key = `${w.failF}:${w.phase}:${w.cyc}`;
        failsAt[key] = (failsAt[key] || 0) + 1;
        continue;
      }
      let found = null;
      for (const b of next) {
        let dm = 0;
        for (let j = 0; j < 7; j++) dm = Math.max(dm, Math.abs(b.q[j] - w.q[j]));
        if (dm < 0.025) { found = b; break; }
      }
      if (found) {
        // Same branch reached from two roots: keep the cheaper predecessor.
        let add = 0; for (const st of w.steps) add += stepCostOf(st.dq);
        if (node.cost + add < found.cost) {
          found.cost = node.cost + add; found.parent = node; found.steps = w.steps; found.q = w.q; found.root = node.root; found.rootQ = node.rootQ;
        }
        continue;
      }
      let add = 0; for (const st of w.steps) add += stepCostOf(st.dq);
      const cost = (node.cost ?? 0) + add;
      next.push({ q: w.q, parent: node, steps: w.steps, root: node.root, rootQ: node.rootQ, cost });
    }
    if (next.length === 0) {
      lastNodes = layer.map((n) => n.q.slice());
      layer = next;
      layerSizes.push(0);
      break;
    }
    layer = next;
    layerSizes.push(layer.length);
  }

  if (layer.length === 0) return { lifts: [], rootCount, layerSizes, frames, failsAt, lastNodes };

  const lifts = [];
  const seen = new Set();
  for (const node of layer) {
    const qs = new Array(FRAME_COUNT);
    const steps = new Array(FRAME_COUNT);
    const parts = [];
    let n = node;
    while (n) { parts.push(n); n = n.parent; }
    parts.reverse();
    qs[0] = parts[0].q.slice();
    steps[0] = { f: 0, dq: 0, dj: 0 };
    for (let i = 1; i < parts.length; i++) for (const st of parts[i].steps) { qs[st.f] = st.q; steps[st.f] = st; }
    for (let f = 0; f < FRAME_COUNT; f++) if (!qs[f]) throw new Error(`internal: lift missing frame ${f}`);
    const sig = [0, 60, 120, 180, 240, 300, 360, FRAME_COUNT - 1].map((f) => qs[f].map((x) => x.toFixed(1)).join(',')).join('|');
    if (seen.has(sig)) continue;
    seen.add(sig);
    lifts.push(summariseLift(side, plan, { root: node.root, rootQ: node.rootQ, qs, steps, cost: node.cost }));
  }
  lifts.sort((a, b) => b.quality - a.quality);
  return { lifts, rootCount, layerSizes, frames, failsAt };
}

function summariseLift(side, plan, lift) {
  const lim = ROBOT.limits;
  const { qs, steps } = lift;
  let minMargin = Infinity, minMarginAt = null, maxStep = 0, maxStepAt = null, sumSq = 0, elbowMin = Infinity, elbowMax = -Infinity;
  const caps = new Array(FRAME_COUNT);
  const fks = new Array(FRAME_COUNT);
  for (let f = 0; f < FRAME_COUNT; f++) {
    const q = qs[f];
    for (let j = 0; j < 7; j++) {
      const m = Math.min(q[j] - lim[j][0], lim[j][1] - q[j]);
      if (m < minMargin) { minMargin = m; minMarginAt = { f, t: f / FPS, joint: j + 1 }; }
    }
    if (f > 0) {
      sumSq += steps[f].dq * steps[f].dq;
      if (steps[f].dq > maxStep) { maxStep = steps[f].dq; maxStepAt = { f, t: f / FPS, joint: steps[f].dj + 1 }; }
    }
    const fk = forwardKinematics(side, q);
    fks[f] = fk; caps[f] = fkCapsules(fk);
    if (f % 3 === 0) {
      const ey = fk.joints[3].origin[1];
      if (ey < elbowMin) elbowMin = ey;
      if (ey > elbowMax) elbowMax = ey;
    }
  }
  const rms = Math.sqrt(sumSq / (FRAME_COUNT - 1));
  const quality = 2.0 * Math.min(minMargin, 0.5) - 1.2 * maxStep - 8.0 * rms + 0.6 * Math.min(elbowMin, 0.6);
  return { ...lift, fks, caps, minMargin, minMarginAt, maxStep, maxStepAt, rms, elbowMin, elbowMax, quality };
}

// Inter-arm clearance between two lifts (capsule centreline distance and surface gap).
function interArmClearance(liftL, liftR, radii) {
  let best = { dist: Infinity, gap: Infinity };
  for (let f = 0; f < FRAME_COUNT; f++) {
    const A = liftL.caps[f], B = liftR.caps[f];
    for (let i = 0; i < 5; i++) {
      for (let j = 0; j < 5; j++) {
        const d = segSegClosest(A[i], A[i + 1], B[j], B[j + 1]).dist;
        const gap = d - radii[i] - radii[j];
        if (d < best.dist) best.dist = d, best.distAt = { f, t: f / FPS, segL: SEG_LABELS[i], segR: SEG_LABELS[j] };
        if (gap < best.gap) best.gap = gap, best.gapAt = { f, t: f / FPS, segL: SEG_LABELS[i], segR: SEG_LABELS[j] };
      }
    }
  }
  return best;
}

// ---------------------------------------------------------------------------
// Cup-on-ink coverage from the rendered typeface outlines
// ---------------------------------------------------------------------------
function gripCoverage() {
  if (!existsSync(FONT_PATH)) return { available: false, rows: [] };
  try {
    const font = JSON.parse(readFileSync(FONT_PATH, 'utf8'));
    const size = (LETTER.capHeight - 2 * LETTER.bevel) / 0.979; // same scale as src/letters.js
    const CAP = 979;
    const R = LETTER.cupDiameter / 2;
    const contourCache = {};
    const contoursOf = (ch) => {
      if (contourCache[ch]) return contourCache[ch];
      const raw = font.glyphs[ch].o.trim().split(/\s+/);
      const cs = []; let cur = [], i = 0, px = 0, py = 0, cmd = null;
      const push = (x, y) => cur.push([x, y]);
      while (i < raw.length) {
        const t = raw[i];
        if (/^[a-z]$/.test(t)) { cmd = t; i++; if (cmd === 'z') { if (cur.length) { cs.push(cur); cur = []; } } continue; }
        const n = cmd === 'm' || cmd === 'l' ? 2 : cmd === 'q' ? 4 : cmd === 'b' ? 6 : 0;
        const nums = [];
        for (let k = 0; k < n; k++) nums.push(parseFloat(raw[i++]));
        if (cmd === 'm' || cmd === 'l') { px = nums[0]; py = nums[1]; push(px, py); }
        else if (cmd === 'q') { const [x1, y1, x, y] = nums; for (let s = 1; s <= 10; s++) { const u = s / 10, v = 1 - u; push(v * v * px + 2 * u * v * x1 + u * u * x, v * v * py + 2 * u * v * y1 + u * u * y); } px = x; py = y; }
        else if (cmd === 'b') { const [x1, y1, x2, y2, x, y] = nums; for (let s = 1; s <= 14; s++) { const u = s / 14, v = 1 - u; push(v * v * v * px + 3 * v * v * u * x1 + 3 * v * u * u * x2 + u * u * u * x, v * v * v * py + 3 * v * v * u * y1 + 3 * v * u * u * y2 + u * u * u * y); } px = x; py = y; }
      }
      if (cur.length) cs.push(cur);
      let minX = Infinity, maxX = -Infinity;
      for (const c of cs) for (const p of c) { if (p[0] < minX) minX = p[0]; if (p[0] > maxX) maxX = p[0]; }
      const cx = (minX + maxX) / 2, cy = CAP / 2;
      contourCache[ch] = cs.map((c) => c.map(([x, y]) => [x - cx, y - cy]));
      return contourCache[ch];
    };
    const insidePoly = (pt, poly) => {
      let c = false;
      for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
        const [xi, yi] = poly[i], [xj, yj] = poly[j];
        if (((yi > pt[1]) !== (yj > pt[1])) && (pt[0] < (xj - xi) * (pt[1] - yi) / (yj - yi) + xi)) c = !c;
      }
      return c;
    };
    const inGlyph = (pt, cs) => { let c = false; for (const poly of cs) if (insidePoly(pt, poly)) c = !c; return c; };
    const rows = [];
    for (const id of [...new Set(LETTERS.map((l) => l.id))]) {
      const L = LETTERS.find((l) => l.id === id);
      if (L.ch === '.') {
        // period tile is a lathed ellipse disc (src/letters.js makeDotGeometry)
        const rx = LETTER.dotWidth / 2, rz = LETTER.dotDepth / 2;
        let minR = Infinity;
        for (let a = 0; a < 360; a++) {
          const t = a / 360 * 2 * Math.PI, c = Math.cos(t), s = Math.sin(t);
          minR = Math.min(minR, 1 / Math.sqrt((c / rx) ** 2 + (s / rz) ** 2));
        }
        rows.push({ id, ch: L.ch, grip: L.gripLocal.slice(), onInkFrac: 1, sealedRadius: minR, edgeDist: minR, centreOnInk: true, safe: minR >= R });
        continue;
      }
      const cs = contoursOf(L.ch);
      const gx = L.gripLocal[0] / size * 1000, gy = L.gripLocal[1] / size * 1000, rU = R / size * 1000;
      let tot = 0, ink = 0;
      const NG = 110;
      for (let i = 0; i < NG; i++) for (let j = 0; j < NG; j++) {
        const x = gx + (i + 0.5) / NG * 2 * rU - rU, y = gy + (j + 0.5) / NG * 2 * rU - rU;
        if ((x - gx) ** 2 + (y - gy) ** 2 > rU * rU) continue;
        tot++;
        if (inGlyph([x, y], cs)) ink++;
      }
      // largest disc centred at grip whose whole area stays on ink
      let rlo = 0, rhi = 1.5 * rU;
      for (let it = 0; it < 26; it++) {
        const rm = (rlo + rhi) / 2;
        let ok = true;
        for (let a = 0; a < 96 && ok; a++) for (let k = 1; k <= 8 && ok; k++) {
          const rr = rm * k / 8;
          if (!inGlyph([gx + rr * Math.cos(a / 96 * 2 * Math.PI), gy + rr * Math.sin(a / 96 * 2 * Math.PI)], cs)) ok = false;
        }
        if (ok) rlo = rm; else rhi = rm;
      }
      const sealed = rlo / 1000 * size;
      const row = { id, ch: L.ch, grip: L.gripLocal.slice(), onInkFrac: ink / tot, sealedRadius: sealed, centreOnInk: inGlyph([gx, gy], cs), safe: sealed >= R - 1e-4, cupRadius: R };
      if (!row.safe) {
        // search a nearby fully sealing cup centre along the glyph's vertical axis
        const sealedAt = (gxT, gyT) => {
          let lo = 0, hi = 1.5 * rU;
          for (let it = 0; it < 22; it++) {
            const rm = (lo + hi) / 2;
            let ok = true;
            for (let a = 0; a < 72 && ok; a++) for (let k = 1; k <= 8 && ok; k++) {
              const rr = rm * k / 8;
              if (!inGlyph([gxT + rr * Math.cos(a / 72 * 2 * Math.PI), gyT + rr * Math.sin(a / 72 * 2 * Math.PI)], cs)) ok = false;
            }
            if (ok) lo = rm; else hi = rm;
          }
          return lo / 1000 * size;
        };
        let bestSug = null;
        for (const gxT of [0, gx]) {
          for (let gyM = -0.02; gyM <= 0.085; gyM += 0.001) {
            const gyT = gyM / size * 1000;
            const sd = sealedAt(gxT, gyT);
            if (!bestSug || sd > bestSug.sealed) bestSug = { gx: gxT / 1000 * size, gy: gyM, sealed: sd };
          }
          if (bestSug && bestSug.sealed > R + 0.001) break;
        }
        if (bestSug && bestSug.sealed > sealed + 1e-3) row.suggested = { gx: bestSug.gx, gy: bestSug.gy, sealed: bestSug.sealed };
      }
      rows.push(row);
    }
    rows.sort((a, b) => LETTERS.findIndex((l) => l.id === a.id) - LETTERS.findIndex((l) => l.id === b.id));
    return { available: true, rows, cupRadius: R };
  } catch (err) {
    return { available: false, rows: [], error: String(err) };
  }
}

// ---------------------------------------------------------------------------
// Analysis + validation of a full trajectory (both arms solved)
// ---------------------------------------------------------------------------
function analyse(plans, trajectories, liftInfo) {
  const lim = ROBOT.limits;
  const radii = ROBOT.linkRadii;
  const th = LETTER.thickness;
  const byId = Object.fromEntries(LETTERS.map((l) => [l.id, l]));
  const L = { hard: [], warn: [] };
  const hard = (name, ok, detail) => { if (!ok) L.hard.push(`${name}: ${detail}`); };

  // ---- per-frame state ----
  const frames = [];
  const maxRes = { posErr: 0, tiltErr: 0, yawErr: 0, rotErr: 0, tipErr: 0, at: {} };
  const recRes = (q, posErr, tiltErr, yawErr, rotErr, at) => {
    if (posErr > maxRes.posErr) { maxRes.posErr = posErr; maxRes.at.posErr = at; }
    if (tiltErr > maxRes.tiltErr) { maxRes.tiltErr = tiltErr; maxRes.at.tiltErr = at; }
    if (Math.abs(yawErr) > maxRes.yawErr) { maxRes.yawErr = Math.abs(yawErr); maxRes.at.yawErr = at; }
    if (rotErr > maxRes.rotErr) { maxRes.rotErr = rotErr; maxRes.at.rotErr = at; }
  };

  // joint limits + smoothness per arm
  const limitStats = {};
  const smooth = {};
  for (const side of SIDES) {
    const qs = trajectories[side].qs;
    const stats = [];
    for (let j = 0; j < 7; j++) {
      let minQ = Infinity, maxQ = -Infinity, minMargin = Infinity, minMarginF = -1, maxStep = 0, maxStepF = -1, sumAbs = 0, sumSq = 0, maxAcc = 0, maxAccF = -1;
      const deltas = [];
      for (let f = 0; f < FRAME_COUNT; f++) {
        const q = qs[f][j];
        if (q < minQ) minQ = q;
        if (q > maxQ) maxQ = q;
        const m = Math.min(q - lim[j][0], lim[j][1] - q);
        if (m < minMargin) { minMargin = m; minMarginF = f; }
        if (f > 0) {
          const d = Math.abs(qs[f][j] - qs[f - 1][j]);
          deltas.push(d);
          sumAbs += d; sumSq += d * d;
          if (d > maxStep) { maxStep = d; maxStepF = f; }
          if (f > 1) { const acc = Math.abs(qs[f][j] - 2 * qs[f - 1][j] + qs[f - 2][j]); if (acc > maxAcc) { maxAcc = acc; maxAccF = f; } }
        }
      }
      const sorted = deltas.slice().sort((a, b) => a - b);
      stats.push({
        joint: j + 1, lo: lim[j][0], hi: lim[j][1], minQ, maxQ, minMargin, minMarginF, maxStep, maxStepF,
        mean: sumAbs / (FRAME_COUNT - 1), median: sorted[Math.floor(sorted.length / 2)], maxAcc, maxAccF,
        violations: qs.reduce((a, q) => a + (q[j] < lim[j][0] - 1e-12 || q[j] > lim[j][1] + 1e-12 ? 1 : 0), 0),
      });
    }
    limitStats[side] = stats;
    smooth[side] = { joints: stats };
  }

  // ---- build per-frame arm state, letter states, and run per-frame checks ----
  const letterPoses = []; // [f][id] = { pos, yaw, held }
  const armFrames = [];
  // clearance trackers
  const interArm = { center: { d: Infinity }, surface: { d: Infinity } };
  const bench = { link: { y: Infinity }, tool: { y: Infinity }, tip: { y: Infinity } };
  const letterHits = {
    other: { c: Infinity }, ownTargetHover: { c: Infinity }, ownTargetContact: { c: Infinity }, ownHeldLinks: { c: Infinity },
    ownHeldTool: { c: Infinity }, heldOtherArm: { c: Infinity }, heldBench: { y: Infinity }, stationaryBench: { y: Infinity },
  };
  const hit = (tr, c, info) => { if (c < tr.c) { tr.c = c; tr.info = info; } };
  const letterPairs = {
    all: { gap: Infinity, overlap: 0, overflight: 0, samples: 0, skipped: 0 },
    start: { gap: Infinity }, side: { gap: Infinity }, final: { gap: Infinity }, row: { gap: Infinity },
  };
  const pairList = [];
  const attachChecks = [];
  const popChecks = [];
  const stateErrors = [];
  const vacErrors = [];
  let totalSolves = 0, maxIter = 0, iterSum = 0;

  const prevLetter = {};
  for (let f = 0; f < FRAME_COUNT; f++) {
    const t = f / FPS;
    const arms = {};
    for (const side of SIDES) {
      const plan = plans[side];
      const ev = evaluateArm(plan, t);
      const q = trajectories[side].qs[f];
      const fk = forwardKinematics(side, q);
      const pe = poseError(side, q, ev.target, fk);
      const tipErr = norm3(sub3(ev.target.pos, fk.tip));
      recRes(q, pe.posErr, pe.tiltErr, pe.yawErr, pe.rotErr, { f, t, side, phase: ev.phase });
      maxRes.tipErr = Math.max(maxRes.tipErr, tipErr);
      const tr = trajectories[side];
      // iteration stats are carried over from the final sequential solve
      totalSolves++; iterSum += tr.iter[f] ?? 0; if ((tr.iter[f] ?? 0) > maxIter) maxIter = tr.iter[f];
      const caps = fkCapsules(fk);
      arms[side] = {
        q, fk, caps, ev, vacuum: vacuumAt(plan, t), yawCmd: wrapAngle(ev.target.yaw), target: ev.target,
        pe, tipErr,
      };
    }
    // letters
    const letters = {};
    for (const letter of LETTERS) {
      const st = letterStateAt(letter, plans[letter.arm], { tip: arms[letter.arm].fk.tip, yaw: arms[letter.arm].yawCmd }, t);
      letters[letter.id] = st;
    }
    letterPoses.push(letters);

    // ---- per-frame: arm vs bench, inter-arm, arm vs letters, letter vs letters/bench ----
    for (const side of SIDES) {
      const A = arms[side];
      // bench: arm links (min endpoint y - radius)
      for (let s = 0; s < 5; s++) {
        const p = A.caps[s], q2 = A.caps[s + 1];
        if (s < TOOL_SEG) {
          const low = Math.min(p[1], q2[1]) - radii[s];
          if (low < bench.link.y) bench.link = { y: low, f, t, side, seg: SEG_LABELS[s] };
        } else {
          // The cup lip is a flat annular pad in the plane y = tip.y, so its
          // lowest point is the tip plane itself (not tip.y - cup radius, which
          // would only be true for a sphere protruding below the contact plane).
          // The tool body above the lip tapers toward the plane.
          let low = Math.min(p[1], q2[1]);
          for (let i = 0; i <= 64; i++) {
            const u = i / 64;
            const y = p[1] + (q2[1] - p[1]) * u;
            low = Math.min(low, y - toolTaperRadius(u));
          }
          if (low < bench.tool.y) bench.tool = { y: low, f, t, side };
          if (q2[1] < bench.tip.y) bench.tip = { y: q2[1], f, t, side };
        }
      }
      // own target letter cycle (for the contact exception)
      // letters loop
      for (const letter of LETTERS) {
        const st = letters[letter.id];
        const box = makeBox(st.pos, st.yaw, letter.width / 2, th / 2, letter.depth / 2);
        const ownHeld = st.held && letter.arm === side;
        const ownCycle = letter.arm === side ? plans[side].cycles.find((c) => c.id === letter.id) : null;
        const isOwnContactTarget = ownCycle && A.ev.cycleIndex === ownCycle.index && CONTACT_PHASES.has(A.ev.phase);
        for (let s = 0; s < 5; s++) {
          const tool = s === TOOL_SEG;
          let radiusFn, category;
          if (tool) {
            if (ownHeld) { radiusFn = toolTaperRadius; category = 'ownHeldTool'; }
            else if (isOwnContactTarget) { radiusFn = toolTaperRadius; category = 'ownTargetContact'; }
            else if (ownCycle && letter.arm === side && A.ev.cycleIndex === ownCycle.index && (A.ev.phase === 'approach' || A.ev.phase === 'settle')) { radiusFn = toolLipRadius; category = 'ownTargetHover'; }
            else { radiusFn = toolLipRadius; category = 'other'; }
          } else {
            radiusFn = () => radii[s];
            category = ownHeld ? 'ownHeldLinks' : 'other';
          }
          const res = segBoxClearance(A.caps[s], A.caps[s + 1], box, radiusFn, LETTER_GAP_CUTOFF);
          const info = { f, t, side, seg: SEG_LABELS[s], letter: letter.id, phase: A.ev.phase, cyc: plans[side].cycles[A.ev.cycleIndex]?.id || null, exact: res.exact, inside: res.inside };
          const tr = letterHits[category];
          if (res.clearance < tr.c) { tr.c = res.clearance; tr.info = info; }
        }
        // held letter vs bench
        if (st.held) {
          const bottom = st.pos[1] - th / 2;
          if (bottom < letterHits.heldBench.y) letterHits.heldBench.y = bottom, letterHits.heldBench.info = { f, t, letter: letter.id };
        } else {
          const bottom = st.pos[1] - th / 2;
          if (bottom < letterHits.stationaryBench.y) letterHits.stationaryBench.y = bottom, letterHits.stationaryBench.info = { f, t, letter: letter.id };
        }
      }
    }
    // held letter vs the other arm (all 5 capsules of the arm that is NOT holding it)
    for (const letter of LETTERS) {
      const st = letters[letter.id];
      if (!st.held) continue;
      const other = letter.arm === 'L' ? 'R' : 'L';
      const A = arms[other];
      const box = makeBox(st.pos, st.yaw, letter.width / 2, th / 2, letter.depth / 2);
      for (let s = 0; s < 5; s++) {
        const radiusFn = s === TOOL_SEG ? toolLipRadius : () => radii[s];
        const res = segBoxClearance(A.caps[s], A.caps[s + 1], box, radiusFn, LETTER_GAP_CUTOFF);
        const info = { f, t, side: other, seg: SEG_LABELS[s], letter: letter.id, exact: res.exact, inside: res.inside };
        if (res.clearance < letterHits.heldOtherArm.c) { letterHits.heldOtherArm.c = res.clearance; letterHits.heldOtherArm.info = info; }
      }
    }
    // inter-arm capsule clearance
    {
      const A = arms.L.caps, B = arms.R.caps;
      for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) {
        const d = segSegClosest(A[i], A[i + 1], B[j], B[j + 1]).dist;
        if (d < interArm.center.d) interArm.center = { d, f, t, segL: SEG_LABELS[i], segR: SEG_LABELS[j] };
        const gap = d - radii[i] - radii[j];
        if (gap < interArm.surface.d) interArm.surface = { d: gap, f, t, segL: SEG_LABELS[i], segR: SEG_LABELS[j] };
      }
    }
    // letter-letter OBB gaps
    for (let a = 0; a < LETTERS.length; a++) {
      for (let b = a + 1; b < LETTERS.length; b++) {
        const la = LETTERS[a], lb = LETTERS[b];
        const sa = letters[la.id], sb = letters[lb.id];
        const A = makeBox(sa.pos, sa.yaw, la.width / 2, th / 2, la.depth / 2);
        const B = makeBox(sb.pos, sb.yaw, lb.width / 2, th / 2, lb.depth / 2);
        const rel = flatBoxGap(A, B);
        const info = { f, t, a: la.id, b: lb.id, heldA: sa.held, heldB: sb.held, ...rel };
        letterPairs.all.samples++;
        if (rel.gap < letterPairs.all.gap) { letterPairs.all.gap = rel.gap; letterPairs.all.info = info; }
        if (rel.overlap) letterPairs.all.overlap++;
        else if (rel.footprintOverlap) letterPairs.all.overflight++;
        if (rel.gap < LETTER_GAP_CUTOFF) pairList.push(info);
      }
    }
    armFrames.push({ t, arms, letters });
  }

  // start / final / side-by-side gap summaries
  for (let a = 0; a < LETTERS.length; a++) for (let b = a + 1; b < LETTERS.length; b++) {
    const la = LETTERS[a], lb = LETTERS[b];
    const gapAt = (f) => {
      const sa = letterPoses[f][la.id], sb = letterPoses[f][lb.id];
      return flatBoxGap(makeBox(sa.pos, sa.yaw, la.width / 2, th / 2, la.depth / 2), makeBox(sb.pos, sb.yaw, lb.width / 2, th / 2, lb.depth / 2));
    };
    const g0 = gapAt(0), g1 = gapAt(FRAME_COUNT - 1);
    if (g0.gap < letterPairs.start.gap) letterPairs.start = { gap: g0.gap, info: { a: la.id, b: lb.id, ...g0 } };
    if (g1.gap < letterPairs.final.gap) letterPairs.final = { gap: g1.gap, info: { a: la.id, b: lb.id, ...g1 } };
    // letters whose home is on the same arm and are both at rest (pick or place) at the same frame
    if (la.arm === lb.arm) {
      // minimum gap while neither is held and both sit stationary at the same time
      for (let f = 0; f < FRAME_COUNT; f++) {
        const sa = letterPoses[f][la.id], sb = letterPoses[f][lb.id];
        if (sa.held || sb.held) continue;
        const g = gapAt(f);
        if (g.gap < letterPairs.side.gap) letterPairs.side = { gap: g.gap, info: { f, t: f / FPS, a: la.id, b: lb.id, ...g } };
      }
    }
  }
  // final-row gap: adjacent pairs in ROW order at the last frame
  {
    let worst = null;
    for (let i = 1; i < ROW.length; i++) {
      const la = LETTERS.find((l) => l.order === i - 1), lb = LETTERS.find((l) => l.order === i);
      const sa = letterPoses[FRAME_COUNT - 1][la.id], sb = letterPoses[FRAME_COUNT - 1][lb.id];
      const g = flatBoxGap(makeBox(sa.pos, sa.yaw, la.width / 2, th / 2, la.depth / 2), makeBox(sb.pos, sb.yaw, lb.width / 2, th / 2, lb.depth / 2));
      if (!worst || g.gap < worst.gap) worst = { gap: g.gap, a: la.id, b: lb.id };
    }
    letterPairs.row = worst;
  }
  // list of pairs with gaps below cutoff (deduplicated summary)
  const closePairs = {};
  for (const p of pairList) {
    const k = `${p.a}-${p.b}`;
    if (!closePairs[k] || p.gap < closePairs[k].gap) closePairs[k] = p;
  }
  const closePairList = Object.values(closePairs).sort((a, b) => a.gap - b.gap);

  // ---- boundary-straddling steps ----
  let boundaryMax = { dq: 0 };
  for (const side of SIDES) {
    const plan = plans[side];
    const boundaries = [];
    boundaries.push({ t: plan.start, label: 'parkStart->approach 1' });
    for (const cyc of plan.cycles) {
      for (const ph of cyc.phaseList) boundaries.push({ t: ph.start, label: `${cyc.id} ${ph.name}` });
      boundaries.push({ t: cyc.end, label: `${cyc.id} end` });
    }
    boundaries.push({ t: plan.parkMove.end, label: 'parkEnd' });
    const qs = trajectories[side].qs;
    for (const b of boundaries) {
      const fBefore = Math.floor(b.t * FPS + 1e-9);
      for (const f of [fBefore, fBefore + 1]) {
        if (f < 1 || f >= FRAME_COUNT) continue;
        const t0 = (f - 1) / FPS, t1 = f / FPS;
        if (!(t0 < b.t - 1e-12 && b.t < t1 + 1e-12)) continue;
        for (let j = 0; j < 7; j++) {
          const dq = Math.abs(qs[f][j] - qs[f - 1][j]);
          if (dq > boundaryMax.dq) boundaryMax = { dq, f, t: t1, t0, side, joint: j + 1, boundary: b.label, boundaryT: b.t };
        }
      }
    }
  }

  // ---- letter state correctness & continuity ----
  const timeline = {};
  for (const letter of LETTERS) {
    const plan = plans[letter.arm];
    const cyc = plan.cycles.find((c) => c.id === letter.id);
    const gs = cyc.phases.grip.start, ge = cyc.gripEnd, rs = cyc.releaseStart;
    let firstHeld = -1, lastHeld = -1, heldCount = 0;
    let maxHeldErr = 0, maxHeldYawErr = 0, maxHeldTipY = 0;
    for (let f = 0; f < FRAME_COUNT; f++) {
      const t = f / FPS, tc = t + TIME_EPS;
      const expectHeld = tc >= ge && tc < rs;
      const st = letterPoses[f][letter.id];
      if (st.held !== expectHeld) stateErrors.push({ f, t, letter: letter.id, expected: expectHeld, got: st.held });
      if (st.held) {
        heldCount++;
        if (firstHeld < 0) firstHeld = f;
        lastHeld = f;
        const A = armFrames[f].arms[letter.arm];
        const [gx, gy] = letter.gripLocal;
        const phi = A.yawCmd;
        const c = Math.cos(phi), s = Math.sin(phi);
        const expect = [
          A.fk.tip[0] - (gx * c - gy * s),
          A.fk.tip[1] - th / 2,
          A.fk.tip[2] - (-gx * s - gy * c),
        ];
        maxHeldErr = Math.max(maxHeldErr, norm3(sub3(st.pos, expect)));
        maxHeldYawErr = Math.max(maxHeldYawErr, Math.abs(wrapAngle(st.yaw - phi)));
        maxHeldTipY = Math.max(maxHeldTipY, Math.abs(A.fk.tip[1] - (st.pos[1] + th / 2)));
      }
      // consecutive-frame position jump
      if (f > 0) {
        const prev = prevLetter[letter.id];
        const jump = norm3(sub3(letterPoses[f][letter.id].pos, prev.pos));
        if (jump > popChecks.max?.jump || !popChecks.max) popChecks.max = { jump, f, t, letter: letter.id, prevHeld: prev.held, held: st.held };
      }
      prevLetter[letter.id] = { pos: st.pos.slice(), held: st.held };
    }
    // attach / detach continuity: held formula at gripEnd vs resting pick; at releaseStart vs final place
    const attachArm = armFrames[Math.min(FRAME_COUNT - 1, Math.ceil(ge * FPS - 1e-9))].arms[letter.arm];
    const pickRest = [letter.pick.x, th / 2, letter.pick.z];
    const placeRest = [letter.place.x, th / 2, letter.place.z];
    const [gx, gy] = letter.gripLocal;
    const phi = cyc.poses.contactPick.yaw;
    const cP = Math.cos(phi), sP = Math.sin(phi);
    // contactPick tip = (hx, th, hz) -> held formula reproduces pick centre exactly
    const tipPick = cyc.poses.contactPick.pos;
    const heldPick = [tipPick[0] - (gx * cP - gy * sP), tipPick[1] - th / 2, tipPick[2] - (-gx * sP - gy * cP)];
    const tipPlace = cyc.poses.contactPlace.pos;
    const heldPlace = [tipPlace[0] - gx, tipPlace[1] - th / 2, tipPlace[2] + gy];
    const attachErr = Math.max(norm3(sub3(heldPick, pickRest)), norm3(sub3(heldPlace, placeRest)));
    const attachPosErr = norm3(sub3(tipPick, [letter.pick.x + gx * cP - gy * sP, th, letter.pick.z - gx * sP - gy * cP]));
    timeline[letter.id] = {
      arm: letter.arm, cycle: cyc.index, gripStart: gs, gripEnd: ge, releaseStart: rs, releaseEnd: cyc.phases.release.end,
      heldCount, firstHeld, lastHeld, maxHeldErr, maxHeldYawErr, maxHeldTipY, attachErr,
      start: { pos: letterPoses[0][letter.id].pos, yaw: letterPoses[0][letter.id].yaw, held: letterPoses[0][letter.id].held },
      final: { pos: letterPoses[FRAME_COUNT - 1][letter.id].pos, yaw: letterPoses[FRAME_COUNT - 1][letter.id].yaw, held: letterPoses[FRAME_COUNT - 1][letter.id].held },
      pick: letter.pick, place: letter.place,
    };
    // initial / final pose errors
    timeline[letter.id].startErr = Math.max(norm3(sub3(letterPoses[0][letter.id].pos, pickRest)), Math.abs(wrapAngle(letterPoses[0][letter.id].yaw - letter.pick.yaw)));
    timeline[letter.id].finalErr = Math.max(norm3(sub3(letterPoses[FRAME_COUNT - 1][letter.id].pos, placeRest)), Math.abs(wrapAngle(letterPoses[FRAME_COUNT - 1][letter.id].yaw - letter.place.yaw)));
  }

  // ---- vacuum checks ----
  let vacMin = Infinity, vacMax = -Infinity, vacRampErr = 0;
  for (let f = 0; f < FRAME_COUNT; f++) {
    const t = f / FPS;
    for (const side of SIDES) {
      const v = armFrames[f].arms[side].vacuum;
      vacMin = Math.min(vacMin, v); vacMax = Math.max(vacMax, v);
      const expect = vacuumAt(plans[side], t);
      vacRampErr = Math.max(vacRampErr, Math.abs(v - expect));
      if (!(v >= -1e-12 && v <= 1 + 1e-12)) vacErrors.push({ f, t, side, v });
    }
  }
  for (const side of SIDES) {
    for (const cyc of plans[side].cycles) {
      const vg = vacuumAt(plans[side], cyc.phases.grip.end); // 1 at end of ramp
      const vr = vacuumAt(plans[side], cyc.releaseStart - 2 * TIME_EPS);
      if (Math.abs(vg - 1) > 1e-9 || Math.abs(vr - 1) > 1e-6) vacErrors.push({ side, cyc: cyc.id, vg, vr });
    }
  }

  // ---- stationary phase drift ----
  let stationaryDrift = 0;
  const stationary = new Set(['grip', 'release', 'settle', 'parkStart', 'parkEnd']);
  for (const side of SIDES) {
    const plan = plans[side];
    const qs = trajectories[side].qs;
    for (let f = 1; f < FRAME_COUNT; f++) {
      const evNow = evaluateArm(plan, f / FPS);
      const evPrev = evaluateArm(plan, (f - 1) / FPS);
      if (stationary.has(evNow.phase) && evNow.phase === evPrev.phase && evNow.cycleIndex === evPrev.cycleIndex) {
        for (let j = 0; j < 7; j++) stationaryDrift = Math.max(stationaryDrift, Math.abs(qs[f][j] - qs[f - 1][j]));
      }
    }
  }

  // ---- park / finish ----
  const finish = {};
  for (const side of SIDES) {
    const plan = plans[side];
    const qs = trajectories[side].qs;
    let firstParkEnd = -1;
    const qEnd = qs[FRAME_COUNT - 1];
    for (let f = 0; f < FRAME_COUNT; f++) {
      if (f / FPS + 1e-9 >= plan.finishTime) {
        // once parked, q must be constant
        let same = true;
        for (let j = 0; j < 7; j++) if (Math.abs(qs[f][j] - qEnd[j]) > 1e-6) same = false;
        if (same) { firstParkEnd = f; break; }
      }
    }
    finish[side] = {
      start: plan.start, cyclesEnd: plan.cyclesEnd, parkMoveStart: plan.parkMove.start, parkMoveEnd: plan.parkMove.end,
      finishTime: plan.finishTime, hold: DURATION - plan.finishTime, firstParkEndFrame: firstParkEnd,
      parkEndFrames: firstParkEnd >= 0 ? FRAME_COUNT - firstParkEnd : 0,
    };
  }

  // ---- grip coverage ----
  const coverage = gripCoverage();

  // ---- hard checks ----
  hard('IK position error', maxRes.posErr <= HARD_IK_TOL, `max ${fmt(maxRes.posErr)} m`);
  hard('IK tilt error', maxRes.tiltErr <= HARD_IK_TOL, `max ${fmt(maxRes.tiltErr)} rad`);
  hard('IK yaw error', maxRes.yawErr <= HARD_IK_TOL, `max ${fmt(maxRes.yawErr)} rad`);
  hard('IK rotation error', maxRes.rotErr <= HARD_IK_TOL, `max ${fmt(maxRes.rotErr)} rad`);
  const limitViolations = SIDES.reduce((a, s) => a + limitStats[s].reduce((b, r) => b + r.violations, 0), 0);
  hard('joint limits', limitViolations === 0, `${limitViolations} violations`);
  hard('inter-arm clearance (centre-to-centre)', interArm.center.d > INTER_ARM_CENTER_MIN, `${fx(interArm.center.d, 3)} m at t=${fx(interArm.center.t, 2)} s`);
  hard('inter-arm clearance (surface gap)', interArm.surface.d > INTER_ARM_SURFACE_MIN, `${fx(interArm.surface.d, 3)} m at t=${fx(interArm.surface.t, 2)} s`);
  hard('bench clearance (arm links)', bench.link.y >= BENCH_FLOOR, `lowest link surface ${fx(bench.link.y, 4)} m at t=${fx(bench.link.t, 2)} s`);
  hard('bench clearance (tool/cup)', bench.tool.y >= BENCH_FLOOR, `lowest tool surface ${fx(bench.tool.y, 4)} m at t=${fx(bench.tool.t, 2)} s`);
  hard('cup tip never sinks into bench/tile', bench.tip.y >= th - 1e-5, `min tip y ${fx(bench.tip.y, 5)} m (tile top ${fx(th, 4)})`);
  hard('other letters vs arm/tool', letterHits.other.c >= -1e-9, `min clearance ${fx(letterHits.other.c, 5)} m`);
  hard('own target letter at hover (approach/settle)', letterHits.ownTargetHover.c >= -1e-9, `min ${fx(letterHits.ownTargetHover.c, 5)} m`);
  hard('own target letter during contact (tapered cup)', letterHits.ownTargetContact.c >= -1e-6, `min ${fmt(letterHits.ownTargetContact.c, 2)} m`);
  hard('own held letter vs own arm links', letterHits.ownHeldLinks.c >= -1e-9, `min ${fx(letterHits.ownHeldLinks.c, 5)} m`);
  hard('held letter vs other arm', letterHits.heldOtherArm.c >= -1e-9, `min ${fx(letterHits.heldOtherArm.c, 5)} m`);
  hard('held letter vs bench', letterHits.heldBench.y >= -1e-6, `lowest ${fx(letterHits.heldBench.y, 5)} m`);
  hard('letter OBB overlaps (3D)', letterPairs.all.overlap === 0, `${letterPairs.all.overlap} overlapping pair-frames`);
  hard('letter OBB gaps positive', letterPairs.all.gap > 0, `min gap ${fx(letterPairs.all.gap, 4)} m`);
  hard('held state switches exactly at grip end / release start', stateErrors.length === 0, `${stateErrors.length} mismatches`);
  hard('held letter follows cup tip (no offset error)', Object.values(timeline).every((r) => r.maxHeldErr < 1e-6 && r.maxHeldYawErr < 1e-6), `max ${fmt(Math.max(...Object.values(timeline).map((r) => r.maxHeldErr)))} m, yaw ${fmt(Math.max(...Object.values(timeline).map((r) => r.maxHeldYawErr)))} rad`);
  hard('attach/detach continuity (no pop)', Object.values(timeline).every((r) => r.attachErr < 1e-9) && (!popChecks.max || popChecks.max.jump < 0.1), `contact pose offset ${fmt(Math.max(...Object.values(timeline).map((r) => r.attachErr)))} m, max frame-to-frame letter move ${fx(popChecks.max?.jump ?? 0, 4)} m (t=${fx(popChecks.max?.t ?? 0, 2)} s, ${popChecks.max?.letter})`);
  hard('initial letter poses = scatter picks', Object.values(timeline).every((r) => r.startErr < 1e-9 && !r.start.held), `max err ${fmt(Math.max(...Object.values(timeline).map((r) => r.startErr)))}`);
  hard('final letter poses = row places', Object.values(timeline).every((r) => r.finalErr < 1e-9 && !r.final.held), `max err ${fmt(Math.max(...Object.values(timeline).map((r) => r.finalErr)))}`);
  hard('vacuum in [0,1] with sine ramps', vacErrors.length === 0 && vacMin >= -1e-12 && vacMax <= 1 + 1e-12, `${vacErrors.length} errors`);
  hard('both arms parked before 12.4 s', SIDES.every((s) => finish[s].finishTime < FINISH_DEADLINE), SIDES.map((s) => `${s} ${fx(finish[s].finishTime, 3)} s`).join(', '));
  hard('park hold frames present', SIDES.every((s) => finish[s].parkEndFrames > 0), SIDES.map((s) => `${s} ${finish[s].parkEndFrames} frames`).join(', '));
  hard('boundary-straddling joint step', boundaryMax.dq <= STRADDLE_HARD_MAX, `${fx(boundaryMax.dq, 4)} rad/frame`);

  // warnings
  if (coverage.available) {
    for (const r of coverage.rows) {
      if (!r.safe) L.warn.push(`cup-on-ink: ${r.id} (${r.ch}) gripLocal [${r.grip[0].toFixed(3)}, ${r.grip[1].toFixed(3)}] leaves ${((1 - r.onInkFrac) * 100).toFixed(1)}% of the ${(coverage.cupRadius * 2000).toFixed(0)} mm cup off solid ink (sealed radius ${(r.sealedRadius * 1000).toFixed(1)} mm < ${(coverage.cupRadius * 1000).toFixed(0)} mm)` + (r.suggested ? `; [${r.suggested.gx.toFixed(3)}, ${r.suggested.gy.toFixed(3)}] seals fully (radius ${(r.suggested.sealed * 1000).toFixed(1)} mm).` : '.'));
    }
  }
  for (const side of SIDES) {
    const st = smooth[side];
    st.joints.forEach((r) => {
      if (r.minMargin < 0.1) L.warn.push(`${side} joint ${r.joint} margin ${r.minMargin.toFixed(3)} rad at frame ${r.minMarginF}`);
    });
  }

  return {
    frames, armFrames, letterPoses, maxRes, limitStats, smooth, boundaryMax, interArm, bench, letterHits,
    letterPairs, closePairList, timeline, finish, finishTimes: { L: finish.L.finishTime, R: finish.R.finishTime },
    stateErrors, vacErrors, vacMin, vacMax, vacRampErr, stationaryDrift, coverage, popChecks,
    iterStats: { totalSolves, meanIter: iterSum / totalSolves, maxIter, tolerance: AIM_TOL },
    hard: L.hard, warn: L.warn, limitViolations, liftInfo,
  };
}

// ---------------------------------------------------------------------------
// Trajectory assembly
// ---------------------------------------------------------------------------
function buildTrajectory(plans, lifts) {
  // Re-solve every frame sequentially along the chosen lift (warm-started) so
  // the stored joint path is verified frame-by-frame; fail loudly on any miss.
  const trajectories = {};
  for (const side of SIDES) {
    const plan = plans[side];
    const lift = lifts[side];
    const qs = [];
    const iter = [];
    let warm = lift.qs[0].slice();
    for (let f = 0; f < FRAME_COUNT; f++) {
      const t = f / FPS;
      const ev = evaluateArm(plan, t);
      const r = solveIK(side, ev.target, warm, IK_OPTS);
      if (!r.converged) {
        throw new Error(`IK failed: side=${side} frame=${f} t=${t.toFixed(4)} phase=${ev.phase} cycle=${plan.cycles[ev.cycleIndex]?.id || '-'} posErr=${fmt(r.posErr)} tiltErr=${fmt(r.tiltErr)} yawErr=${fmt(r.yawErr)} rotErr=${fmt(r.rotErr)}`);
      }
      // stay on the planned lift's branch: warn-free check that the sequential
      // solve agrees with the DP path to within a small tolerance
      let dev = 0;
      for (let j = 0; j < 7; j++) dev = Math.max(dev, Math.abs(r.q[j] - lift.qs[f][j]));
      if (dev > 1e-4) throw new Error(`branch deviation at ${side} frame ${f}: ${dev} rad from the planned lift`);
      qs.push(r.q.slice());
      iter.push(r.iter);
      warm = r.q;
    }
    trajectories[side] = { qs, iter };
  }

  const rawFrames = [];
  for (let f = 0; f < FRAME_COUNT; f++) {
    const t = f / FPS;
    const arms = {};
    for (const side of SIDES) {
      const plan = plans[side];
      const ev = evaluateArm(plan, t);
      const q = trajectories[side].qs[f];
      const fk = forwardKinematics(side, q);
      const yaw = wrapAngle(ev.target.yaw);
      arms[side] = {
        q, fk, ev, vacuum: vacuumAt(plan, t), yaw,
        entry: {
          q: q.slice(), vacuum: +vacuumAt(plan, t).toFixed(6), tip: fk.tip.map((v) => +v.toFixed(9)), yaw: +yaw.toFixed(9),
          phase: ev.phase, cycle: plan.cycles[ev.cycleIndex]?.id ?? null,
        },
      };
    }
    rawFrames.push({ t, arms, qs: { L: trajectories.L.qs[f], R: trajectories.R.qs[f] } });
  }
  return { trajectories, rawFrames };
}

function letterEntriesFromFrames(rawFrames, plans) {
  // compute letter states from the unrounded q (armFrames in analyse); here for JSON output
  const out = [];
  for (const fr of rawFrames) {
    const letters = {};
    for (const letter of LETTERS) {
      const side = letter.arm;
      const A = fr.arms[side];
      const st = letterStateAt(letter, plans[side], { tip: A.fk.tip, yaw: A.yaw }, fr.t);
      letters[letter.id] = { pos: st.pos.map((v) => +v.toFixed(9)), yaw: +wrapAngle(st.yaw).toFixed(9), held: st.held };
    }
    out.push(letters);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Report
// ---------------------------------------------------------------------------
function buildReport(ctx) {
  const { plans, lifts, liftSets, A, infeasible, configNotes } = ctx;
  const th = LETTER.thickness;
  const lines = [];
  const P = (s = '') => lines.push(s);
  P(`# Trajectory plan report: ${WORD}`);
  P();
  P(`Generated by \`node src/plan.js\` from \`src/config.js\` (FPS ${FPS}, duration ${DURATION} s, ${FRAME_COUNT} frames). Joint angles come from the 7-DOF Levenberg-Marquardt IK in \`src/fr3_ik.js\` on the official FR3 URDF chain; no keyframed angles.`);
  P();

  if (infeasible) {
    P(`## Verdict: FAIL — configuration is not continuously reachable`);
    P();
    P(`No IK branch starting at parkStart survives the whole target timeline for at least one arm:`);
    P();
    for (const side of SIDES) {
      const ls = liftSets[side];
      P(`- **${side}**: ${ls.rootCount} IK branches at parkStart (t = 0), ${ls.lifts.length} complete lift(s).${ls.lifts.length === 0 ? ` Every branch dies at frame ${ls.diedAt.f} (t = ${fx(ls.diedAt.t, 2)} s, ${ls.diedAt.phase} of ${ls.diedAt.cyc || 'park'}).` : ''}`);
      if (ls.lifts.length === 0 && ls.lastNodes.length) {
        P(`  - Last live branches at frame ${ls.lastFrame}:`);
        for (const q of ls.lastNodes.slice(0, 6)) P(`    - \`q = [${q.map((v) => v.toFixed(2)).join(', ')}]\``);
      }
    }
    P();
    P(`Why: the near-base scatter picks (and the original parkStart poses) sit so close to the mounts that the arm must fold into a wrist-rolled branch; that branch cannot extend forward to the far-row picks on the same arm (it hits the joint-4 elbow limit or the joint-6 wrist limit on the way), and the forward-reaching branch cannot fold down to the near-base picks. See "Config changes needed" below for the exact values that make both arms solvable.`);
    P();
    if (configNotes && configNotes.length) {
      P(`## Config changes needed`);
      P();
      for (const n of configNotes) P(`- ${n}`);
      P();
    }
    P(`## Failure detail`);
    P();
    for (const side of SIDES) {
      const ls = liftSets[side];
      P(`### Arm ${side}`);
      P();
      P(`Layer sizes every ${LAYER_STEP} frames (${ls.layerSizes.length} layers): ${ls.layerSizes.filter((_, i) => i % 10 === 0 || i === ls.layerSizes.length - 1).join(', ')}.`);
      const keys = Object.keys(ls.failsAt);
      if (keys.length) {
        P();
        P(`Branches lost per frame/phase (top): ${keys.sort((a, b) => ls.failsAt[b] - ls.failsAt[a]).slice(0, 6).map((k) => `\`${k}\` x${ls.failsAt[k]}`).join(', ')}.`);
      }
      P();
    }
    return lines.join('\n') + '\n';
  }

  const ok = A.hard.length === 0;
  P(`## Verdict`);
  P();
  P(`- Hard checks: **${ok ? 'PASS' : 'FAIL'}** (${A.hard.length} failed).`);
  if (A.hard.length) for (const h of A.hard) P(`  - FAILED: ${h}`);
  P(`- Warnings: ${A.warn.length ? A.warn.length + ' (see below, none affect kinematics)' : 'none'}.`);
  P(`- IK worst residuals: pos ${fmt(A.maxRes.posErr)} m, tilt ${fmt(A.maxRes.tiltErr)} rad, yaw ${fmt(A.maxRes.yawErr)} rad, rot ${fmt(A.maxRes.rotErr)} rad (contract 1e-4; solve tolerance ${fmt(A.iterStats.tolerance)}).`);
  P(`- Inter-arm clearance: ${fx(A.interArm.center.d, 3)} m centre-to-centre (floor ${INTER_ARM_CENTER_MIN} m) and ${fx(A.interArm.surface.d, 3)} m surface gap (floor ${INTER_ARM_SURFACE_MIN} m) at t = ${fx(A.interArm.surface.t, 2)} s.`);
  P(`- Bench clearance: lowest arm-link surface y = ${fx(A.bench.link.y, 4)} m, lowest tool/cup surface y = ${fx(A.bench.tool.y, 4)} m (floor ${BENCH_FLOOR} m); cup tip never below tile top y = ${fx(A.bench.tip.y, 4)} m.`);
  P(`- Letters: min pairwise OBB gap ${fx(A.letterPairs.all.gap, 4)} m over all frames (${A.letterPairs.all.overlap} overlapping pair-frames, ${A.letterPairs.all.overflight} separated overflights); scatter min gap ${fx(A.letterPairs.start.gap, 4)} m, final row min gap ${fx(A.letterPairs.row.gap, 4)} m.`);
  P(`- Arm/tool vs letters: other letters min ${fx(A.letterHits.other.c, 4)} m, own target at hover min ${fx(A.letterHits.ownTargetHover.c, 4)} m, own target during contact min ${fmt(A.letterHits.ownTargetContact.c, 2)} m, held letter vs other arm min ${fx(A.letterHits.heldOtherArm.c, 4)} m.`);
  P(`- Joint smoothness: max step ${fx(Math.max(...SIDES.map((s) => Math.max(...A.smooth[s].joints.map((r) => r.maxStep)))), 4)} rad/frame; max boundary-straddling step ${fx(A.boundaryMax.dq, 4)} rad/frame.`);
  P(`- Finish: L parked at ${fx(A.finish.L.finishTime, 3)} s (${A.finish.L.parkEndFrames} frames held), R parked at ${fx(A.finish.R.finishTime, 3)} s (${A.finish.R.parkEndFrames} frames held); deadline ${FINISH_DEADLINE} s.`);
  P();

  // ---- seeds & branches ----
  P(`## Seeds, branches and IK strategy`);
  P();
  P(`Each arm has a 1-D self-motion manifold at every cup pose (7 joints, 6-D task). Instead of trusting one seed, the planner enumerates every IK branch at parkStart with a deterministic ~3,800-seed search (1,600 mulberry32 scatter seeds plus a structured grid over joint 1, 2, 4, 6, 7; joint 3 = 0 and joint 5 = 0 in the grid), then propagates each branch frame by frame (warm-started LM, 2-frame layers) along the commanded target path. Any branch that fails to converge on a frame is dropped. The surviving complete paths ("lifts") are scored by joint-limit margin, smoothness and elbow height, and the best compatible L/R pair is chosen with inter-arm clearance in the score.`);
  P();
  P(`| arm | parkStart branches | complete lifts | chosen lift root | root posture q (rad) | min margin (rad) | max step (rad/frame) | RMS step | elbow y range (m) |`);
  P(`|---|---|---|---|---|---|---|---|---|`);
  for (const side of SIDES) {
    const l = lifts[side];
    P(`| ${side} | ${liftSets[side].rootCount} | ${liftSets[side].lifts.length} | #${l.root} | \`[${l.rootQ.map((v) => v.toFixed(2)).join(', ')}]\` | ${l.minMargin.toFixed(3)} | ${l.maxStep.toFixed(3)} | ${l.rms.toFixed(3)} | ${l.elbowMin.toFixed(2)}–${l.elbowMax.toFixed(2)} |`);
  }
  P();
  P(`Solver: \`(J_f^T J_f + λ(1+w) I) dq_f = J_f^T e + λ w (q_post - q_f)\` on the active-set-free joints, adaptive λ (down ×0.3, up ×5), step clamp 0.35 rad, rotation-vector pose error in the world frame. Pair scoring adds a bilateral posture bonus (L and R lifts in the same branch family) on top of margin, smoothness, elbow height and inter-arm clearance. An explicit nullspace projection step \`dq = α n n^T (q_post - q)\` is implemented and unit-tested in \`src/fr3_ik.js\`; the stored trajectory uses pure continuation after global branch selection, so no branch hop can occur between frames (stationary phases move by ${fmt(A.stationaryDrift)} rad/frame).`);
  P();

  // ---- timeline ----
  P(`## Targets and timeline`);
  P();
  P(`Easing: \`easeInOutCubic\` on position, \`easeInOutSine\` on yaw. Transfer x/z use \`easeInOutCubic\`; y uses \`lerp(yLift, yHoverPlace, easeInOutSine(s)) + ${LETTER.transferLift} * sin(pi*s)^2\`; yaw uses \`easeInOutSine\`. Vacuum ramps 0→1 with \`easeInOutSine\` over grip and 1→0 over release. The cup stays vertical (flange \`Ry(yaw) Rx(+PI/2)\`) at every frame, tip y = ${fx(LETTER.thickness, 3)} m at contact.`);
  P();
  P(`| arm | start (s) | cycles end (s) | park move (s) | finish (s) | park hold (s) | parkEnd frames |`);
  P(`|---|---|---|---|---|---|---|`);
  for (const side of SIDES) {
    const f = A.finish[side];
    P(`| ${side} | ${fx(f.start, 3)} | ${fx(f.cyclesEnd, 3)} | ${fx(f.parkMoveStart, 3)}–${fx(f.parkMoveEnd, 3)} | ${fx(f.finishTime, 3)} | ${fx(f.hold, 3)} | ${f.parkEndFrames} (first at frame ${f.firstParkEndFrame}, t=${fx(f.firstParkEndFrame / FPS, 3)} s) |`);
  }
  P();
  // reach check: shoulder (j2) -> flange target at every pick contact
  {
    const sh = { L: forwardKinematics('L', new Array(7).fill(0)).joints[1].origin, R: forwardKinematics('R', new Array(7).fill(0)).joints[1].origin };
    const reach = [];
    for (const side of SIDES) for (const cyc of plans[side].cycles) {
      const tip = cyc.poses.contactPick.pos, fpos = [tip[0], tip[1] + ROBOT.toolLength, tip[2]];
      reach.push({ side, id: cyc.id, d: Math.hypot(fpos[0] - sh[side][0], fpos[1] - sh[side][1], fpos[2] - sh[side][2]) });
    }
    const worstReach = reach.reduce((a, b) => (b.d > a.d ? b : a));
    P(`Shoulder(j2)→flange target distance at pick contact: ${reach.map((r) => `${r.id} ${r.d.toFixed(3)} m`).join(', ')}; worst ${worstReach.id} ${worstReach.d.toFixed(3)} m (the chosen ${worstReach.side} lift keeps a joint-limit margin ≥ ${fx(A.limitStats[worstReach.side].reduce((m, r) => Math.min(m, r.minMargin), Infinity), 3)} rad over the whole clip).`);
    P();
  }
  for (const side of SIDES) {
    P(`### Arm ${side} cycles`);
    P();
    P(`| cycle | letter | start (s) | end (s) | ${PHASE_ORDER.join(' | ')} |`);
    P(`|---|---|---|---|${PHASE_ORDER.map(() => '---|').join('')}`);
    for (const cyc of plans[side].cycles) {
      P(`| ${cyc.index + 1} | ${cyc.id} | ${fx(cyc.start, 3)} | ${fx(cyc.end, 3)} | ${PHASE_ORDER.map((n) => fx(cyc.phases[n].start, 3)).join(' | ')} |`);
    }
    P();
  }

  // ---- IK residuals ----
  P(`## IK residuals`);
  P();
  P(`${A.iterStats.totalSolves} per-frame solves (${FRAME_COUNT} frames × 2 arms), all converged; tolerance ${fmt(A.iterStats.tolerance)} (pos/tilt/yaw/rot). Mean ${A.iterStats.meanIter.toFixed(2)} LM iterations, max ${A.iterStats.maxIter}.`);
  P();
  P(`| quantity | max | frame | t (s) | arm |`);
  P(`|---|---|---|---|---|`);
  const rr = A.maxRes.at;
  P(`| position error (m) | ${fmt(A.maxRes.posErr)} | ${rr.posErr.f} | ${fx(rr.posErr.t, 3)} | ${rr.posErr.side} |`);
  P(`| tilt error (rad) | ${fmt(A.maxRes.tiltErr)} | ${rr.tiltErr.f} | ${fx(rr.tiltErr.t, 3)} | ${rr.tiltErr.side} |`);
  P(`| yaw error (rad) | ${fmt(A.maxRes.yawErr)} | ${rr.yawErr.f} | ${fx(rr.yawErr.t, 3)} | ${rr.yawErr.side} |`);
  P(`| rotation-vector norm (rad) | ${fmt(A.maxRes.rotErr)} | ${rr.rotErr.f} | ${fx(rr.rotErr.t, 3)} | ${rr.rotErr.side} |`);
  P(`| cup tip position error (m) | ${fmt(A.maxRes.tipErr)} | — | — | — |`);
  P();
  P(`The JSON stores \`tip\` and \`yaw\` from FK(q); \`scripts/audit_plan.mjs\` re-derives every frame from the stored \`q\` and config.js and checks them independently.`);
  P();

  // ---- joint limits ----
  P(`## Joint limits`);
  P();
  P(`| arm | joint | lower (rad) | upper (rad) | min q | max q | min margin (rad) | tightest frame | violations |`);
  P(`|---|---|---|---|---|---|---|---|---|`);
  for (const side of SIDES) {
    for (const r of A.limitStats[side]) {
      P(`| ${side} | q${r.joint} | ${r.lo.toFixed(4)} | ${r.hi.toFixed(4)} | ${r.minQ.toFixed(4)} | ${r.maxQ.toFixed(4)} | ${r.minMargin.toFixed(4)} | ${r.minMarginF} | ${r.violations} |`);
    }
  }
  P();
  P(`Limit violations: ${A.limitViolations}.`);
  P();

  // ---- smoothness ----
  P(`## Joint smoothness`);
  P();
  const allTop = [];
  for (const side of SIDES) {
    const qs = ctx.trajectories[side].qs;
    for (let f = 1; f < FRAME_COUNT; f++) for (let j = 0; j < 7; j++) {
      const dq = Math.abs(qs[f][j] - qs[f - 1][j]);
      if (dq > 0.06) allTop.push({ side, f, t: f / FPS, joint: j + 1, dq });
    }
  }
  allTop.sort((a, b) => b.dq - a.dq);
  const topMax = allTop[0];
  const bm = A.boundaryMax;
  P(`Largest single-frame joint step: ${fx(topMax.dq, 4)} rad (${fx(topMax.dq * FPS, 2)} rad/s, ${fx(topMax.dq * 180 / Math.PI, 2)} deg/frame) on ${topMax.side} q${topMax.joint} between frames ${topMax.f - 1}→${topMax.f} (t ${fx(topMax.t, 3)} s, ${ctx.phaseOf(topMax.side, topMax.f)}).`);
  P(`Largest step straddling a phase boundary: ${fx(bm.dq, 4)} rad/frame on ${bm.side} q${bm.joint} at the ${bm.boundary} boundary (t = ${fx(bm.boundaryT, 3)} s, frame ${bm.f}). Stationary-phase motion ≤ ${fmt(A.stationaryDrift)} rad/frame.`);
  P();
  P(`| arm | joint | max abs dq/frame (rad) | frame | t (s) | max speed (rad/s) | mean | median | max abs d2q |`);
  P(`|---|---|---|---|---|---|---|---|---|`);
  for (const side of SIDES) for (const r of A.smooth[side].joints) {
    P(`| ${side} | q${r.joint} | ${r.maxStep.toFixed(4)} | ${r.maxStepF} | ${fx(r.maxStepF / FPS, 3)} | ${(r.maxStep * FPS).toFixed(3)} | ${r.mean.toFixed(4)} | ${r.median.toFixed(4)} | ${r.maxAcc.toFixed(4)} |`);
  }
  P();
  if (allTop.length) {
    P(`Top steps (> 0.06 rad/frame):`);
    P();
    P(`| # | arm | q | dq/frame (rad) | frame | t (s) | phase |`);
    P(`|---|---|---|---|---|---|---|`);
    allTop.slice(0, 10).forEach((s, i) => P(`| ${i + 1} | ${s.side} | q${s.joint} | ${s.dq.toFixed(4)} | ${s.f} | ${fx(s.t, 3)} | ${ctx.phaseOf(s.side, s.f)} |`));
    P();
  }

  // ---- inter-arm clearance ----
  P(`## Inter-arm clearance`);
  P();
  P(`Capsule proxies from FK joints (${ROBOT.linkRadii.join(', ')} m): shoulder(j2)→elbow(j4)→forearm(j5)→wrist(j7)→flange→tip; exact segment-segment distance on all 25 capsule pairs of every frame.`);
  P();
  P(`- Minimum centreline distance: **${fx(A.interArm.center.d, 4)} m** at frame ${A.interArm.center.f} (t = ${fx(A.interArm.center.t, 3)} s), ${A.interArm.center.segL} (L) vs ${A.interArm.center.segR} (R). Floor ${INTER_ARM_CENTER_MIN} m.`);
  P(`- Minimum surface gap (distance minus radii): **${fx(A.interArm.surface.d, 4)} m** at frame ${A.interArm.surface.f} (t = ${fx(A.interArm.surface.t, 3)} s), ${A.interArm.surface.segL} (L) vs ${A.interArm.surface.segR} (R). Floor ${INTER_ARM_SURFACE_MIN} m.`);
  P();

  // ---- bench / tool ----
  P(`## Arm + tool vs bench`);
  P();
  P(`Bench top is y = 0; hard floor ${BENCH_FLOOR} m for every surface sample.`);
  P();
  P(`- Arm links (capsules 0–3, surface y = axis y − radius): lowest **${fx(A.bench.link.y, 4)} m** at frame ${A.bench.link.f} (t = ${fx(A.bench.link.t, 3)} s), ${A.bench.link.side} ${A.bench.link.seg}.`);
  P(`- Tool / cup: flat cup lip plane at the tip (contact plane), tool body tapers from radius ${TOOL_RADIUS} m toward it (the ${fx(CUP_RADIUS * 1000, 0)} mm lip radius is a flat annulus in that plane, not a sphere below it): lowest **${fx(A.bench.tool.y, 4)} m** at frame ${A.bench.tool.f} (t = ${fx(A.bench.tool.t, 3)} s), ${A.bench.tool.side}.`);
  P(`- Cup tip: lowest y = **${fx(A.bench.tip.y, 5)} m** (tile top ${fx(LETTER.thickness, 4)} m) — the cup never sinks into the bench or tile.`);
  P();

  // ---- arm/tool vs letters ----
  P(`## Arm + tool vs letters`);
  P();
  P(`Flat tile OBBs width × depth × ${fx(LETTER.thickness, 3)} m, yawed. Capsule-vs-OBB separation is exact (48-sample scan + golden-section refine; pairs farther than ${LETTER_GAP_CUTOFF} m by a midpoint lower bound are skipped and can only be larger). The own target letter is tested strictly during approach/settle and with the cup body tapering to the lip plane while the cup is intentionally in contact (descend, grip, release, retract) or holding the tile.`);
  P();
  P(`| check | min clearance (m) | frame | t (s) | arm | capsule | letter | phase | type |`);
  P(`|---|---|---|---|---|---|---|---|---|`);
  const row = (label, tr, key = 'c') => {
    const i = tr.info || {};
    P(`| ${label} | ${tr[key] === Infinity ? '> 0.12 (cutoff)' : fx(tr[key], 5)} | ${i.f ?? '—'} | ${i.t !== undefined ? fx(i.t, 3) : '—'} | ${i.side ?? '—'} | ${i.seg ?? '—'} | ${i.letter ?? '—'} | ${i.phase ?? '—'} | ${i.exact === false ? '> cutoff' : 'exact'} |`);
  };
  row('other stationary letters (always)', A.letterHits.other);
  row('own target, hover/approach/settle', A.letterHits.ownTargetHover);
  row('own target, contact phases (tapered cup)', A.letterHits.ownTargetContact);
  row('own held letter vs own arm links', A.letterHits.ownHeldLinks);
  row('own held letter vs own cup (attached)', A.letterHits.ownHeldTool);
  row('held letter vs other arm', A.letterHits.heldOtherArm);
  const hb = A.letterHits.heldBench;
  P(`| held letter bottom vs bench | ${fx(hb.y, 5)} | ${hb.info?.f ?? '—'} | ${hb.info ? fx(hb.info.t, 3) : '—'} | — | — | ${hb.info?.letter ?? '—'} | — | axis |`);
  const sb = A.letterHits.stationaryBench;
  P(`| stationary letter bottom vs bench | ${fx(sb.y, 5)} | ${sb.info?.f ?? '—'} | ${sb.info ? fx(sb.info.t, 3) : '—'} | — | — | ${sb.info?.letter ?? '—'} | — | axis |`);
  P();
  P(`No violations: ${['other stationary letters (always)', 'own target, hover/approach/settle', 'own held letter vs own arm links', 'held letter vs other arm'].every(() => A.letterHits.other.c >= -1e-9 && A.letterHits.ownTargetHover.c >= -1e-9 && A.letterHits.ownHeldLinks.c >= -1e-9 && A.letterHits.heldOtherArm.c >= -1e-9 && A.letterHits.ownTargetContact.c >= -1e-6 && A.letterHits.heldBench.y >= -1e-6) ? 'confirmed' : 'CHECK FAILED'}.`);
  P();

  // ---- letter OBB gaps ----
  P(`## Letter OBB overlaps and gaps`);
  P();
  P(`Pairwise 3-D gaps between all ${LETTERS.length} flat tile OBBs every frame (when y-bands are disjoint the gap is vertical or diagonal; otherwise it is the exact 2-D rectangle distance).`);
  P();
  P(`- All frames: min gap **${fx(A.letterPairs.all.gap, 4)} m** (${A.letterPairs.all.info.a} vs ${A.letterPairs.all.info.b}, frame ${A.letterPairs.all.info.f}, t = ${fx(A.letterPairs.all.info.t, 3)} s, mode ${A.letterPairs.all.info.mode}); overlapping pair-frames: ${A.letterPairs.all.overlap}; separated overflights (footprint overlaps, vertical gap > 0): ${A.letterPairs.all.overflight}.`);
  P(`- Start scatter (frame 0): min gap ${fx(A.letterPairs.start.gap, 4)} m (${A.letterPairs.start.info.a} vs ${A.letterPairs.start.info.b}).`);
  P(`- Final row (frame ${FRAME_COUNT - 1}): min gap ${fx(A.letterPairs.final.gap, 4)} m (${A.letterPairs.final.info.a} vs ${A.letterPairs.final.info.b}); worst adjacent row pair ${fx(A.letterPairs.row.gap, 4)} m (${A.letterPairs.row.a} vs ${A.letterPairs.row.b}; nominal ${LETTER.gap} m between nominal widths).`);
  P(`- Same-arm letters both at rest: min gap ${fx(A.letterPairs.side.gap, 4)} m (${A.letterPairs.side.info?.a} vs ${A.letterPairs.side.info?.b}${A.letterPairs.side.info ? `, frame ${A.letterPairs.side.info.f}` : ''}).`);
  P();
  P(`Closest letter pairs over the whole clip (< ${LETTER_GAP_CUTOFF} m), worst per pair:`);
  P();
  P(`| pair | min gap (m) | frame | t (s) | mode | held A | held B |`);
  P(`|---|---|---|---|---|---|---|`);
  for (const p of A.closePairList.slice(0, 14)) P(`| ${p.a}–${p.b} | ${fx(p.gap, 4)} | ${p.f} | ${fx(p.t, 3)} | ${p.mode} | ${p.heldA ? 'yes' : 'no'} | ${p.heldB ? 'yes' : 'no'} |`);
  P();
  P(`### Start scatter pairwise gaps (frame 0, m)`);
  P();
  {
    const ids = LETTERS.map((l) => l.id);
    P(`| | ${ids.join(' | ')} |`);
    P(`|---|${ids.map(() => '---|').join('')}`);
    for (let a = 0; a < LETTERS.length; a++) {
      const cells = [];
      for (let b = 0; b < LETTERS.length; b++) {
        if (b <= a) { cells.push(''); continue; }
        const la = LETTERS[a], lb = LETTERS[b];
        const sa = A.letterPoses[0][la.id], sb = A.letterPoses[0][lb.id];
        const g = flatBoxGap(makeBox(sa.pos, sa.yaw, la.width / 2, th / 2, la.depth / 2), makeBox(sb.pos, sb.yaw, lb.width / 2, th / 2, lb.depth / 2));
        cells.push(g.gap.toFixed(3));
      }
      P(`| ${ids[a]} | ${cells.join(' | ')} |`);
    }
  }
  P();

  // ---- letter states ----
  P(`## Letter states, attachment and vacuum`);
  P();
  P(`Letters start at their scatter pick poses (centre y = ${fx(th / 2, 4)} m, top face y = ${fx(th, 3)} m), attach exactly at the end of grip, ride the cup with centre = tip − [0, ${fx(th / 2, 4)}, 0] − Ry(φ)·[gx, 0, −gy] and yaw = φ, detach at the start of release at the final place pose, and hold the finished row to the end.`);
  P();
  P(`| letter | arm | grip end (s) | release start (s) | held frames | held offset err (m) | attach/detach contact err (m) | start err | final err |`);
  P(`|---|---|---|---|---|---|---|---|---|`);
  for (const letter of LETTERS) {
    const r = A.timeline[letter.id];
    P(`| ${letter.id} | ${r.arm} | ${fx(r.gripEnd, 4)} | ${fx(r.releaseStart, 4)} | ${r.heldCount} | ${fmt(r.maxHeldErr)} | ${fmt(r.attachErr)} | ${fmt(r.startErr)} | ${fmt(r.finalErr)} |`);
  }
  P();
  P(`- Held-state mismatches vs the grip-end / release-start schedule: ${A.stateErrors.length}.`);
  P(`- Max frame-to-frame letter move: ${fx(A.popChecks.max?.jump ?? 0, 4)} m (frame ${A.popChecks.max?.f}, t = ${fx(A.popChecks.max?.t ?? 0, 3)} s, ${A.popChecks.max?.letter}; held ${A.popChecks.max?.prevHeld}→${A.popChecks.max?.held}). At attach/detach frames the letter is stationary with the cup (0 m pop).`);
  P(`- Vacuum: range [${fx(A.vacMin, 3)}, ${fx(A.vacMax, 3)}], ramp error ${fmt(A.vacRampErr)}; 0 outside grip..release, 1 at grip end, 1→0 over release.`);
  P();

  // ---- cup coverage ----
  P(`## Vacuum cup on solid ink (${fx(CUP_RADIUS * 2000, 0)} mm cup)`);
  P();
  if (!A.coverage.available) {
    P(`Typeface outline check skipped: ${A.coverage.error || 'font file not found'}.`);
  } else {
    P(`Coverage of a disc of radius ${fx(CUP_RADIUS * 1000, 0)} mm centred at \`gripLocal\` against the rendered glyph outlines (Poppins-ExtraBold.typeface.json, same scale as \`src/letters.js\`; the period tile is the lathed ellipse disc).`);
    P();
    P(`| letter | glyph | gripLocal (m) | on solid ink | sealed radius (mm) | cup radius (mm) | seals | suggested offset |`);
    P(`|---|---|---|---|---|---|---|---|`);
    for (const r of A.coverage.rows) P(`| ${r.id} | ${r.ch} | [${r.grip[0].toFixed(3)}, ${r.grip[1].toFixed(3)}] | ${(r.onInkFrac * 100).toFixed(1)}% | ${fx(r.sealedRadius * 1000, 1)} | ${fx(CUP_RADIUS * 1000, 0)} | ${r.safe ? 'yes' : 'NO'} | ${r.suggested ? `[${r.suggested.gx.toFixed(3)}, ${r.suggested.gy.toFixed(3)}]` : '—'} |`);
    P();
    if (A.warn.length) for (const w of A.warn) P(`- Warning: ${w}`);
    else P(`All cups land on solid ink.`);
  }
  P();

  if (configNotes && configNotes.length) {
    P(`## Config notes`);
    P();
    for (const n of configNotes) P(`- ${n}`);
    P();
  }

  P(`## Method notes`);
  P();
  P(`- FK/IK match the renderer chain exactly: URDF offsets FR3_KIN with fixed Rx(roll) then Rz(q), flange at +${FR3_FLANGE_Z} m along joint-7 local z, cup tip ${ROBOT.toolLength} m further; world = mount + R_base · p with R_base = Rx(−90°) (URDF X→world X, Y→−Z, Z→+Y). \`src/test-fr3-ik.js\` checks FK against an independent three.js matrix chain to ~1e-15 and the analytic 6×7 Jacobian against central differences to ~1e-10.`);
  P(`- Tool frame: \`R_tool = Ry(yaw) Rx(+PI/2)\`; its +Z column is (0, −1, 0) for every yaw, so the flange target is always directly above the cup tip by ${ROBOT.toolLength} m.`);
  P(`- Inter-arm clearance uses constant capsule radii ${ROBOT.linkRadii.join(', ')}; the tool capsule is ${TOOL_RADIUS} m (larger than the ${fx(CUP_RADIUS * 1000, 0)} mm cup lip sphere), so the reported gaps are conservative.`);
  P(`- The base/mount column below each shoulder is static hardware and is excluded from the bench check (it is bolted at mount height y = ${ROBOT.mounts.L[1]} m).`);
  P();
  return lines.join('\n') + '\n';
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
function diagConfig(plans) {
  // Human-readable diagnosis used only when the current config is infeasible.
  const notes = [];
  const near = LETTERS.filter((l) => l.pick.z < 0.1);
  notes.push(`Every scattered pick tile must be reachable, and it must leave the arm in a branch that can reach the next pick. With the current scatter this fails: the near-base picks (${near.map((l) => l.id).join(', ') || 'none'}) and/or the far-row picks force a branch that cannot be continued along the whole timeline; see the failure detail above for the exact frame where every branch dies.`);
  if (near.length) notes.push(`Candidate fix: move the near-row picks forward into the forward zone, e.g. ` + near.map((l) => `${l.id} (${l.arm}): z ${l.pick.z} -> ${(l.pick.z + 0.16).toFixed(2)}`).join('; ') + `, and move any parkStart that is unreachable to roughly (+-0.42, 0.31, 0.22). Validate with node src/test-fr3-ik.js (config target poses) before rerunning the planner.`);
  return notes;
}

export function runPlanner(opts = {}) {
  const write = opts.write !== false;
  const verbose = opts.verbose !== false;
  const plans = { L: buildArmPlan('L'), R: buildArmPlan('R') };

  // 1. lifts per arm
  const liftSets = {};
  for (const side of SIDES) {
    const t0 = Date.now();
    const frames = [];
    for (let f = 0; f < FRAME_COUNT; f += LAYER_STEP) frames.push(f);
    if (frames[frames.length - 1] !== FRAME_COUNT - 1) frames.push(FRAME_COUNT - 1);
    const res = propagateLifts(side, plans[side]);
    const ls = { ...res, frames };
    if (res.lifts.length === 0) {
      // record where the last live branches died (for the diagnostic report)
      const k = res.layerSizes.length - 1; // index of first empty layer
      ls.diedAt = { f: frames[k], t: frames[k] / FPS, phase: evaluateArm(plans[side], frames[k] / FPS).phase, cyc: plans[side].cycles[evaluateArm(plans[side], frames[k] / FPS).cycleIndex]?.id };
      ls.lastFrame = frames[Math.max(0, k - 1)];
      ls.lastNodes = res.lastNodes || [];
    }
    liftSets[side] = ls;
    if (verbose) console.log(`[plan] ${side}: ${res.rootCount} parkStart branches, ${res.lifts.length} complete lifts (${((Date.now() - t0) / 1000).toFixed(1)} s)` + (res.lifts.length ? `, best minMargin ${res.lifts[0].minMargin.toFixed(3)} maxStep ${res.lifts[0].maxStep.toFixed(3)}` : ` — all branches die at frame ${ls.diedAt.f} (t=${ls.diedAt.t.toFixed(2)} s, ${ls.diedAt.phase} ${ls.diedAt.cyc || ''})`));
  }

  const infeasible = SIDES.some((s) => liftSets[s].lifts.length === 0);
  if (infeasible) {
    const configNotes = diagConfig(plans);
    const report = buildReport({ plans, lifts: {}, liftSets, A: null, infeasible: true, configNotes });
    if (write) {
      mkdirSync(path.dirname(REPORT_PATH), { recursive: true });
      writeFileSync(REPORT_PATH, report);
    }
    if (verbose) {
      console.error('[plan] no continuous IK lift exists for at least one arm with the current config.js:');
      for (const s of SIDES) console.error(`  ${s}: ${liftSets[s].rootCount} roots, ${liftSets[s].lifts.length} lifts` + (liftSets[s].lifts.length ? '' : `, dead at frame ${liftSets[s].diedAt.f} (${liftSets[s].diedAt.phase} ${liftSets[s].diedAt.cyc || ''})`));
      for (const n of configNotes) console.error('  - ' + n);
      console.error(`[plan] wrote diagnostic report to ${path.relative(ROOT, REPORT_PATH)}`);
    }
    return { ok: false, infeasible: true, liftSets };
  }

  // 2. pair selection
  const radii = ROBOT.linkRadii;
  const candL = liftSets.L.lifts.filter((l) => l.minMargin >= 0.08 && l.maxStep <= 0.30);
  const candR = liftSets.R.lifts.filter((l) => l.minMargin >= 0.08 && l.maxStep <= 0.30);
  const poolL = candL.length ? candL : liftSets.L.lifts;
  const poolR = candR.length ? candR : liftSets.R.lifts;
  const pairs = [];
  for (const l of poolL) for (const r of poolR) {
    const cl = interArmClearance(l, r, radii);
    const marginScore = Math.min(l.minMargin, 0.5) + Math.min(r.minMargin, 0.5);
    const armScore = 2.0 * marginScore - 1.2 * (l.maxStep + r.maxStep) - 8.0 * (l.rms + r.rms) + 0.8 * (Math.min(l.elbowMin, 0.55) + Math.min(r.elbowMin, 0.55));
    const clearScore = 3.0 * Math.min(cl.gap, 0.25) + 1.5 * Math.min(cl.dist, 0.45);
    // bilateral posture bonus: prefer L and R lifts in the same (near-mirrored) branch family
    let symSq = 0;
    for (let f = 0; f < FRAME_COUNT; f += 2) for (let j = 0; j < 7; j++) symSq += (l.qs[f][j] - r.qs[f][j]) ** 2;
    const symRms = Math.sqrt(symSq / (Math.ceil(FRAME_COUNT / 2) * 7));
    const symScore = 0.35 * Math.exp(-symRms / 0.6);
    let score = armScore + clearScore + symScore;
    if (cl.dist <= INTER_ARM_CENTER_MIN || cl.gap <= INTER_ARM_SURFACE_MIN) score -= 50;
    if (l.minMargin < 0.08 || l.maxStep > 0.30) score -= 50;
    if (r.minMargin < 0.08 || r.maxStep > 0.30) score -= 50;
    pairs.push({ l, r, cl, score, symRms });
  }
  pairs.sort((a, b) => b.score - a.score);
  if (verbose) console.log(`[plan] ${pairs.length} lift pairs scored; best score ${pairs[0].score.toFixed(3)} (inter-arm ${pairs[0].cl.dist.toFixed(3)} m centre / ${pairs[0].cl.gap.toFixed(3)} m gap, margins ${pairs[0].l.minMargin.toFixed(3)}/${pairs[0].r.minMargin.toFixed(3)})`);

  // 3. build + validate; if the top pair has a hard failure, try the next pairs
  let chosen = null, built = null, analysis = null;
  for (const pr of pairs.slice(0, 24)) {
    const lifts = { L: pr.l, R: pr.r };
    let b;
    try { b = buildTrajectory(plans, lifts); } catch (err) { if (verbose) console.warn('[plan] candidate pair failed sequential solve:', err.message); continue; }
    const an = analyse(plans, b.trajectories, { L: { root: pr.l.root, rootQ: pr.l.rootQ, minMargin: pr.l.minMargin, maxStep: pr.l.maxStep, rms: pr.l.rms, elbowMin: pr.l.elbowMin, elbowMax: pr.l.elbowMax }, R: { root: pr.r.root, rootQ: pr.r.rootQ, minMargin: pr.r.minMargin, maxStep: pr.r.maxStep, rms: pr.r.rms, elbowMin: pr.r.elbowMin, elbowMax: pr.r.elbowMax } });
    chosen = pr; built = b; analysis = an;
    if (an.hard.length === 0) break;
    if (verbose) console.log(`[plan] candidate pair has ${an.hard.length} hard failure(s); trying next pair`);
  }
  if (!chosen) throw new Error('plan: no candidate lift pair could be solved sequentially');

  const A = analysis;
  const lettersOut = letterEntriesFromFrames(built.rawFrames, plans);

  // 4. trajectory JSON
  const cyclesOut = {};
  for (const side of SIDES) {
    cyclesOut[side] = plans[side].cycles.map((cyc) => ({
      id: cyc.id, start: +cyc.start.toFixed(6), end: +cyc.end.toFixed(6),
      phaseStarts: Object.fromEntries(PHASE_ORDER.map((n) => [n, +cyc.phases[n].start.toFixed(6)])),
    }));
  }
  const framesOut = built.rawFrames.map((fr, f) => ({
    t: +fr.t.toFixed(6),
    arms: {
      L: fr.arms.L.entry,
      R: fr.arms.R.entry,
    },
    letters: lettersOut[f],
  }));
  const phaseOf = (side, f) => {
    const ev = evaluateArm(plans[side], f / FPS);
    return `${ev.phase}${plans[side].cycles[ev.cycleIndex] ? ' ' + plans[side].cycles[ev.cycleIndex].id : ''}`;
  };
  const maxStepInfo = (() => {
    let best = { dq: 0 };
    for (const side of SIDES) { const qs = built.trajectories[side].qs; for (let f = 1; f < FRAME_COUNT; f++) for (let j = 0; j < 7; j++) { const dq = Math.abs(qs[f][j] - qs[f - 1][j]); if (dq > best.dq) best = { dq, side, f, joint: j + 1, t: f / FPS, phase: phaseOf(side, f) }; } }
    return best;
  })();
  const stats = {
    maxPosErr: A.maxRes.posErr, maxTiltErr: A.maxRes.tiltErr, maxYawErr: A.maxRes.yawErr, maxRotErr: A.maxRes.rotErr, maxTipErr: A.maxRes.tipErr,
    ik: { ...A.iterStats, converged: true },
    toolModel: { toolLength: ROBOT.toolLength, cupDiameter: ROBOT.cupDiameter, tipRadius: CUP_RADIUS, note: 'tip = flange + R_flange * [0,0,toolLength]; vertical tool has flange directly above tip' },
    letterThickness: LETTER.thickness,
    limitViolations: A.limitViolations,
    minLimitMargin: Math.min(...SIDES.flatMap((s) => A.limitStats[s].map((r) => r.minMargin))),
    maxJointDelta: maxStepInfo.dq, maxJointDeltaRadPerSec: maxStepInfo.dq * FPS, maxJointDeltaInfo: maxStepInfo,
    maxBoundaryStraddleStep: A.boundaryMax.dq, maxBoundaryStraddleInfo: A.boundaryMax,
    minInterArmClearance: A.interArm.center.d, minInterArmClearanceInfo: A.interArm.center,
    minInterArmSurfaceGap: A.interArm.surface.d, minInterArmSurfaceGapInfo: A.interArm.surface,
    minBenchClearance: Math.min(A.bench.link.y, A.bench.tool.y), minBenchTipY: A.bench.tip.y,
    minLetterGap: A.letterPairs.all.gap, letterOverlaps: A.letterPairs.all.overlap,
    finishTimes: A.finishTimes,
    lifts: { L: { root: chosen.l.root, rootQ: chosen.l.rootQ, minMargin: chosen.l.minMargin, maxStep: chosen.l.maxStep, rms: chosen.l.rms }, R: { root: chosen.r.root, rootQ: chosen.r.rootQ, minMargin: chosen.r.minMargin, maxStep: chosen.r.maxStep, rms: chosen.r.rms } },
    hardFailures: A.hard,
  };
  const trajectory = {
    fps: FPS, duration: DURATION, frameCount: FRAME_COUNT, word: WORD,
    cycles: cyclesOut, frames: framesOut, stats,
  };
  if (write) {
    writeFileSync(TRAJ_PATH, JSON.stringify(trajectory));
    mkdirSync(path.dirname(REPORT_PATH), { recursive: true });
    const repLifts = {
      L: { ...stats.lifts.L, elbowMin: chosen.l.elbowMin, elbowMax: chosen.l.elbowMax },
      R: { ...stats.lifts.R, elbowMin: chosen.r.elbowMin, elbowMax: chosen.r.elbowMax },
    };
    writeFileSync(REPORT_PATH, buildReport({ plans, lifts: repLifts, liftSets, A, infeasible: false, configNotes: [], trajectories: built.trajectories, phaseOf }));
  }
  if (verbose) {
    console.log(`[plan] wrote ${path.relative(ROOT, TRAJ_PATH)} (${(JSON.stringify(trajectory).length / 1024).toFixed(0)} KB) and ${path.relative(ROOT, REPORT_PATH)}`);
    console.log(`[plan] hard checks: ${A.hard.length === 0 ? 'PASS' : 'FAIL (' + A.hard.length + ')'}`);
    for (const h of A.hard) console.error('   FAILED: ' + h);
    console.log(`[plan] IK worst: pos ${fmt(A.maxRes.posErr)} m, tilt ${fmt(A.maxRes.tiltErr)}, yaw ${fmt(A.maxRes.yawErr)}, rot ${fmt(A.maxRes.rotErr)} rad; max step ${maxStepInfo.dq.toFixed(4)} rad/frame (${maxStepInfo.side} q${maxStepInfo.joint} f${maxStepInfo.f}); boundary max ${A.boundaryMax.dq.toFixed(4)}`);
    console.log(`[plan] inter-arm: ${A.interArm.center.d.toFixed(4)} m centre, ${A.interArm.surface.d.toFixed(4)} m surface gap; bench: links ${A.bench.link.y.toFixed(4)} m, tool ${A.bench.tool.y.toFixed(4)} m, tip ${A.bench.tip.y.toFixed(5)} m`);
    console.log(`[plan] letters: min gap ${A.letterPairs.all.gap.toFixed(4)} m (overlaps ${A.letterPairs.all.overlap}); other-letter clearance ${A.letterHits.other.c.toFixed(4)} m; finish L ${A.finish.L.finishTime.toFixed(2)} s, R ${A.finish.R.finishTime.toFixed(2)} s`);
    if (A.warn.length) for (const w of A.warn) console.log('[plan] warning: ' + w);
  }
  return { ok: A.hard.length === 0, infeasible: false, trajectory, analysis: A, chosen, liftSets, built };
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === __filename;
if (isMain) {
  try {
    const res = runPlanner();
    if (!res.ok) process.exit(1);
  } catch (err) {
    console.error('[plan] fatal:', err.stack || err.message || err);
    process.exit(1);
  }
}
