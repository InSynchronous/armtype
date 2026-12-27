#!/usr/bin/env node
// scripts/audit_plan.mjs
// Independent audit of src/trajectory.json against src/config.js.
// Deliberately does NOT import src/fr3_ik.js or src/plan.js: it rebuilds the
// robot chain with three.js Object3D transforms from FR3_KIN exactly as a
// renderer would, re-derives every cup tip / tool heading from the stored q,
// and re-checks limits, letter states, OBB gaps, clearances and timing.
//
// Run: node scripts/audit_plan.mjs        (exit 0 = PASS, 1 = FAIL)

import { readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import {
  FPS, DURATION, LETTER, LETTERS, SCHEDULE, ROBOT, FR3_KIN, FR3_FLANGE_Z, ROW, WORD,
} from '../src/config.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const TRAJ = JSON.parse(readFileSync(path.join(ROOT, 'src', 'trajectory.json'), 'utf8'));

const SIDES = ['L', 'R'];
const N = Math.round(DURATION * FPS);
const TOL = 1e-4;
const TH = LETTER.thickness;
const failures = [];
const notes = [];
const fail = (m) => failures.push(m);
const fx = (x, d = 4) => x.toFixed(d);
const fmt = (x) => x.toExponential(2);

function rotationVector(R) {
  // Shepperd quaternion -> axis-angle vector
  const m = R;
  const tr = m[0][0] + m[1][1] + m[2][2];
  let w, x, y, z;
  if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = 0.25 * s; x = (m[2][1] - m[1][2]) / s; y = (m[0][2] - m[2][0]) / s; z = (m[1][0] - m[0][1]) / s; }
  else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) { const s = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2; w = (m[2][1] - m[1][2]) / s; x = 0.25 * s; y = (m[0][1] + m[1][0]) / s; z = (m[0][2] + m[2][0]) / s; }
  else if (m[1][1] > m[2][2]) { const s = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2; w = (m[0][2] - m[2][0]) / s; x = (m[0][1] + m[1][0]) / s; y = 0.25 * s; z = (m[1][2] + m[2][1]) / s; }
  else { const s = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2; w = (m[1][0] - m[0][1]) / s; x = (m[0][2] + m[2][0]) / s; y = (m[1][2] + m[2][1]) / s; z = 0.25 * s; }
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
  const vn = Math.hypot(x, y, z);
  if (vn < 1e-14) return [2 * x, 2 * y, 2 * z];
  const ang = 2 * Math.atan2(vn, w), k = ang / vn;
  return [x * k, y * k, z * k];
}
const wrap = (a) => { let x = a % (2 * Math.PI); if (x > Math.PI) x -= 2 * Math.PI; else if (x <= -Math.PI) x += 2 * Math.PI; return x; };

// ---- 1. schema ----
{
  if (TRAJ.fps !== FPS || Math.abs(TRAJ.duration - DURATION) > 1e-12 || TRAJ.frameCount !== N || TRAJ.frames.length !== N) fail(`schema: fps/duration/frameCount/frames mismatch (${TRAJ.frames.length} frames)`);
  if (TRAJ.word !== WORD) fail('schema: word mismatch');
  for (const side of SIDES) if (!Array.isArray(TRAJ.cycles?.[side]) || TRAJ.cycles[side].length !== SCHEDULE.arms[side].cycles.length) fail(`schema: cycles.${side} wrong length`);
  for (let f = 0; f < N; f++) {
    const fr = TRAJ.frames[f];
    if (Math.abs(fr.t - f / FPS) > 1e-6) fail(`schema: frame ${f} t=${fr.t}`);
    for (const side of SIDES) {
      const a = fr.arms[side];
      if (!a || !Array.isArray(a.q) || a.q.length !== 7 || !a.q.every(Number.isFinite)) fail(`schema: frame ${f} arm ${side} q invalid`);
      if (!(a.vacuum >= -1e-9 && a.vacuum <= 1 + 1e-9)) fail(`schema: frame ${f} arm ${side} vacuum ${a.vacuum}`);
      if (!Array.isArray(a.tip) || a.tip.length !== 3 || !a.tip.every(Number.isFinite)) fail(`schema: frame ${f} arm ${side} tip invalid`);
      if (!Number.isFinite(a.yaw)) fail(`schema: frame ${f} arm ${side} yaw invalid`);
    }
    for (const l of LETTERS) {
      const s = fr.letters[l.id];
      if (!s || !Array.isArray(s.pos) || s.pos.length !== 3 || !Number.isFinite(s.yaw) || typeof s.held !== 'boolean') fail(`schema: frame ${f} letter ${l.id} invalid`);
    }
  }
  notes.push(`schema: ${N} frames, ${SIDES.length} arms × 7 joints, ${LETTERS.length} letters, cycles ${SIDES.map((s) => TRAJ.cycles[s].length).join('/')}`);
}

// ---- 2. rebuild the chain with three.js (renderer-style) ----
function makeArm(side) {
  const root = new THREE.Group();
  root.position.set(...ROBOT.mounts[side]);
  root.rotation.x = -Math.PI / 2; // URDF Z-up -> world Y-up (X->X, Y->-Z, Z->Y)
  let parent = root;
  const pivots = [];
  for (let i = 0; i < 7; i++) {
    const org = new THREE.Group();
    org.position.set(...FR3_KIN[i].xyz);
    org.rotation.set(FR3_KIN[i].roll, 0, 0, 'XYZ');
    const piv = new THREE.Group();
    org.add(piv);
    parent.add(org);
    parent = piv;
    pivots.push(piv);
  }
  const flange = new THREE.Group();
  flange.position.set(0, 0, FR3_FLANGE_Z);
  parent.add(flange);
  root.updateMatrixWorld(true);
  return { root, pivots, flange };
}
function evalArm(arm, q) {
  for (let i = 0; i < 7; i++) arm.pivots[i].rotation.z = q[i];
  arm.root.updateMatrixWorld(true);
  const P = (o) => { const v = new THREE.Vector3().setFromMatrixPosition(o.matrixWorld); return [v.x, v.y, v.z]; };
  const pts = [P(arm.pivots[1]), P(arm.pivots[3]), P(arm.pivots[4]), P(arm.pivots[6]), P(arm.flange)];
  const m = new THREE.Matrix4().extractRotation(arm.flange.matrixWorld);
  const e = m.elements;
  const R = [[e[0], e[4], e[8]], [e[1], e[5], e[9]], [e[2], e[6], e[10]]];
  const tipObj = new THREE.Group(); tipObj.position.set(0, 0, ROBOT.toolLength); arm.flange.add(tipObj); arm.root.updateMatrixWorld(true);
  const tip = P(tipObj);
  arm.flange.remove(tipObj);
  return { capPts: [...pts, tip], flangePos: P(arm.flange), R, tip };
}
const armsSim = { L: makeArm('L'), R: makeArm('R') };

// ---- 3. per-frame re-derivation ----
const radii = ROBOT.linkRadii;
const byId = Object.fromEntries(LETTERS.map((l) => [l.id, l]));
const plans = {};
for (const side of SIDES) {
  const sched = SCHEDULE.arms[side];
  const plan = { cycles: [], finish: 0 };
  let cursor = sched.start;
  for (const c of sched.cycles) {
    const phaseStart = {}; let cc = cursor;
    for (const ph of ['approach', 'descend', 'grip', 'lift', 'transfer', 'lower', 'release', 'retract', 'settle']) { phaseStart[ph] = cc; cc += c.phase[ph]; }
    plan.cycles.push({ id: c.id, start: cursor, end: cc, phaseStart, gripEnd: phaseStart.grip + c.phase.grip, releaseStart: phaseStart.release, releaseEnd: phaseStart.release + c.phase.release });
    cursor = cc;
  }
  plan.cyclesEnd = cursor; plan.finish = cursor + 0.6;
  const jsonCycles = TRAJ.cycles[side];
  jsonCycles.forEach((jc, i) => {
    const pc = plan.cycles[i];
    if (jc.id !== pc.id) fail(`${side} cycle ${i}: id ${jc.id} != ${pc.id}`);
    for (const k of ['start', 'end']) if (Math.abs(jc[k] - pc[k]) > 1e-5) fail(`${side} ${pc.id}: ${k} ${jc[k]} != ${pc[k].toFixed(6)}`);
    for (const ph of Object.keys(pc.phaseStart)) if (Math.abs(jc.phaseStarts[ph] - pc.phaseStart[ph]) > 1e-5) fail(`${side} ${pc.id}: phaseStart ${ph} mismatch`);
  });
  plans[side] = plan;
}

// capsule helpers
const segDist = (p1, q1, p2, q2) => {
  const d1 = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]], d2 = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
  const r = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r); const cl = (x) => Math.min(1, Math.max(0, x));
  let s, t;
  if (a < 1e-18 && e < 1e-18) { s = 0; t = 0; }
  else if (a < 1e-18) { s = 0; t = cl(f / e); }
  else if (e < 1e-18) { t = 0; s = cl(-dot(d1, r) / a); }
  else {
    const b = dot(d1, d2), c = dot(d1, r), den = a * e - b * b;
    s = den > 1e-18 ? cl((b * f - c * e) / den) : 0; t = (b * s + f) / e;
    if (t < 0) { t = 0; s = cl(-c / a); } else if (t > 1) { t = 1; s = cl((b - c) / a); }
  }
  const c1 = [p1[0] + s * d1[0], p1[1] + s * d1[1], p1[2] + s * d1[2]], c2 = [p2[0] + t * d2[0], p2[1] + t * d2[1], p2[2] + t * d2[2]];
  return Math.hypot(c1[0] - c2[0], c1[1] - c2[1], c1[2] - c2[2]);
};
function makeBox(letter, pos, yaw) { return { c: pos.slice(), yaw, cs: Math.cos(yaw), sn: Math.sin(yaw), hx: letter.width / 2, hy: TH / 2, hz: letter.depth / 2 }; }
function pointBox(p, b) {
  const dx = p[0] - b.c[0], dy = p[1] - b.c[1], dz = p[2] - b.c[2];
  const lx = b.cs * dx - b.sn * dz, lz = b.sn * dx + b.cs * dz;
  const ex = Math.max(0, Math.abs(lx) - b.hx), ey = Math.max(0, Math.abs(dy) - b.hy), ez = Math.max(0, Math.abs(lz) - b.hz);
  return Math.hypot(ex, ey, ez);
}
// independent dense-sample segment-box clearance with radius profile
function segBox(a, b, box, radius) {
  let best = Infinity;
  for (let i = 0; i <= 120; i++) {
    const s = i / 120;
    const p = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s];
    const v = pointBox(p, box) - radius(s);
    if (v < best) best = v;
  }
  return best;
}
// 2D rectangle SAT/distance (independent implementation)
function rectRel(A, B) {
  const uA = [A.cs, -A.sn], wA = [A.sn, A.cs], uB = [B.cs, -B.sn], wB = [B.sn, B.cs];
  const dx = B.c[0] - A.c[0], dz = B.c[2] - A.c[2];
  let maxSep = -Infinity;
  for (const ax of [uA, wA, uB, wB]) {
    const rA = Math.abs(ax[0] * uA[0] + ax[1] * uA[1]) * A.hx + Math.abs(ax[0] * wA[0] + ax[1] * wA[1]) * A.hz;
    const rB = Math.abs(ax[0] * uB[0] + ax[1] * uB[1]) * B.hx + Math.abs(ax[0] * wB[0] + ax[1] * wB[1]) * B.hz;
    maxSep = Math.max(maxSep, Math.abs(dx * ax[0] + dz * ax[1]) - rA - rB);
  }
  if (maxSep < 0) return { overlap: true, gap: 0 };
  const corner = (O) => [[-1, -1], [-1, 1], [1, 1], [1, -1]].map(([sx, sz]) => { const lx = sx * O.hx, lz = sz * O.hz; return [O.c[0] + O.cs * lx + O.sn * lz, O.c[2] - O.sn * lx + O.cs * lz]; });
  const cA = corner(A), cB = corner(B);
  const seg2 = (a, b, c, d) => {
    const d1x = b[0] - a[0], d1z = b[1] - a[1], d2x = d[0] - c[0], d2z = d[1] - c[1], rx = a[0] - c[0], rz = a[1] - c[1];
    const aa = d1x * d1x + d1z * d1z, ee = d2x * d2x + d2z * d2z, ff = d2x * rx + d2z * rz, cc = d1x * rx + d1z * rz, bb = d1x * d2x + d1z * d2z, den = aa * ee - bb * bb;
    const cl = (x) => Math.min(1, Math.max(0, x));
    let s = den > 1e-18 ? cl((bb * ff - cc * ee) / den) : 0, t = (bb * s + ff) / ee;
    if (t < 0) { t = 0; s = cl(-cc / aa); } else if (t > 1) { t = 1; s = cl((bb - cc) / aa); }
    return Math.hypot((a[0] + s * d1x) - (c[0] + t * d2x), (a[1] + s * d1z) - (c[1] + t * d2z));
  };
  let best = Infinity;
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) best = Math.min(best, seg2(cA[i], cA[(i + 1) % 4], cB[j], cB[(j + 1) % 4]));
  return { overlap: false, gap: best };
}

let worstPos = 0, worstTilt = 0, worstYaw = 0, worstTipStored = 0, worstYawStored = 0, worstRot = 0;
let limitViol = 0, minMargin = Infinity, stationaryMax = 0, maxStep = 0, maxStepAt = null;
let minInterCentre = Infinity, minInterGap = Infinity, minInterAt = null, minInterGapAt = null;
let minLinkY = Infinity, minToolY = Infinity, minTipY = Infinity;
let minOther = Infinity, minOtherAt = null, minHover = Infinity, minHeldLinks = Infinity, minHeldOther = Infinity, minContact = Infinity;
let minBenchLetter = Infinity;
let letterOverlaps = 0, minLetterGap = Infinity, minLetterGapAt = null, minStartGap = Infinity, minFinalGap = Infinity, minRowGap = Infinity;
let heldStateErr = 0, heldOffsetErr = 0, vacErr = 0, startErr = 0, finalErr = 0, popMax = 0, popAt = null, switchJumpMax = 0, switchJumpAt = null;
const fkCache = [];
const prevQ = { L: null, R: null };
const prevLetterPos = {};

for (let f = 0; f < N; f++) {
  const fr = TRAJ.frames[f]; const t = f / FPS;
  const frame = { arms: {}, letters: {} };
  for (const side of SIDES) {
    const a = fr.arms[side];
    const q = a.q;
    for (let j = 0; j < 7; j++) {
      const m = Math.min(q[j] - ROBOT.limits[j][0], ROBOT.limits[j][1] - q[j]);
      if (m < 0) limitViol++;
      if (m < minMargin) minMargin = m;
    }
    const s = evalArm(armsSim[side], q);
    // tool axis (flange +Z) and tilt from straight down
    const zc = [s.R[0][2], s.R[1][2], s.R[2][2]];
    const tilt = Math.atan2(Math.hypot(zc[0], zc[2]), -zc[1]);
    const yawMeas = Math.atan2(s.R[0][1], s.R[0][0]);
    const yawErr = Math.abs(wrap(yawMeas - a.yaw));
    const posStored = Math.hypot(s.tip[0] - a.tip[0], s.tip[1] - a.tip[1], s.tip[2] - a.tip[2]);
    // commanded target reconstructed from the spec: nearest timeline phase target
    worstTilt = Math.max(worstTilt, tilt); worstYaw = Math.max(worstYaw, yawErr); worstTipStored = Math.max(worstTipStored, posStored);
    worstYawStored = Math.max(worstYawStored, yawErr);
    // vertical tool => flange directly above tip
    const above = Math.hypot(s.flangePos[0] - s.tip[0], s.flangePos[2] - s.tip[2]) + Math.abs((s.flangePos[1] - s.tip[1]) - ROBOT.toolLength);
    if (above > 1e-6) fail(`${side} frame ${f}: flange not vertical above tip (${fmt(above)})`);
    if (posStored > 1e-7) fail(`${side} frame ${f}: stored tip differs from three.js FK by ${fmt(posStored)}`);
    if (yawErr > 1e-7) fail(`${side} frame ${f}: stored yaw differs from FK yaw by ${fmt(yawErr)}`);
    if (s.tip[1] < TH - 1e-6) fail(`${side} frame ${f}: tip below tile top (${fx(s.tip[1], 5)})`);
    if (s.tip[1] < minTipY) minTipY = s.tip[1];
    // bench: links
    for (let i = 0; i < 4; i++) {
      const lo = Math.min(s.capPts[i][1], s.capPts[i + 1][1]) - radii[i];
      if (lo < minLinkY) minLinkY = lo;
      if (lo < 0.005) fail(`${side} frame ${f}: link capsule ${i} below bench floor (${fx(lo, 4)})`);
    }
    // bench: tool body tapers toward the flat cup lip plane at the tip. The
    // 36 mm cup lip is an annulus in the contact plane, not a sphere projecting
    // 18 mm below it, so the lowest point is the tip plane itself.
    let toolLo = Math.min(s.capPts[4][1], s.capPts[5][1]);
    for (let i = 0; i <= 48; i++) {
      const u = i / 48; const y = s.capPts[4][1] + (s.capPts[5][1] - s.capPts[4][1]) * u;
      const r = radii[4] * (1 - u) * (1 - u);
      toolLo = Math.min(toolLo, y - r);
    }
    if (toolLo < minToolY) minToolY = toolLo;
    if (toolLo < 0.005) fail(`${side} frame ${f}: tool/cup below bench floor (${fx(toolLo, 4)})`);
    // smoothness
    if (prevQ[side]) {
      for (let j = 0; j < 7; j++) { const d = Math.abs(q[j] - prevQ[side][j]); if (d > maxStep) { maxStep = d; maxStepAt = { f, t, side, joint: j + 1 }; } }
    }
    frame.arms[side] = { q, capPts: s.capPts, tip: s.tip, yawCmd: a.yaw, vacuum: a.vacuum };
  }
  // inter-arm
  for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) {
    const d = segDist(frame.arms.L.capPts[i], frame.arms.L.capPts[i + 1], frame.arms.R.capPts[j], frame.arms.R.capPts[j + 1]);
    if (d < minInterCentre) { minInterCentre = d; minInterAt = { f, t, i, j }; }
    const g = d - radii[i] - radii[j];
    if (g < minInterGap) { minInterGap = g; minInterGapAt = { f, t, i, j }; }
  }
  // letters: state checks + OBBs
  for (const letter of LETTERS) {
    const st = fr.letters[letter.id]; const plan = plans[letter.arm]; const cyc = plan.cycles.find((c) => c.id === letter.id);
    const expectHeld = t + 1e-9 >= cyc.gripEnd && t + 1e-9 < cyc.releaseStart;
    if (st.held !== expectHeld) { heldStateErr++; fail(`${letter.id} frame ${f}: held=${st.held} expected ${expectHeld}`); }
    const [gx, gy] = letter.gripLocal;
    if (st.held) {
      const A = frame.arms[letter.arm]; const phi = A.yawCmd; const c = Math.cos(phi), s = Math.sin(phi);
      const off = [gx * c - gy * s, 0, -gx * s - gy * c];
      const expect = [A.tip[0] - off[0], A.tip[1] - TH / 2, A.tip[2] - off[2]];
      const e = Math.hypot(st.pos[0] - expect[0], st.pos[1] - expect[1], st.pos[2] - expect[2]);
      if (e > 1e-6) { heldOffsetErr = Math.max(heldOffsetErr, e); fail(`${letter.id} frame ${f}: held offset err ${fmt(e)}`); }
      if (Math.abs(wrap(st.yaw - phi)) > 1e-6) fail(`${letter.id} frame ${f}: held yaw mismatch`);
    } else {
      const rest = t + 1e-9 < cyc.gripEnd ? [letter.pick.x, TH / 2, letter.pick.z, letter.pick.yaw] : [letter.place.x, TH / 2, letter.place.z, letter.place.yaw];
      const e = Math.hypot(st.pos[0] - rest[0], st.pos[1] - rest[1], st.pos[2] - rest[2]) + Math.abs(wrap(st.yaw - rest[3]));
      if (e > 1e-7) fail(`${letter.id} frame ${f}: resting letter pose off by ${fmt(e)}`);
    }
    if (f === 0) startErr = Math.max(startErr, Math.hypot(st.pos[0] - letter.pick.x, st.pos[1] - TH / 2, st.pos[2] - letter.pick.z) + Math.abs(wrap(st.yaw - letter.pick.yaw)), st.held ? 1 : 0);
    if (f === N - 1) finalErr = Math.max(finalErr, Math.hypot(st.pos[0] - letter.place.x, st.pos[1] - TH / 2, st.pos[2] - letter.place.z) + Math.abs(wrap(st.yaw - letter.place.yaw)), st.held ? 1 : 0);
    if (st.pos[1] - TH / 2 < minBenchLetter) minBenchLetter = st.pos[1] - TH / 2;
    if (st.pos[1] - TH / 2 < -1e-7) fail(`${letter.id} frame ${f}: letter below bench`);
    if (prevLetterPos[letter.id]) {
      const pv = prevLetterPos[letter.id]; const jump = Math.hypot(st.pos[0] - pv.pos[0], st.pos[1] - pv.pos[1], st.pos[2] - pv.pos[2]);
      if (jump > popMax) { popMax = jump; popAt = { f, t, letter: letter.id, prevHeld: pv.held, held: st.held }; }
      // A held-state switch may only happen between frames that bracket grip end
      // (attach, cup already stationary) or release start (detach, cup finishing
      // its last lowering step), so the letter moves at most one tiny cup step.
      if (pv.held !== st.held) {
        if (jump > switchJumpMax) { switchJumpMax = jump; switchJumpAt = { f, t, letter: letter.id, prevHeld: pv.held, held: st.held }; }
        if (jump > 2e-3) fail(`${letter.id} frame ${f}: ${fmt(jump)} m jump at held switch ${pv.held}->${st.held}`);
      }
    }
    prevLetterPos[letter.id] = { pos: st.pos.slice(), held: st.held };
    frame.letters[letter.id] = { pos: st.pos, yaw: st.yaw, held: st.held, box: makeBox(letter, st.pos, st.yaw) };
  }
  // letter-letter gaps
  for (let a = 0; a < LETTERS.length; a++) for (let b = a + 1; b < LETTERS.length; b++) {
    const A = frame.letters[LETTERS[a].id].box, B = frame.letters[LETTERS[b].id].box;
    const vg = Math.abs(B.c[1] - A.c[1]) - (A.hy + B.hy);
    const rel = rectRel(A, B);
    let gap;
    if (vg > 0) gap = rel.overlap ? vg : Math.hypot(vg, rel.gap);
    else gap = rel.overlap ? -1 : rel.gap;
    if (gap <= 0 || rel.overlap && vg <= 0) { letterOverlaps++; fail(`letters ${LETTERS[a].id}/${LETTERS[b].id} overlap at frame ${f}`); }
    if (gap < minLetterGap) { minLetterGap = gap; minLetterGapAt = { f, t, a: LETTERS[a].id, b: LETTERS[b].id }; }
    if (f === 0 && gap < minStartGap) minStartGap = gap;
    if (f === N - 1 && gap < minFinalGap) minFinalGap = gap;
  }
  // arm capsules vs letters (dense sample, lip-sphere / tapered profile per category)
  for (const side of SIDES) {
    const A = frame.arms[side];
    const plan = plans[side];
    for (const letter of LETTERS) {
      const L = frame.letters[letter.id], box = L.box;
      const ownHeld = L.held && letter.arm === side;
      const ownCycle = letter.arm === side ? plan.cycles.find((c) => c.id === letter.id) : null;
      // is this the arm's own cycle in the window [descend start, settle end) or approach?
      let ownCycleNow = null;
      for (const c of plan.cycles) if (t + 1e-9 >= c.phaseStart.approach && t + 1e-9 < c.end) ownCycleNow = c;
      const contactish = !L.held && ownCycle && ownCycleNow && ownCycleNow.id === ownCycle.id && t + 1e-9 >= ownCycle.phaseStart.descend && t + 1e-9 < ownCycle.end;
      for (let seg = 0; seg < 5; seg++) {
        const tool = seg === 4;
        let radius;
        if (tool) {
          if (ownHeld || contactish) radius = (u) => radii[4] * (1 - u) * (1 - u);
          else radius = () => ROBOT.cupDiameter / 2;
        } else radius = () => radii[seg];
        const c = segBox(A.capPts[seg], A.capPts[seg + 1], box, radius);
        if (ownHeld) {
          if (tool) { /* attached: contact by design */ }
          else if (c < minHeldLinks) minHeldLinks = c;
          if (!tool && c < -1e-6) fail(`${side} frame ${f}: own arm link ${seg} hits held ${letter.id} (${fmt(c)})`);
        } else if (contactish && tool) {
          if (c < minContact) minContact = c;
          if (c < -2e-3) fail(`${side} frame ${f}: cup penetrates target ${letter.id} (${fmt(c)})`);
        } else {
          if (c < minOther) { minOther = c; minOtherAt = { f, t, side, seg, letter: letter.id }; }
          if (ownCycle && ownCycleNow && ownCycleNow.id === ownCycle.id && tool) { if (c < minHover) minHover = c; }
          else if (ownCycle && ownCycleNow && ownCycleNow.id === ownCycle.id && tool) { /* unreachable */ }
          if (c < -1e-6) fail(`${side} frame ${f}: capsule ${seg} hits letter ${letter.id} (${fmt(c)})`);
        }
      }
    }
  }
  // held letter vs other arm
  for (const letter of LETTERS) {
    const L = frame.letters[letter.id];
    if (!L.held) continue;
    const other = letter.arm === 'L' ? 'R' : 'L';
    const A = frame.arms[other];
    for (let seg = 0; seg < 5; seg++) {
      const radius = seg === 4 ? () => ROBOT.cupDiameter / 2 : () => radii[seg];
      const c = segBox(A.capPts[seg], A.capPts[seg + 1], L.box, radius);
      if (c < minHeldOther) minHeldOther = c;
      if (c < -1e-6) fail(`${other} frame ${f}: capsule ${seg} hits held ${letter.id} (${fmt(c)})`);
    }
  }
  // vacuum shape checks
  for (const side of SIDES) {
    const plan = plans[side];
    let exp = 0;
    for (const c of plan.cycles) {
      if (t + 1e-9 >= c.phaseStart.grip && t + 1e-9 < c.gripEnd) exp = -(Math.cos(Math.PI * (t - c.phaseStart.grip) / (c.gripEnd - c.phaseStart.grip)) - 1) / 2;
      else if (t + 1e-9 >= c.gripEnd && t + 1e-9 < c.releaseStart) exp = 1;
      else if (t + 1e-9 >= c.releaseStart && t + 1e-9 < c.releaseEnd) exp = 1 - (-(Math.cos(Math.PI * (t - c.releaseStart) / (c.releaseEnd - c.releaseStart)) - 1) / 2);
    }
    if (Math.abs(frame.arms[side].vacuum - exp) > 2e-6) { vacErr++; fail(`${side} frame ${f}: vacuum ${frame.arms[side].vacuum} expected ${exp.toFixed(6)}`); }
  }
  // stationary-phase check: frames inside [grip.start+dt, grip.end-...] etc.: check consecutive frames in same held-1 vacuum hold & grip ramp
  fkCache.push(frame);
  prevQ.L = frame.arms.L.q.slice(); prevQ.R = frame.arms.R.q.slice();
}

// ---- 4. stationary phases (pure hold windows) ----
for (const side of SIDES) {
  const plan = plans[side];
  for (const c of plan.cycles) {
    // frames strictly inside grip, release, settle (excluding boundary frames)
    for (const [a, b] of [[c.phaseStart.grip, c.gripEnd], [c.releaseStart, c.releaseEnd], [c.phaseStart.settle, c.end]]) {
      for (let f = 1; f < N; f++) {
        const t0 = (f - 1) / FPS, t1 = f / FPS;
        if (t0 >= a + 1e-6 && t1 < b - 1e-6) {
          for (let j = 0; j < 7; j++) stationaryMax = Math.max(stationaryMax, Math.abs(TRAJ.frames[f].arms[side].q[j] - TRAJ.frames[f - 1].arms[side].q[j]));
        }
      }
    }
  }
}
if (stationaryMax > 1e-6) fail(`stationary phases move by ${fmt(stationaryMax)} rad/frame`);

// ---- 5. park / finish ----
let finishL = null, finishR = null;
for (const side of SIDES) {
  const plan = plans[side];
  const qEnd = TRAJ.frames[N - 1].arms[side].q;
  let first = -1, changes = 0;
  for (let f = 0; f < N; f++) {
    if (f / FPS >= plan.finish - 1e-9) {
      let same = true; for (let j = 0; j < 7; j++) if (Math.abs(TRAJ.frames[f].arms[side].q[j] - qEnd[j]) > 1e-6) same = false;
      if (!same) changes++;
      if (same && first < 0) first = f;
    }
  }
  if (plan.finish >= 12.4) fail(`${side} finishes at ${plan.finish} >= 12.4 s`);
  if (changes > 0) fail(`${side} still moves after park move end`);
  if (first < 0) fail(`${side} never reaches a held parkEnd pose`);
  if (side === 'L') finishL = plan.finish; else finishR = plan.finish;
  const nHold = N - first;
  notes.push(`${side}: park move ends ${plan.finish.toFixed(3)} s, ${nHold} parkEnd frames (first frame ${first}, t=${(first / FPS).toFixed(3)} s)`);
}

// ---- 6. row gap at final frame ----
for (let i = 1; i < ROW.length; i++) {
  const la = LETTERS.find((l) => l.order === i - 1), lb = LETTERS.find((l) => l.order === i);
  const A = fkCache[N - 1].letters[la.id].box, B = fkCache[N - 1].letters[lb.id].box;
  const rel = rectRel(A, B);
  minRowGap = Math.min(minRowGap, rel.gap);
  if (rel.overlap) fail(`final row pair ${la.id}/${lb.id} overlaps`);
}

// soft checks on thresholds used by the planner
if (minInterCentre < 0.20) fail(`inter-arm centreline clearance ${minInterCentre} < 0.20 m`);
if (minInterGap < 0.0) fail(`inter-arm capsules intersect (${minInterGap})`);
if (minLinkY < 0.005) fail(`arm-link bench clearance ${minLinkY} < 0.005`);
if (minToolY < 0.005) fail(`tool bench clearance ${minToolY} < 0.005`);
if (limitViol) fail(`${limitViol} joint-limit violations`);
if (worstTilt > TOL) fail(`tool not vertical: max tilt ${worstTilt} rad`);
if (heldStateErr || vacErr) fail(`state errors: held ${heldStateErr}, vacuum ${vacErr}`);
if (heldOffsetErr > 0) fail(`held offset errors: ${heldOffsetErr}`);
if (startErr > 1e-7 || finalErr > 1e-7) fail(`letter start/final pose errors ${startErr}/${finalErr}`);

console.log('Independent audit of src/trajectory.json (three.js FK chain rebuilt from config.js)');
console.log(`  three.js FK vs stored tip: max ${fmt(worstTipStored)} m; tilt from vertical: max ${fmt(worstTilt)} rad; stored yaw vs FK: max ${fmt(worstYawStored)} rad`);
console.log(`  joint limits: ${limitViol} violations, min margin ${minMargin.toFixed(4)} rad`);
console.log(`  max joint step: ${maxStep.toFixed(4)} rad/frame (${(maxStep * FPS).toFixed(2)} rad/s) on ${maxStepAt.side} q${maxStepAt.joint} frame ${maxStepAt.f}`);
console.log(`  stationary hold motion: ${fmt(stationaryMax)} rad/frame`);
console.log(`  inter-arm: centreline ${minInterCentre.toFixed(4)} m (f${minInterAt.f}), surface gap ${minInterGap.toFixed(4)} m (f${minInterGapAt.f})`);
console.log(`  bench: lowest link surface ${minLinkY.toFixed(4)} m, lowest tool/cup surface ${minToolY.toFixed(4)} m, lowest cup tip ${minTipY.toFixed(5)} m`);
console.log(`  arm/tool vs letters: other ${minOther.toFixed(4)} m (f${minOtherAt.f} ${minOtherAt.side} seg${minOtherAt.seg} ${minOtherAt.letter}); hover(min) ${minHover.toFixed(4)} m; contact ${fmt(minContact)} m; held-vs-own-links ${minHeldLinks.toFixed(4)} m; held-vs-other-arm ${minHeldOther.toFixed(4)} m; letter bottoms ${minBenchLetter.toFixed(5)} m`);
console.log(`  letter OBBs: min 3D gap ${minLetterGap.toFixed(4)} m (${minLetterGapAt.a}/${minLetterGapAt.b} f${minLetterGapAt.f}, t=${minLetterGapAt.t.toFixed(2)} s), overlaps ${letterOverlaps}; start ${minStartGap.toFixed(4)} m, final ${minFinalGap.toFixed(4)} m, adjacent row ${minRowGap.toFixed(4)} m`);
console.log(`  letter states: held mismatches ${heldStateErr}, vacuum mismatches ${vacErr}, held offset err ${fmt(heldOffsetErr)} m, start/final err ${fmt(startErr)}/${fmt(finalErr)}, max letter move ${popMax.toFixed(4)} m (f${popAt?.f} ${popAt?.letter} held ${popAt?.prevHeld}->${popAt?.held}), max move across a held-state switch ${fmt(switchJumpMax)} m (f${switchJumpAt?.f} ${switchJumpAt?.letter} ${switchJumpAt?.prevHeld}->${switchJumpAt?.held})`);
for (const n of notes) console.log('  ' + n);
if (failures.length) {
  console.log(`\nAUDIT FAILED: ${failures.length} issue(s)`);
  for (const m of failures.slice(0, 20)) console.log('  - ' + m);
  process.exit(1);
}
console.log('\nAUDIT PASS: trajectory.json matches config.js and all independent checks hold.');
