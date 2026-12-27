#!/usr/bin/env node
// Independent checks for src/trajectory_struggle.json. Rebuilds the FR3 chain
// with three.js Object3D transforms from config.js (no fr3_ik/plan imports),
// then re-checks limits, FK, letter states, bench clearance, inter-arm
// clearance, capsule-vs-letter clearance and letter OBB gaps on every frame.
//
// Run: node scripts/audit_struggle.mjs [--traj=src/trajectory_struggle.json]

import { readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import {
  FPS, DURATION, LETTER, LETTERS, SCHEDULE, ROBOT, FR3_KIN, FR3_FLANGE_Z, ROW, WORD,
} from '../src/config.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const trajArg = process.argv.find((a) => a.startsWith('--traj='));
const TRAJ_PATH = path.join(ROOT, trajArg ? trajArg.slice(7) : 'src/trajectory_struggle.json');
const TRAJ = JSON.parse(readFileSync(TRAJ_PATH, 'utf8'));
const SIDES = ['L', 'R'];
const N = TRAJ.frames.length;
const FPS_T = TRAJ.fps;
const TH = LETTER.thickness;
const radii = ROBOT.linkRadii;
const CUP_R = ROBOT.cupDiameter / 2;
const failures = [];
const notes = [];
const fail = (m) => failures.push(m);
const fx = (x, d = 4) => (Number.isFinite(x) ? x.toFixed(d) : String(x));
const fmt = (x, d = 2) => (Number.isFinite(x) ? x.toExponential(d) : String(x));
const wrap = (a) => { let x = a % (2 * Math.PI); if (x > Math.PI) x -= 2 * Math.PI; else if (x <= -Math.PI) x += 2 * Math.PI; return x; };

// ---- 1. schema ----
{
  if (TRAJ.fps !== FPS) fail(`schema: fps ${TRAJ.fps} != ${FPS}`);
  if (!Number.isFinite(TRAJ.duration) || TRAJ.duration <= 0) fail('schema: bad duration');
  if (TRAJ.frameCount !== N || N !== Math.round(TRAJ.duration * TRAJ.fps)) fail(`schema: frameCount ${TRAJ.frameCount}, frames ${N}, duration ${TRAJ.duration}`);
  if (TRAJ.word !== WORD) fail('schema: word mismatch');
  for (let f = 0; f < N; f++) {
    const fr = TRAJ.frames[f];
    if (Math.abs(fr.t - f / FPS) > 1e-6) fail(`schema frame ${f}: t=${fr.t}`);
    for (const s of SIDES) {
      const a = fr.arms[s];
      if (!a || !Array.isArray(a.q) || a.q.length !== 7 || !a.q.every(Number.isFinite)) fail(`schema frame ${f} ${s}: q invalid`);
      if (!(a.vacuum >= -1e-9 && a.vacuum <= 1 + 1e-9)) fail(`schema frame ${f} ${s}: vacuum ${a.vacuum}`);
      if (!Array.isArray(a.tip) || a.tip.length !== 3 || !a.tip.every(Number.isFinite)) fail(`schema frame ${f} ${s}: tip invalid`);
      if (!Number.isFinite(a.yaw)) fail(`schema frame ${f} ${s}: yaw invalid`);
    }
    for (const L of LETTERS) {
      const st = fr.letters[L.id];
      if (!st || !Array.isArray(st.pos) || st.pos.length !== 3 || !st.pos.every(Number.isFinite) || !Number.isFinite(st.yaw) || typeof st.held !== 'boolean') fail(`schema frame ${f} letter ${L.id}: invalid`);
    }
  }
  if (!Array.isArray(TRAJ.cycles?.L) || !Array.isArray(TRAJ.cycles?.R)) fail('schema: cycles missing');
}

// ---- links from cycles / contactWindows ----
const links = {};
const cycleById = {};
for (const s of SIDES) {
  for (const c of TRAJ.cycles[s]) {
    links[c.letterId] = { side: s, attachFrame: c.attachFrame, releaseFrame: c.releaseFrame, cycle: c };
    cycleById[c.id] = c;
  }
  if (!Array.isArray(TRAJ.contactWindows?.[s])) fail(`schema: contactWindows.${s} missing`);
}
for (const L of LETTERS) {
  const l = links[L.id];
  if (!l) { fail(`cycles: no cycle for ${L.id}`); continue; }
  if (l.side !== L.arm) fail(`cycles: ${L.id} handled by ${l.side}, expected ${L.arm}`);
  if (!(l.attachFrame > 0 && l.attachFrame < l.releaseFrame && l.releaseFrame < N)) fail(`cycles: ${L.id} bad attach/release ${l.attachFrame}/${l.releaseFrame}`);
}
function inContactWindow(side, letterId, f) {
  const ws = TRAJ.contactWindows?.[side] || [];
  for (const w of ws) if (w.letterId === letterId && f >= w.startFrame && f <= w.endFrame) return true;
  return false;
}

// ---- three.js chain ----
function makeArm(side) {
  const root = new THREE.Group();
  root.position.set(...ROBOT.mounts[side]);
  root.rotation.x = -Math.PI / 2;
  let parent = root;
  const pivots = [];
  for (let i = 0; i < 7; i++) {
    const org = new THREE.Group();
    org.position.set(...FR3_KIN[i].xyz);
    org.rotation.set(FR3_KIN[i].roll, 0, 0, 'XYZ');
    const piv = new THREE.Group();
    org.add(piv); parent.add(org); parent = piv; pivots.push(piv);
  }
  const flange = new THREE.Group();
  flange.position.set(0, 0, FR3_FLANGE_Z);
  parent.add(flange);
  const tipObj = new THREE.Group();
  tipObj.position.set(0, 0, ROBOT.toolLength);
  flange.add(tipObj);
  root.updateMatrixWorld(true);
  return { root, pivots, flange, tipObj };
}
function evalArm(arm, q) {
  for (let i = 0; i < 7; i++) arm.pivots[i].rotation.z = q[i];
  arm.root.updateMatrixWorld(true);
  const P = (o) => { const v = new THREE.Vector3().setFromMatrixPosition(o.matrixWorld); return [v.x, v.y, v.z]; };
  const capPts = [P(arm.pivots[1]), P(arm.pivots[3]), P(arm.pivots[4]), P(arm.pivots[6]), P(arm.flange), P(arm.tipObj)];
  const m = new THREE.Matrix4().extractRotation(arm.flange.matrixWorld);
  const e = m.elements;
  const R = [[e[0], e[4], e[8]], [e[1], e[5], e[9]], [e[2], e[6], e[10]]];
  return { capPts, flangePos: P(arm.flange), tip: P(arm.tipObj), R };
}
const armsSim = { L: makeArm('L'), R: makeArm('R') };

// ---- geometry helpers ----
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cl = (x) => Math.min(1, Math.max(0, x));
function segDist(p1, q1, p2, q2) {
  const d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r); let s, t;
  if (a < 1e-18 && e < 1e-18) { s = 0; t = 0; }
  else if (a < 1e-18) { s = 0; t = cl(f / e); }
  else if (e < 1e-18) { t = 0; s = cl(-dot(d1, r) / a); }
  else {
    const b = dot(d1, d2), c = dot(d1, r), den = a * e - b * b;
    s = den > 1e-18 ? cl((b * f - c * e) / den) : 0; t = (b * s + f) / e;
    if (t < 0) { t = 0; s = cl(-c / a); } else if (t > 1) { t = 1; s = cl((b - c) / a); }
  }
  const c1 = add(p1, mul(d1, s)), c2 = add(p2, mul(d2, t));
  return Math.hypot(c1[0] - c2[0], c1[1] - c2[1], c1[2] - c2[2]);
}
function makeBox(L, pos, yaw) { return { c: pos.slice(), yaw, cs: Math.cos(yaw), sn: Math.sin(yaw), hx: L.width / 2, hy: TH / 2, hz: L.depth / 2 }; }
function pointBox(p, box) {
  const dx = p[0] - box.c[0], dy = p[1] - box.c[1], dz = p[2] - box.c[2];
  const lx = box.cs * dx - box.sn * dz, lz = box.sn * dx + box.cs * dz;
  const ex = Math.max(0, Math.abs(lx) - box.hx), ey = Math.max(0, Math.abs(dy) - box.hy), ez = Math.max(0, Math.abs(lz) - box.hz);
  return Math.hypot(ex, ey, ez);
}
function segBoxClearance(a, b, box, radiusFn, cutoff = 0.12) {
  const mid = mul(add(a, b), 0.5), halfLen = 0.5 * Math.hypot(...sub(b, a));
  const rMax = Math.max(radiusFn(0), radiusFn(0.5), radiusFn(1));
  if (pointBox(mid, box) - halfLen - rMax > cutoff) return { clearance: cutoff, exact: false };
  const f = (s) => { const p = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s]; return pointBox(p, box) - radiusFn(s); };
  const NS = 40; let bestS = 0, bestV = Infinity;
  for (let i = 0; i <= NS; i++) { const s = i / NS, v = f(s); if (v < bestV) { bestV = v; bestS = s; } }
  let lo = Math.max(0, bestS - 1 / NS), hi = Math.min(1, bestS + 1 / NS);
  const gr = (Math.sqrt(5) - 1) / 2;
  let x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo), f1 = f(x1), f2 = f(x2);
  for (let it = 0; it < 36; it++) {
    if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = f(x1); }
    else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = f(x2); }
  }
  bestV = Math.min(bestV, f((lo + hi) / 2));
  return { clearance: bestV, exact: true };
}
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
    let s = den > 1e-18 ? cl((bb * ff - cc * ee) / den) : 0, t = (bb * s + ff) / ee;
    if (t < 0) { t = 0; s = cl(-cc / aa); } else if (t > 1) { t = 1; s = cl((bb - cc) / aa); }
    return Math.hypot((a[0] + s * d1x) - (c[0] + t * d2x), (a[1] + s * d1z) - (c[1] + t * d2z));
  };
  let best = Infinity;
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) best = Math.min(best, seg2(cA[i], cA[(i + 1) % 4], cB[j], cB[(j + 1) % 4]));
  return { overlap: false, gap: best };
}
function flatGap(A, B) {
  const vg = Math.abs(B.c[1] - A.c[1]) - (A.hy + B.hy);
  const rel = rectRel(A, B);
  if (vg > 0) return { gap: rel.overlap ? vg : Math.hypot(vg, rel.gap), overlap: false, footprintOverlap: rel.overlap };
  return rel.overlap ? { gap: -Math.min(-vg, 1), overlap: true, footprintOverlap: true } : { gap: rel.gap, overlap: false, footprintOverlap: false };
}

// ---- 2. per-frame state ----
const prevQ = { L: null, R: null };
const prevVac = { L: null, R: null };
const prevLetter = {};
let maxTipStored = 0, maxYawStored = 0, maxTilt = 0, maxAbove = 0;
let limitViol = 0, minMargin = Infinity, minMarginAt = null;
let maxStep = { dq: 0 }, maxStepCross = 0, totalAbsDq = 0;
let maxVacStep = 0, vacViol = 0;
let minInterC = Infinity, minInterCAt = null, minInterG = Infinity, minInterGAt = null;
let minLinkY = Infinity, minToolY = Infinity, minTipY = Infinity, minLinkYAt = null;
let minOther = Infinity, minOtherAt = null, minHover = Infinity, minHoverAt = null, minTargetLinks = Infinity, minTargetLinksAt = null, minHeldLinks = Infinity, minHeldOther = Infinity;
const minHeldOtherAt = { c: Infinity };
let minBenchLetter = Infinity;
let overlaps = 0, minGap = Infinity, minGapAt = null, minRowGap = Infinity;
let heldErr = 0, heldYawErr = 0, heldStateErr = 0, restErr = 0, attachJump = 0, attachJumpAt = null, popMax = 0, popAt = null;
let startErr = 0, finalErr = 0, finalYawErr = 0;
const frameStates = [];

for (let f = 0; f < N; f++) {
  const fr = TRAJ.frames[f]; const t = f / FPS_T;
  const arms = {}, letters = {};
  for (const side of SIDES) {
    const a = fr.arms[side]; const q = a.q;
    for (let j = 0; j < 7; j++) {
      const m = Math.min(q[j] - ROBOT.limits[j][0], ROBOT.limits[j][1] - q[j]);
      if (m < 0) limitViol++;
      if (m < minMargin) { minMargin = m; minMarginAt = { f, t, side, joint: j + 1 }; }
    }
    const s = evalArm(armsSim[side], q);
    const zc = [s.R[0][2], s.R[1][2], s.R[2][2]];
    const tilt = Math.atan2(Math.hypot(zc[0], zc[2]), -zc[1]);
    maxTilt = Math.max(maxTilt, tilt);
    const yawMeas = Math.atan2(s.R[0][1], s.R[0][0]);
    const yawErr = Math.abs(wrap(yawMeas - a.yaw));
    const posStored = Math.hypot(s.tip[0] - a.tip[0], s.tip[1] - a.tip[1], s.tip[2] - a.tip[2]);
    maxTipStored = Math.max(maxTipStored, posStored); maxYawStored = Math.max(maxYawStored, yawErr);
    if (posStored > 1e-7) fail(`${side} f${f}: stored tip vs FK ${fmt(posStored)}`);
    if (yawErr > 1e-7) fail(`${side} f${f}: stored yaw vs FK ${fmt(yawErr)}`);
    const above = Math.hypot(s.flangePos[0] - s.tip[0], s.flangePos[2] - s.tip[2]) + Math.abs((s.flangePos[1] - s.tip[1]) - ROBOT.toolLength);
    maxAbove = Math.max(maxAbove, above);
    if (above > 1e-6) fail(`${side} f${f}: tool not vertical (${fmt(above)})`);
    if (s.tip[1] < TH - 1e-6) fail(`${side} f${f}: tip below tile top ${fx(s.tip[1], 6)}`);
    minTipY = Math.min(minTipY, s.tip[1]);
    // bench: links 0..3
    for (let i = 0; i < 4; i++) {
      const lo = Math.min(s.capPts[i][1], s.capPts[i + 1][1]) - radii[i];
      if (lo < minLinkY) { minLinkY = lo; minLinkYAt = { f, t, side, seg: i }; }
      if (lo < 0.005) fail(`${side} f${f}: link capsule ${i} low ${fx(lo, 4)}`);
    }
    // tool taper
    let toolLo = Math.min(s.capPts[4][1], s.capPts[5][1]);
    for (let i = 0; i <= 48; i++) {
      const u = i / 48, y = s.capPts[4][1] + (s.capPts[5][1] - s.capPts[4][1]) * u;
      toolLo = Math.min(toolLo, y - radii[4] * (1 - u) * (1 - u));
    }
    minToolY = Math.min(minToolY, toolLo);
    if (toolLo < 0.005) fail(`${side} f${f}: tool low ${fx(toolLo, 4)}`);
    // steps
    if (prevQ[side]) {
      for (let j = 0; j < 7; j++) {
        const d = Math.abs(q[j] - prevQ[side][j]); totalAbsDq += d;
        if (d > maxStep.dq) maxStep = { dq: d, f, t, side, joint: j + 1 };
      }
    }
    // vacuum
    if (a.vacuum < -1e-9 || a.vacuum > 1 + 1e-9) vacViol++;
    if (prevVac[side] !== null) maxVacStep = Math.max(maxVacStep, Math.abs(a.vacuum - prevVac[side]));
    prevVac[side] = a.vacuum;
    prevQ[side] = q.slice();
    arms[side] = { q, capPts: s.capPts, tip: s.tip, yawCmd: a.yaw, vacuum: a.vacuum, flangePos: s.flangePos };
  }
  // inter-arm
  for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) {
    const d = segDist(arms.L.capPts[i], arms.L.capPts[i + 1], arms.R.capPts[j], arms.R.capPts[j + 1]);
    if (d < minInterC) { minInterC = d; minInterCAt = { f, t, i, j }; }
    const g = d - radii[i] - radii[j];
    if (g < minInterG) { minInterG = g; minInterGAt = { f, t, i, j }; }
  }
  // letters
  for (const L of LETTERS) {
    const link = links[L.id]; const st = fr.letters[L.id];
    const expectHeld = f >= link.attachFrame && f < link.releaseFrame;
    if (st.held !== expectHeld) { heldStateErr++; fail(`${L.id} f${f}: held=${st.held} expected ${expectHeld}`); }
    const A = arms[L.arm];
    if (st.held) {
      const [gx, gy] = L.gripLocal; const phi = A.yawCmd; const c = Math.cos(phi), s = Math.sin(phi);
      const exp = [A.tip[0] - (gx * c - gy * s), A.tip[1] - TH / 2, A.tip[2] - (-gx * s - gy * c)];
      const e = Math.hypot(st.pos[0] - exp[0], st.pos[1] - exp[1], st.pos[2] - exp[2]);
      heldErr = Math.max(heldErr, e); heldYawErr = Math.max(heldYawErr, Math.abs(wrap(st.yaw - phi)));
      if (e > 2e-6) fail(`${L.id} f${f}: held offset ${fmt(e)}`);
      if (Math.abs(wrap(st.yaw - phi)) > 2e-6) fail(`${L.id} f${f}: held yaw mismatch`);
    } else {
      const rest = f < link.attachFrame ? [L.pick.x, TH / 2, L.pick.z, L.pick.yaw] : [L.place.x, TH / 2, L.place.z, L.place.yaw];
      const e = Math.hypot(st.pos[0] - rest[0], st.pos[1] - rest[1], st.pos[2] - rest[2]) + Math.abs(wrap(st.yaw - rest[3]));
      restErr = Math.max(restErr, e);
      if (e > 2e-6) fail(`${L.id} f${f}: resting pose error ${fmt(e)}`);
    }
    if (f === 0) startErr = Math.max(startErr, Math.hypot(st.pos[0] - L.pick.x, st.pos[1] - TH / 2, st.pos[2] - L.pick.z) + Math.abs(wrap(st.yaw - L.pick.yaw)) + (st.held ? 1 : 0));
    if (f === N - 1) {
      finalErr = Math.max(finalErr, Math.hypot(st.pos[0] - L.place.x, st.pos[1] - TH / 2, st.pos[2] - L.place.z) + (st.held ? 1 : 0));
      finalYawErr = Math.max(finalYawErr, Math.abs(wrap(st.yaw)));
    }
    const bottom = st.pos[1] - TH / 2;
    minBenchLetter = Math.min(minBenchLetter, bottom);
    if (bottom < -1e-7) fail(`${L.id} f${f}: below bench ${fmt(bottom)}`);
    if (prevLetter[L.id]) {
      const pv = prevLetter[L.id]; const jump = Math.hypot(st.pos[0] - pv.pos[0], st.pos[1] - pv.pos[1], st.pos[2] - pv.pos[2]);
      if (jump > popMax) { popMax = jump; popAt = { f, t, letter: L.id, prevHeld: pv.held, held: st.held }; }
      if (pv.held !== st.held) {
        if (jump > attachJump) { attachJump = jump; attachJumpAt = { f, t, letter: L.id, prevHeld: pv.held, held: st.held }; }
        if (jump > 2e-3) fail(`${L.id} f${f}: ${fmt(jump)} m jump at held switch ${pv.held}->${st.held}`);
      }
    }
    prevLetter[L.id] = { pos: st.pos.slice(), held: st.held };
    letters[L.id] = { pos: st.pos, yaw: st.yaw, held: st.held, box: makeBox(L, st.pos, st.yaw) };
  }
  // letter pairs
  for (let a = 0; a < LETTERS.length; a++) for (let b = a + 1; b < LETTERS.length; b++) {
    const la = LETTERS[a], lb = LETTERS[b];
    const A = letters[la.id].box, B = letters[lb.id].box;
    const rel = flatGap(A, B);
    if (rel.overlap || rel.gap <= 0) { overlaps++; fail(`letters ${la.id}/${lb.id} overlap f${f}`); }
    if (rel.gap < minGap) { minGap = rel.gap; minGapAt = { f, t, a: la.id, b: lb.id, footprintOverlap: rel.footprintOverlap }; }
  }
  // arm capsules vs letters
  for (const side of SIDES) {
    const A = arms[side];
    for (const L of LETTERS) {
      const box = letters[L.id].box;
      const ownHeld = letters[L.id].held && L.arm === side;
      const contactWin = inContactWindow(side, L.id, f);
      for (let seg = 0; seg < 5; seg++) {
        const tool = seg === 4;
        if (tool && ownHeld) continue;
        let radiusFn;
        if (tool && contactWin && !letters[L.id].held) radiusFn = (u) => radii[4] * (1 - u) * (1 - u);
        else if (tool) radiusFn = () => CUP_R;
        else radiusFn = () => radii[seg];
        const c = segBoxClearance(A.capPts[seg], A.capPts[seg + 1], box, radiusFn, 0.14).clearance;
        if (ownHeld) {
          if (c < minHeldLinks) minHeldLinks = c;
          if (c < -1e-6) fail(`${side} f${f}: link seg${seg} hits own held ${L.id} (${fmt(c)})`);
        } else if (tool && contactWin) {
          if (c < -2e-3) fail(`${side} f${f}: tool penetrates own contact target ${L.id} (${fmt(c)})`);
          if (c < minTargetLinks) { minTargetLinks = c; minTargetLinksAt = { f, t, side, letter: L.id }; }
        } else {
          if (c < minOther) { minOther = c; minOtherAt = { f, t, side, seg, letter: L.id }; }
          if (c < -1e-6) fail(`${side} f${f}: capsule ${seg} hits ${L.id} (${fmt(c)})`);
        }
      }
    }
  }
  // held letter vs other arm
  for (const L of LETTERS) {
    if (!letters[L.id].held) continue;
    const other = L.arm === 'L' ? 'R' : 'L';
    const A = arms[other], box = letters[L.id].box;
    for (let seg = 0; seg < 5; seg++) {
      const radiusFn = seg === 4 ? () => CUP_R : () => radii[seg];
      const c = segBoxClearance(A.capPts[seg], A.capPts[seg + 1], box, radiusFn, 0.14).clearance;
      if (c < minHeldOther) { minHeldOther = c; minHeldOtherAt.c = c; minHeldOtherAt.f = f; minHeldOtherAt.t = t; minHeldOtherAt.letter = L.id; minHeldOtherAt.seg = seg; }
      if (c < -1e-6) fail(`${other} f${f}: capsule ${seg} hits held ${L.id} (${fmt(c)})`);
    }
  }
  frameStates.push({ arms, letters });
}

// ---- 3. final row, park, finish, thresholds ----
for (let i = 1; i < ROW.length; i++) {
  const la = LETTERS.find((l) => l.order === i - 1), lb = LETTERS.find((l) => l.order === i);
  const rel = rectRel(frameStates[N - 1].letters[la.id].box, frameStates[N - 1].letters[lb.id].box);
  if (rel.overlap) fail(`final row pair ${la.id}/${lb.id} overlaps`);
  minRowGap = Math.min(minRowGap, rel.gap);
}
const finishInfo = {};
for (const side of SIDES) {
  const qEnd = TRAJ.frames[N - 1].arms[side].q;
  const cycleEndFrame = Math.max(...TRAJ.cycles[side].map((c) => c.endFrame));
  // first frame after which q never changes
  let firstStable = N - 1;
  for (let f = N - 1; f >= cycleEndFrame; f--) {
    const q = TRAJ.frames[f].arms[side].q;
    let same = true; for (let j = 0; j < 7; j++) if (Math.abs(q[j] - qEnd[j]) > 1e-6) same = false;
    if (!same) break;
    firstStable = f;
  }
  // confirm truly constant from firstStable on
  for (let f = firstStable; f < N; f++) for (let j = 0; j < 7; j++) if (Math.abs(TRAJ.frames[f].arms[side].q[j] - qEnd[j]) > 1e-6) fail(`${side} f${f}: moves after stable park`);
  const holdFrames = N - firstStable;
  finishInfo[side] = { firstStableFrame: firstStable, finishTime: firstStable / FPS_T, holdFrames, holdSeconds: holdFrames / FPS_T };
  if (holdFrames < 15) fail(`${side}: park hold only ${holdFrames} frames (${(holdFrames / FPS_T).toFixed(2)} s)`);
  // final arm pose ~= parkEnd target
  const pe = SCHEDULE.arms[side].parkEnd;
  const tip = TRAJ.frames[N - 1].arms[side].tip;
  const peDist = Math.hypot(tip[0] - pe.x, tip[1] - pe.y, tip[2] - pe.z);
  finishInfo[side].parkEndErr = peDist;
  if (peDist > 1e-3) fail(`${side}: final tip off parkEnd by ${fx(peDist, 4)} m`);
}

if (limitViol) fail(`${limitViol} joint-limit violations`);
if (maxTilt > 1e-4) fail(`tool tilt ${fmt(maxTilt)} rad`);
if (minInterC < 0.20) fail(`inter-arm centreline ${fx(minInterC)} < 0.20 m`);
if (minInterG < 0.03) fail(`inter-arm surface gap ${fx(minInterG)} < 0.03 m`);
if (minLinkY < 0.005) fail(`arm link bench clearance ${fx(minLinkY)} < 0.005`);
if (minToolY < 0.005) fail(`tool bench clearance ${fx(minToolY)} < 0.005`);
if (maxStep.dq > 0.40) fail(`max joint step ${fx(maxStep.dq)} > 0.40 rad/frame`);
if (heldStateErr || vacViol) fail(`state errors: held ${heldStateErr}, vacuum ${vacViol}`);
if (startErr > 1e-6 || finalErr > 1e-6 || finalYawErr > 1e-6) fail(`start/final errors ${fmt(startErr)}/${fmt(finalErr)}/${fmt(finalYawErr)}`);

console.log(`Independent audit of ${path.relative(ROOT, TRAJ_PATH)} (three.js FK chain rebuilt from config.js)`);
console.log(`  frames ${N} @ ${FPS_T} fps = ${TRAJ.duration}s; attempts ${SIDES.map((s) => `${s}: ${TRAJ.cycles[s].map((c) => `${c.id}×${c.attempts ?? 1}`).join(',')}`).join(' | ')}`);
console.log(`  FK vs stored tip: max ${fmt(maxTipStored)} m; stored yaw vs FK: max ${fmt(maxYawStored)} rad; tilt: max ${fmt(maxTilt)} rad; flange-above-tip error: ${fmt(maxAbove)} m`);
console.log(`  joint limits: ${limitViol} violations, min margin ${minMargin.toFixed(4)} rad (${minMarginAt?.side} q${minMarginAt?.joint} f${minMarginAt?.f})`);
console.log(`  joint smoothness: max step ${maxStep.dq.toFixed(4)} rad/frame (${(maxStep.dq * FPS_T).toFixed(2)} rad/s, ${maxStep.side} q${maxStep.joint} f${maxStep.f} t=${maxStep.t?.toFixed(3)}s)`);
console.log(`  inter-arm: centreline ${minInterC.toFixed(4)} m (f${minInterCAt.f}), surface gap ${minInterG.toFixed(4)} m (f${minInterGAt.f}) [floors 0.20 / 0.03]`);
console.log(`  bench: lowest link surface ${minLinkY.toFixed(4)} m (f${minLinkYAt.f} ${minLinkYAt.side} seg${minLinkYAt.seg}), lowest tool ${minToolY.toFixed(4)} m, lowest cup tip ${minTipY.toFixed(5)} m`);
console.log(`  arm/tool vs letters: other ${minOther.toFixed(4)} m (f${minOtherAt.f} ${minOtherAt.side} seg${minOtherAt.seg} ${minOtherAt.letter}); own target in contact windows ${minTargetLinks.toFixed(4)} m; own held vs links ${minHeldLinks.toFixed(4)} m; held vs other arm ${minHeldOther.toFixed(4)} m (${minHeldOtherAt.letter} seg${minHeldOtherAt.seg} f${minHeldOtherAt.f})`);
console.log(`  letter OBBs: min 3D gap ${minGap.toFixed(4)} m (${minGapAt.a}/${minGapAt.b} f${minGapAt.f} t=${minGapAt.t.toFixed(2)}s footprintOverlap=${minGapAt.footprintOverlap}), overlaps ${overlaps}, final row min gap ${minRowGap.toFixed(4)} m`);
console.log(`  letters: held-state mismatches ${heldStateErr}, held offset err ${fmt(heldErr)} m, resting-pose err ${fmt(restErr)}, max move ${popMax.toFixed(4)} m (f${popAt?.f} ${popAt?.letter} ${popAt?.prevHeld}->${popAt?.held}), max jump across attach/detach ${fmt(attachJump)} m (f${attachJumpAt?.f} ${attachJumpAt?.letter}); vacuum step max ${maxVacStep.toFixed(3)}`);
console.log(`  finish: ${SIDES.map((s) => `${s} stable f${finishInfo[s].firstStableFrame} (${finishInfo[s].finishTime.toFixed(3)}s), hold ${finishInfo[s].holdFrames}f/${finishInfo[s].holdSeconds.toFixed(2)}s`).join(' | ')}`);
for (const n of notes) console.log('  ' + n);
if (failures.length) {
  console.log(`\nAUDIT FAILED: ${failures.length} issue(s)`);
  for (const m of failures.slice(0, 30)) console.log('  - ' + m);
  process.exit(1);
}
console.log('\nAUDIT PASS: trajectory_struggle.json matches config.js and all independent checks hold.');
