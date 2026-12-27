#!/usr/bin/env node
// Independent sanity checks on the precomputed Jacobian-IK trajectory.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { ARM, LETTERS, FPS, DURATION, WORD } from '../src/config.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const traj = JSON.parse(fs.readFileSync(path.join(ROOT, 'src', 'trajectory.json'), 'utf8'));
const errors = [];
const notes = [];
const fail = (m) => errors.push(m);

function limitFor(side, j) {
  if (j === 0) return ARM.limits.q0[side];
  return ARM.limits['q' + j];
}

if (traj.fps !== FPS) fail(`fps ${traj.fps} != ${FPS}`);
if (Math.abs(traj.duration - DURATION) > 1e-9) fail(`duration ${traj.duration} != ${DURATION}`);
const expectedFrames = Math.round(FPS * DURATION);
if (traj.frames.length !== expectedFrames) fail(`frameCount ${traj.frames.length} != ${expectedFrames}`);
if (traj.word !== WORD) fail(`word ${traj.word} != ${WORD}`);

const ids = LETTERS.map((l) => l.id);
const limViolations = [];
let maxStep = { L: 0, R: 0 }, maxJawStep = 0;
let maxJumpPos = 0, maxJumpYaw = 0, maxHeldPosErr = 0, maxHeldYawErr = 0;
let heldTransitions = 0;
const prevQ = { L: null, R: null };
let prevLetters = null;

traj.frames.forEach((frame, fi) => {
  if (Math.abs(frame.t - fi / FPS) > 1e-6) fail(`frame ${fi} time ${frame.t} != ${fi / FPS}`);
  for (const side of ['L', 'R']) {
    const a = frame.arms?.[side];
    if (!a) { fail(`frame ${fi}: missing arm ${side}`); continue; }
    if (!Array.isArray(a.q) || a.q.length !== 5 || a.q.some((v) => !Number.isFinite(v))) { fail(`frame ${fi}: bad q ${side}`); continue; }
    if (!Number.isFinite(a.jaw) || a.jaw < -1e-9 || a.jaw > 1 + 1e-9) fail(`frame ${fi}: bad jaw ${side} = ${a.jaw}`);
    if (!Array.isArray(a.ee) || a.ee.length !== 3 || a.ee.some((v) => !Number.isFinite(v))) fail(`frame ${fi}: bad ee ${side}`);
    for (let j = 0; j < 5; j++) {
      const [lo, hi] = limitFor(side, j);
      if (a.q[j] < lo - 1e-6 || a.q[j] > hi + 1e-6) limViolations.push({ fi, side, j, v: a.q[j], lo, hi });
      if (prevQ[side]) maxStep[side] = Math.max(maxStep[side], Math.abs(a.q[j] - prevQ[side].q[j]));
    }
    if (prevQ[side]) maxJawStep = Math.max(maxJawStep, Math.abs(a.jaw - prevQ[side].jaw));
    prevQ[side] = { q: [...a.q], jaw: a.jaw };
  }
  for (const id of ids) {
    const s = frame.letters?.[id];
    if (!s) { fail(`frame ${fi}: missing letter ${id}`); continue; }
    if (!Array.isArray(s.pos) || s.pos.length !== 3 || s.pos.some((v) => !Number.isFinite(v))) fail(`frame ${fi}: bad pos ${id}`);
    if (!Number.isFinite(s.yaw)) fail(`frame ${fi}: bad yaw ${id}`);
    const L = LETTERS.find((l) => l.id === id);
    if (s.held) {
      const a = frame.arms[L.arm];
      const ex = Math.abs(s.pos[0] - a.ee[0]);
      const ey = Math.abs(s.pos[1] - (a.ee[1] + L.offsetY));
      const ez = Math.abs(s.pos[2] - a.ee[2]);
      const eyaw = Math.abs(Math.atan2(Math.sin(s.yaw - a.yaw), Math.cos(s.yaw - a.yaw)));
      maxHeldPosErr = Math.max(maxHeldPosErr, ex, ey, ez);
      maxHeldYawErr = Math.max(maxHeldYawErr, eyaw);
    }
    if (prevLetters) {
      const p = prevLetters[id];
      const d = Math.hypot(s.pos[0] - p.pos[0], s.pos[1] - p.pos[1], s.pos[2] - p.pos[2]);
      const dyaw = Math.abs(Math.atan2(Math.sin(s.yaw - p.yaw), Math.cos(s.yaw - p.yaw)));
      maxJumpPos = Math.max(maxJumpPos, d);
      maxJumpYaw = Math.max(maxJumpYaw, dyaw);
      if (s.held !== p.held) {
        heldTransitions++;
        // At a grasp/release boundary the tile must be at the pick or place pose.
        const atPick = Math.hypot(s.pos[0] - L.pick.x, s.pos[2] - L.pick.z);
        const atPlace = Math.hypot(s.pos[0] - L.place.x, s.pos[2] - L.place.z);
        if (Math.min(atPick, atPlace) > 0.004) fail(`frame ${fi}: ${id} held transition away from pick/place (min ${Math.min(atPick, atPlace).toFixed(4)})`);
        if (s.held) {
          // just grasped: y should be pick centre height, yaw pick yaw
          if (Math.abs(s.pos[1] - (L.graspY + L.offsetY)) > 0.004) fail(`frame ${fi}: ${id} grasped at y=${s.pos[1]}`);
        } else {
          // just placed: y should be final centre height, yaw 0
          if (Math.abs(s.pos[1] - (L.graspY + L.offsetY)) > 0.004) fail(`frame ${fi}: ${id} released at y=${s.pos[1]}`);
          if (Math.abs(Math.atan2(Math.sin(s.yaw), Math.cos(s.yaw))) > 0.004) fail(`frame ${fi}: ${id} released yaw=${s.yaw}`);
        }
      }
    }
  }
  prevLetters = frame.letters;
});

if (limViolations.length) fail(`${limViolations.length} joint-limit violations, first: ${JSON.stringify(limViolations[0])}`);
if (maxHeldPosErr > 0.003) fail(`held letter detachment ${maxHeldPosErr.toFixed(5)} m`);
if (maxHeldYawErr > 0.003) fail(`held letter yaw detachment ${maxHeldYawErr.toFixed(5)} rad`);
if (maxJumpPos > 0.085) fail(`letter position jump ${maxJumpPos.toFixed(4)} m/frame`);
if (maxJumpYaw > 0.15) fail(`letter yaw jump ${maxJumpYaw.toFixed(4)} rad/frame`);
if (heldTransitions !== ids.length * 2) fail(`expected ${ids.length * 2} grasp/release transitions, got ${heldTransitions}`);


// Independent FK (matches config.js convention) to catch any mismatch between
// the solver's reported EE pose and the joint angles the renderer consumes.
function fk(side, q) {
  const M = ARM.mounts[side];
  const [q0, q1, q2, q3, q4] = q;
  const c0 = Math.cos(q0), s0 = Math.sin(q0);
  const ry = (v) => [c0 * v[0] + s0 * v[2], v[1], -s0 * v[0] + c0 * v[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const [sy, sz] = [ARM.shoulderOffset[1], ARM.shoulderOffset[2]];
  const shoulder = add(M, ry([0, sy, sz]));
  const elbow = add(shoulder, ry([0, ARM.L1 * Math.sin(q1), ARM.L1 * Math.cos(q1)]));
  const wrist = add(elbow, ry([0, ARM.L2 * Math.sin(q1 + q2), ARM.L2 * Math.cos(q1 + q2)]));
  const th = q1 + q2 + q3;
  const ee = add(wrist, ry([0, ARM.Lg * Math.sin(th), ARM.Lg * Math.cos(th)]));
  return { shoulder, elbow, wrist, ee, theta: th, yaw: q0 - q4 };
}
let maxFkPosErr = 0, maxTiltErr = 0, maxYawErr = 0;
for (const frame of traj.frames) {
  for (const side of ['L', 'R']) {
    const a = frame.arms?.[side];
    if (!a || !Array.isArray(a.q) || a.q.length !== 5 || a.q.some((v) => !Number.isFinite(v))) continue;
    const f = fk(side, a.q);
    maxFkPosErr = Math.max(maxFkPosErr, Math.hypot(f.ee[0] - a.ee[0], f.ee[1] - a.ee[1], f.ee[2] - a.ee[2]));
    maxTiltErr = Math.max(maxTiltErr, Math.abs(f.theta + Math.PI / 2));
    maxYawErr = Math.max(maxYawErr, Math.abs(Math.atan2(Math.sin(f.yaw - a.yaw), Math.cos(f.yaw - a.yaw))));
  }
}
if (maxFkPosErr > 0.002) fail(`arms[].ee disagrees with independent FK by ${maxFkPosErr.toFixed(5)} m`);
if (maxTiltErr > 0.002) fail(`gripper not vertical: |theta+pi/2| up to ${maxTiltErr.toFixed(5)} rad`);
if (maxYawErr > 0.002) fail(`arms[].yaw disagrees with q0-q4 by ${maxYawErr.toFixed(5)} rad`);

// Initial + final poses and 2D oriented-box overlap checks.
function obbCorners(cx, cz, w, d, yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const hw = w / 2, hd = d / 2;
  return [[-hw, -hd], [hw, -hd], [hw, hd], [-hw, hd]].map(([x, z]) => [cx + x * c + z * s, cz - x * s + z * c]);
}
function overlap2D(A, B, margin = 0) {
  const axes = [];
  for (const poly of [A, B]) for (let i = 0; i < 2; i++) {
    const dx = poly[i + 1][0] - poly[i][0], dz = poly[i + 1][1] - poly[i][1];
    const len = Math.hypot(dx, dz); axes.push([-dz / len, dx / len]);
  }
  for (const [ax, az] of axes) {
    const pa = A.map(([x, z]) => x * ax + z * az), pb = B.map(([x, z]) => x * ax + z * az);
    if (Math.max(...pa) + margin < Math.min(...pb) || Math.max(...pb) + margin < Math.min(...pa)) return false;
  }
  return true;
}
function checkPairs(frame, label) {
  const boxes = LETTERS.map((L) => {
    const s = frame.letters[L.id];
    const thick = 0.052;
    return { id: L.id, poly: obbCorners(s.pos[0], s.pos[2], L.width, thick, s.yaw) };
  });
  let overlaps = 0;
  for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
    if (overlap2D(boxes[i].poly, boxes[j].poly, 0.004)) { overlaps++; notes.push(`${label}: ${boxes[i].id} overlaps ${boxes[j].id}`); }
  }
  return overlaps;
}

const f0 = traj.frames[0], fN = traj.frames[traj.frames.length - 1];
for (const L of LETTERS) {
  const s0 = f0.letters[L.id], sN = fN.letters[L.id];
  const p0 = Math.hypot(s0.pos[0] - L.pick.x, s0.pos[2] - L.pick.z);
  const pN = Math.hypot(sN.pos[0] - L.place.x, sN.pos[2] - L.place.z);
  if (p0 > 1e-4) fail(`initial ${L.id} not at pick (${p0.toFixed(5)})`);
  if (Math.abs(s0.yaw - L.pick.yaw) > 1e-4) fail(`initial ${L.id} yaw differs`);
  if (pN > 1e-4) fail(`final ${L.id} not at place (${pN.toFixed(5)})`);
  if (Math.abs(sN.yaw) > 1e-4) fail(`final ${L.id} yaw not 0`);
  if (Math.abs(sN.pos[1] - (L.graspY + L.offsetY)) > 1e-4) fail(`final ${L.id} y differs`);
  if (sN.held) fail(`final ${L.id} still held`);
  if (!s0.held) { /* ok */ }
}
checkPairs(f0, 'initial');
checkPairs(fN, 'final');

// Finish times: last frame in which either arm joint or jaw moves.
let lastMove = 0;
for (let i = 1; i < traj.frames.length; i++) {
  for (const side of ['L', 'R']) {
    const a = traj.frames[i].arms[side], b = traj.frames[i - 1].arms[side];
    const moved = a.q.some((v, k) => Math.abs(v - b.q[k]) > 1e-5) || Math.abs(a.jaw - b.jaw) > 1e-5;
    if (moved) lastMove = traj.frames[i].t;
  }
}

console.log('--- trajectory verification ---');
console.log(`frames: ${traj.frames.length} @ ${traj.fps} fps = ${traj.duration}s`);
console.log(`joint limits: ${limViolations.length ? 'FAIL' : 'OK'}`);
console.log(`independent FK check: max pos ${(maxFkPosErr * 1000).toFixed(4)} mm, tilt ${(maxTiltErr * 180 / Math.PI).toFixed(4)} deg, yaw ${(maxYawErr * 180 / Math.PI).toFixed(4)} deg`);
console.log(`max per-frame joint step: L ${maxStep.L.toFixed(4)} rad, R ${maxStep.R.toFixed(4)} rad; jaw ${maxJawStep.toFixed(4)}`);
console.log(`held-letter detachment: pos ${(maxHeldPosErr * 1000).toFixed(4)} mm, yaw ${(maxHeldYawErr * 180 / Math.PI).toFixed(4)} deg`);
console.log(`max per-frame letter jump: pos ${maxJumpPos.toFixed(4)} m, yaw ${maxJumpYaw.toFixed(4)} rad`);
console.log(`grasp/release transitions: ${heldTransitions}/${ids.length * 2}`);
console.log(`last arm motion: ${lastMove.toFixed(2)}s (final hold ${(traj.duration - lastMove).toFixed(2)}s)`);
if (traj.stats) console.log('planner stats:', JSON.stringify(traj.stats, null, 2));
if (notes.length) console.log('notes:\n  ' + notes.join('\n  '));
if (errors.length) { console.error('\nFAILURES:\n - ' + errors.join('\n - ')); process.exit(1); }
console.log('ALL CHECKS PASSED');
