#!/usr/bin/env node
// Independent sanity checks on the v2 FR3 trajectory (flat letters, vacuum cups).
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  ROBOT, FR3_KIN, FR3_FLANGE_Z, LETTERS, LETTER, FPS, DURATION, WORD,
} from '../src/config.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const traj = JSON.parse(fs.readFileSync(path.join(ROOT, 'src', 'trajectory.json'), 'utf8'));
const errors = [];
const fail = (m) => errors.push(m);

// ---- small matrix helpers (row-major 3x3 / 4x4) ----
const I3 = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const mul3 = (A, B) => A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const mv3 = (A, v) => A.map((r) => r[0] * v[0] + r[1] * v[1] + r[2] * v[2]);
const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const Rx = (a) => { const c = Math.cos(a), s = Math.sin(a); return [[1, 0, 0], [0, c, -s], [0, s, c]]; };
const Rz = (a) => { const c = Math.cos(a), s = Math.sin(a); return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; };
const RyW = (a) => { const c = Math.cos(a), s = Math.sin(a); return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; };
const T = (R, t) => ({ R, t });
const compose = (A, B) => ({ R: mul3(A.R, B.R), t: add3(mv3(A.R, B.t), A.t) });
const ident = () => ({ R: I3(), t: [0, 0, 0] });

// ---- independent FR3 FK ----
const BASE_R = ROBOT.baseRot;
const TARGET_TOOL_OFFSET = [0, 0, ROBOT.toolLength];
function fk(side, q) {
  let f = { R: BASE_R, t: ROBOT.mounts[side].slice() };
  let flange = null;
  for (let i = 0; i < 7; i++) {
    const k = FR3_KIN[i];
    f = compose(f, T(Rx(k.roll), k.xyz));
    f = compose(f, T(Rz(q[i]), [0, 0, 0]));
    if (i === 6) {
      flange = compose(f, T(I3(), [0, 0, FR3_FLANGE_Z]));
    }
  }
  const tip = add3(flange.t, mv3(flange.R, [0, 0, ROBOT.toolLength]));
  // tool yaw around world Y, derived from flange local +X
  const xAxis = [flange.R[0][0], flange.R[1][0], flange.R[2][0]];
  const yaw = Math.atan2(-xAxis[2], xAxis[0]);
  return { flange, tip, yaw, R: flange.R };
}

function limit(i) { return ROBOT.limits[i]; }

if (traj.fps !== FPS) fail(`fps ${traj.fps} != ${FPS}`);
if (Math.abs(traj.duration - DURATION) > 1e-9) fail(`duration ${traj.duration} != ${DURATION}`);
if (traj.frames.length !== Math.round(FPS * DURATION)) fail(`frameCount ${traj.frames.length}`);
if (traj.word !== WORD) fail(`word ${traj.word} != ${WORD}`);

const ids = LETTERS.map((l) => l.id);
let maxFkErr = 0, maxYawErr = 0, maxOrientErr = 0, maxHeldOffErr = 0, maxHeldYawErr = 0;
let limViol = 0; const maxStep = { L: 0, R: 0 }; let maxVacStep = 0;
let maxJumpPos = 0, maxJumpYaw = 0, heldTransitions = 0;
const prevQ = { L: null, R: null }; let prevLetters = null; let prevVac = { L: 1e9, R: 1e9 };
for (let fi = 0; fi < traj.frames.length; fi++) {
  const frame = traj.frames[fi];
  if (Math.abs(frame.t - fi / FPS) > 1e-6) fail(`frame ${fi} time mismatch`);
  for (const side of ['L', 'R']) {
    const a = frame.arms?.[side];
    if (!a || !Array.isArray(a.q) || a.q.length !== 7) { fail(`frame ${fi}: bad q ${side}`); continue; }
    if (!Number.isFinite(a.vacuum) || a.vacuum < -1e-9 || a.vacuum > 1 + 1e-9) fail(`frame ${fi}: bad vacuum ${side}`);
    for (let j = 0; j < 7; j++) {
      const [lo, hi] = limit(j);
      if (a.q[j] < lo - 1e-5 || a.q[j] > hi + 1e-5) { limViol++; if (limViol <= 3) fail(`frame ${fi} ${side} q${j + 1}=${a.q[j]} outside [${lo},${hi}]`); }
      if (prevQ[side]) maxStep[side] = Math.max(maxStep[side], Math.abs(a.q[j] - prevQ[side][j]));
    }
    if (prevVac[side] < 1e8) maxVacStep = Math.max(maxVacStep, Math.abs(a.vacuum - prevVac[side]));
    prevVac[side] = a.vacuum;
    const f = fk(side, a.q);
    maxFkErr = Math.max(maxFkErr, Math.hypot(f.tip[0] - a.tip[0], f.tip[1] - a.tip[1], f.tip[2] - a.tip[2]));
    maxYawErr = Math.max(maxYawErr, Math.abs(Math.atan2(Math.sin(f.yaw - a.yaw), Math.cos(f.yaw - a.yaw))));
    // tool orientation check: local Z straight down, rotation = Ry(yaw)*Rx(pi/2)
    const Rtar = mul3(RyW(a.yaw), Rx(Math.PI / 2));
    let oe = 0; for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) oe = Math.max(oe, Math.abs(f.R[r][c] - Rtar[r][c]));
    maxOrientErr = Math.max(maxOrientErr, oe);
    prevQ[side] = [...a.q];
  }
  for (const L of LETTERS) {
    const s = frame.letters?.[L.id];
    if (!s) { fail(`frame ${fi}: missing letter ${L.id}`); continue; }
    if (s.held) {
      const a = frame.arms[L.arm];
      const [gx, gy] = L.gripLocal;
      const c = Math.cos(a.yaw), sn = Math.sin(a.yaw);
      const exp = [
        a.tip[0] - (gx * c - gy * sn),
        a.tip[1] - LETTER.thickness / 2,
        a.tip[2] - (-gx * sn - gy * c),
      ];
      maxHeldOffErr = Math.max(maxHeldOffErr, Math.hypot(exp[0] - s.pos[0], exp[1] - s.pos[1], exp[2] - s.pos[2]));
      maxHeldYawErr = Math.max(maxHeldYawErr, Math.abs(Math.atan2(Math.sin(s.yaw - a.yaw), Math.cos(s.yaw - a.yaw))));
    }
    if (prevLetters) {
      const p = prevLetters[L.id];
      maxJumpPos = Math.max(maxJumpPos, Math.hypot(s.pos[0] - p.pos[0], s.pos[1] - p.pos[1], s.pos[2] - p.pos[2]));
      maxJumpYaw = Math.max(maxJumpYaw, Math.abs(Math.atan2(Math.sin(s.yaw - p.yaw), Math.cos(s.yaw - p.yaw))));
      if (s.held !== p.held) {
        heldTransitions++;
        const atPick = Math.hypot(s.pos[0] - L.pick.x, s.pos[2] - L.pick.z);
        const atPlace = Math.hypot(s.pos[0] - L.place.x, s.pos[2] - L.place.z);
        if (Math.min(atPick, atPlace) > 0.004) fail(`frame ${fi}: ${L.id} held transition away from pick/place`);
        if (s.held && Math.abs(s.pos[1] - LETTER.thickness / 2) > 0.003) fail(`frame ${fi}: ${L.id} attached at wrong height`);
        if (!s.held && (Math.abs(s.pos[1] - LETTER.thickness / 2) > 0.003 || Math.abs(s.yaw) > 0.004)) fail(`frame ${fi}: ${L.id} released at wrong pose`);
      }
    }
  }
  prevLetters = frame.letters;
}
if (maxFkErr > 0.002) fail(`arms.tip disagrees with independent FK by ${maxFkErr.toFixed(5)} m`);
if (maxYawErr > 0.002) fail(`arms.yaw disagrees with FK by ${maxYawErr.toFixed(5)} rad`);
if (maxOrientErr > 0.003) fail(`tool orientation deviates from Ry(yaw)Rx(pi/2) by ${maxOrientErr.toFixed(5)}`);
if (maxHeldOffErr > 0.003) fail(`held letter offset mismatch ${maxHeldOffErr.toFixed(5)} m`);
if (maxHeldYawErr > 0.003) fail(`held letter yaw mismatch ${maxHeldYawErr.toFixed(5)} rad`);
if (heldTransitions !== ids.length * 2) fail(`expected ${ids.length * 2} grasp/release transitions, got ${heldTransitions}`);

// ---- 2D OBB helper for flat glyph footprints ----
function corners(cx, cz, w, d, yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw), hw = w / 2, hd = d / 2;
  // glyph local x right, glyph local y(up) maps to world -Z: world = (x c + z s, -x s + z c)
  return [[-hw, -hd], [hw, -hd], [hw, hd], [-hw, hd]].map(([x, z]) => [cx + x * c + z * s, cz - x * s + z * c]);
}
function overlap(A, B, margin = 0) {
  const axes = [];
  for (const poly of [A, B]) for (let i = 0; i < 2; i++) {
    const dx = poly[i + 1][0] - poly[i][0], dz = poly[i + 1][1] - poly[i][1], L = Math.hypot(dx, dz);
    axes.push([-dz / L, dx / L]);
  }
  for (const [ax, az] of axes) {
    const pa = A.map(([x, z]) => x * ax + z * az), pb = B.map(([x, z]) => x * ax + z * az);
    if (Math.max(...pa) + margin < Math.min(...pb) || Math.max(...pb) + margin < Math.min(...pa)) return false;
  }
  return true;
}
function pairOverlaps(frame) {
  const list = LETTERS.map((L) => ({ id: L.id, y: frame.letters[L.id].pos[1], poly: corners(frame.letters[L.id].pos[0], frame.letters[L.id].pos[2], L.width, L.depth, frame.letters[L.id].yaw) }));
  const hits = [];
  for (let i = 0; i < list.length; i++) for (let j = i + 1; j < list.length; j++) {
    if (Math.abs(list[i].y - list[j].y) >= LETTER.thickness - 0.002) continue; // vertically separated (overflight)
    if (overlap(list[i].poly, list[j].poly, 0.002)) hits.push(`${list[i].id}/${list[j].id}`);
  }
  return hits;
}
let overlapFrames = 0; const sampleOverlap = new Set();
for (let fi = 0; fi < traj.frames.length; fi++) {
  const h = pairOverlaps(traj.frames[fi]);
  if (h.length) { overlapFrames++; h.forEach((x) => sampleOverlap.add(x)); }
}
if (overlapFrames) fail(`${overlapFrames} frames with overlapping letter footprints: ${[...sampleOverlap].join(', ')}`);

// start / end poses
const f0 = traj.frames[0], fN = traj.frames[traj.frames.length - 1];
for (const L of LETTERS) {
  const s0 = f0.letters[L.id], sN = fN.letters[L.id];
  if (Math.hypot(s0.pos[0] - L.pick.x, s0.pos[2] - L.pick.z) > 1e-4 || Math.abs(s0.pos[1] - LETTER.thickness / 2) > 1e-4) fail(`initial ${L.id} pose`);
  if (Math.abs(Math.atan2(Math.sin(s0.yaw - L.pick.yaw), Math.cos(s0.yaw - L.pick.yaw))) > 1e-4) fail(`initial ${L.id} yaw`);
  if (Math.hypot(sN.pos[0] - L.place.x, sN.pos[2] - L.place.z) > 1e-4 || Math.abs(sN.pos[1] - LETTER.thickness / 2) > 1e-4) fail(`final ${L.id} pose`);
  if (Math.abs(Math.atan2(Math.sin(sN.yaw), Math.cos(sN.yaw))) > 1e-4) fail(`final ${L.id} yaw`);
  if (sN.held) fail(`final ${L.id} still held`);
  if (s0.held) fail(`initial ${L.id} held`);
}
// last motion frame
let lastMove = 0;
for (let i = 1; i < traj.frames.length; i++) for (const side of ['L', 'R']) {
  const a = traj.frames[i].arms[side], b = traj.frames[i - 1].arms[side];
  if (a.q.some((v, k) => Math.abs(v - b.q[k]) > 1e-5) || Math.abs(a.vacuum - b.vacuum) > 1e-5) lastMove = traj.frames[i].t;
}

console.log('--- v2 trajectory verification ---');
console.log(`frames ${traj.frames.length} @ ${traj.fps} fps = ${traj.duration}s`);
console.log(`FK check: tip ${(maxFkErr * 1000).toFixed(4)} mm, yaw ${(maxYawErr * 180 / Math.PI).toFixed(4)} deg, tool-orientation max elem ${maxOrientErr.toExponential(2)}`);
console.log(`joint limits: ${limViol ? 'FAIL (' + limViol + ')' : 'OK'}; max step L ${maxStep.L.toFixed(4)} rad/frame, R ${maxStep.R.toFixed(4)} rad/frame; vacuum step ${maxVacStep.toFixed(3)}`);
console.log(`held letters: offset err ${(maxHeldOffErr * 1000).toFixed(4)} mm, yaw err ${(maxHeldYawErr * 180 / Math.PI).toFixed(4)} deg; transitions ${heldTransitions}/${ids.length * 2}`);
console.log(`max per-frame letter jump: pos ${maxJumpPos.toFixed(4)} m, yaw ${maxJumpYaw.toFixed(4)} rad`);
console.log(`footprint overlaps: ${overlapFrames} frames`);
console.log(`last arm motion: ${lastMove.toFixed(2)}s (hold ${(traj.duration - lastMove).toFixed(2)}s)`);
if (traj.stats) console.log('stats:', JSON.stringify(traj.stats, (k, v) => typeof v === 'number' ? +v.toPrecision(5) : v, 1).slice(0, 1600));
if (errors.length) { console.error('\nFAILURES:\n - ' + errors.join('\n - ')); process.exit(1); }
console.log('ALL CHECKS PASSED');
