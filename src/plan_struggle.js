#!/usr/bin/env node
// Solves the exploratory "policy" timeline (src/struggle-program.js) with the
// same 7-DOF damped Jacobian IK used by the clean cut, then writes
// src/trajectory_struggle.json and out/plan-report-struggle.md.
//
// Run: node src/plan_struggle.js

import { writeFileSync, mkdirSync, existsSync, readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  FPS, WORD, LETTER, LETTERS, ROBOT,
} from './config.js';
import {
  solveIK, forwardKinematics, poseError, wrapAngle,
} from './fr3_ik.js';
import {
  buildStrugglePrograms, evaluateProgram, STRUGGLE_DURATION, STRUGGLE_FRAME_COUNT, STRUGGLE_NAME,
} from './struggle-program.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT = path.resolve(__dirname, '..');
const OUT_TRAJ = path.join(__dirname, 'trajectory_struggle.json');
const OUT_REPORT = path.join(ROOT, 'out', 'plan-report-struggle.md');
const BASE_TRAJ = path.join(__dirname, 'trajectory.json');

const SIDES = ['L', 'R'];
const IK_OPTS = {
  posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8,
  maxIter: 220, lambda: 1e-3, postureWeight: 0, maxStep: 0.35,
};
const TH = LETTER.thickness;

function loadWarmStart() {
  if (!existsSync(BASE_TRAJ)) return null;
  try {
    const base = JSON.parse(readFileSync(BASE_TRAJ, 'utf8'));
    const f0 = base?.frames?.[0]?.arms;
    if (!f0?.L?.q || !f0?.R?.q) return null;
    return { L: f0.L.q.slice(), R: f0.R.q.slice() };
  } catch (_) { return null; }
}

function heldOffset(L, yaw) {
  const [gx, gy] = L.gripLocal;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [gx * c - gy * s, 0, -gx * s - gy * c];
}

function solveAll(programs) {
  const warmStart = loadWarmStart();
  const solved = {};
  for (const side of SIDES) {
    const prog = programs.arms[side];
    let warm = warmStart ? warmStart[side].slice() : null;
    const qs = [], iter = [], fks = [];
    const res = { posErr: 0, tiltErr: 0, yawErr: 0, rotErr: 0, tipErr: 0 };
    const resAt = {};
    let failures = 0, iterSum = 0, iterMax = 0;
    if (!warm) {
      const ev0 = evaluateProgram(prog, 0);
      const r0 = solveIK(side, { pos: ev0.pos, yaw: ev0.yaw }, undefined, { ...IK_OPTS, maxIter: 400 });
      if (!r0.converged) throw new Error(`no warm start and initial IK failed for ${side}`);
      warm = r0.q.slice();
    }
    for (let f = 0; f < prog.frameCount; f++) {
      const ev = evaluateProgram(prog, f);
      const target = { pos: ev.pos, yaw: ev.yaw };
      let r = solveIK(side, target, warm, IK_OPTS);
      if (!r.converged) {
        // retry from the same warm start with a larger iteration budget
        const r2 = solveIK(side, target, warm, { ...IK_OPTS, maxIter: 600, maxStep: 0.5 });
        if (r2.converged) r = r2;
      }
      if (!r.converged) {
        failures++;
        if (failures <= 12) {
          console.error(`[struggle] IK miss ${side} f=${f} t=${(f / FPS).toFixed(3)} phase=${ev.phase} cycle=${ev.cycleIndex} target=${ev.pos.map((x) => x.toFixed(4)).join(',')} yaw=${ev.yaw.toFixed(3)} err=${r.posErr.toExponential(2)}/${r.rotErr.toExponential(2)}`);
        }
      }
      const fk = r.fk || forwardKinematics(side, r.q);
      const pe = poseError(side, r.q, target, fk);
      const tipErr = Math.hypot(fk.tip[0] - target.pos[0], fk.tip[1] - target.pos[1], fk.tip[2] - target.pos[2]);
      for (const [k, v] of [['posErr', pe.posErr], ['tiltErr', pe.tiltErr], ['yawErr', Math.abs(pe.yawErr)], ['rotErr', pe.rotErr], ['tipErr', tipErr]]) {
        if (v > res[k]) { res[k] = v; resAt[k] = { f, t: +(f / FPS).toFixed(3), side, phase: ev.phase }; }
      }
      qs.push(r.q.slice());
      iter.push(r.iter);
      fks.push(fk);
      iterSum += r.iter; iterMax = Math.max(iterMax, r.iter);
      warm = r.q.slice();
    }
    solved[side] = { qs, iter, fks, res, resAt, failures, meanIter: iterSum / prog.frameCount, maxIter: iterMax };
  }
  return solved;
}

function buildTrajectory(programs, solved) {
  const links = {};
  for (const side of SIDES) Object.assign(links, programs.arms[side].letterLinks);
  const frames = [];
  for (let f = 0; f < STRUGGLE_FRAME_COUNT; f++) {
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
      };
    }
    const letters = {};
    for (const L of LETTERS) {
      const link = links[L.id];
      const fk = solved[link.arm].fks[f];
      const a = arms[link.arm];
      const pick = { pos: [L.pick.x, TH / 2, L.pick.z], yaw: L.pick.yaw, held: false };
      const place = { pos: [L.place.x, TH / 2, L.place.z], yaw: L.place.yaw, held: false };
      let st;
      if (f < link.attachFrame) st = pick;
      else if (f < link.releaseFrame) {
        const off = heldOffset(L, fk.yaw);
        st = { pos: [fk.tip[0] - off[0], fk.tip[1] - TH / 2, fk.tip[2] - off[2]], yaw: wrapAngle(fk.yaw), held: true };
      } else st = place;
      letters[L.id] = {
        pos: st.pos.map((v) => +v.toFixed(9)), yaw: +st.yaw.toFixed(9), held: st.held,
      };
    }
    frames.push({ t, arms, letters });
  }

  const cyclesOut = {}, contactOut = {}, beats = [];
  let parkMoveFrame = 0;
  for (const side of SIDES) {
    const prog = programs.arms[side];
    const firstCycle = prog.cycles[0];
    cyclesOut[side] = prog.cycles.map((c) => ({
      id: c.id, letterId: c.letterId, attempts: c.attempts,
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
    parkMoveFrame = Math.max(parkMoveFrame, firstCycle ? prog.finishFrame : 0);
  }
  beats.sort((a, b) => a.frame - b.frame || (a.side < b.side ? -1 : 1));

  const stats = {
    name: STRUGGLE_NAME,
    duration: STRUGGLE_DURATION,
    frameCount: STRUGGLE_FRAME_COUNT,
    ik: Object.fromEntries(SIDES.map((s) => [s, {
      failures: solved[s].failures, maxPosErr: solved[s].res.posErr, maxTiltErr: solved[s].res.tiltErr,
      maxYawErr: solved[s].res.yawErr, maxRotErr: solved[s].res.rotErr, meanIter: solved[s].meanIter, maxIter: solved[s].maxIter,
    }])),
    attempts: {
      L: programs.arms.L.cycles.map((c) => ({ id: c.id, attempts: c.attempts })),
      R: programs.arms.R.cycles.map((c) => ({ id: c.id, attempts: c.attempts })),
    },
    failedAttempts: SIDES.reduce((n, s) => n + programs.arms[s].cycles.reduce((m, c) => m + c.attempts - 1, 0), 0),
    abortedPlacements: SIDES.reduce((n, s) => n + programs.arms[s].cycles.filter((c) => c.phases.some((p) => p.name === 'lower-1')).length, 0),
    finishFrames: { L: programs.arms.L.finishFrame, R: programs.arms.R.finishFrame },
    finishTimes: { L: +(programs.arms.L.finishFrame / FPS).toFixed(3), R: +(programs.arms.R.finishFrame / FPS).toFixed(3) },
  };

  return {
    name: STRUGGLE_NAME,
    fps: FPS, duration: STRUGGLE_DURATION, frameCount: STRUGGLE_FRAME_COUNT, word: WORD,
    cycles: cyclesOut, contactWindows: contactOut, beats, frames, stats,
  };
}

function basicAnalysis(programs, solved, traj) {
  const out = { steps: {}, limits: {}, residuals: {}, finish: traj.stats.finishTimes };
  for (const side of SIDES) {
    const qs = solved[side].qs;
    let maxStep = { dq: 0 }, maxStepCross = 0;
    let minMargin = { m: Infinity };
    const joints = [];
    for (let j = 0; j < 7; j++) {
      let lo = Infinity, hi = -Infinity;
      for (let f = 0; f < STRUGGLE_FRAME_COUNT; f++) {
        const q = qs[f][j];
        lo = Math.min(lo, q); hi = Math.max(hi, q);
        const m = Math.min(q - ROBOT.limits[j][0], ROBOT.limits[j][1] - q);
        if (m < minMargin.m) minMargin = { m, side, joint: j + 1, f, t: +(f / FPS).toFixed(3) };
      }
      joints.push({ joint: j + 1, lo: +lo.toFixed(4), hi: +hi.toFixed(4), margin: +Math.min(lo - ROBOT.limits[j][0], ROBOT.limits[j][1] - hi).toFixed(4) });
    }
    for (let f = 1; f < STRUGGLE_FRAME_COUNT; f++) {
      for (let j = 0; j < 7; j++) {
        const dq = Math.abs(qs[f][j] - qs[f - 1][j]);
        if (dq > maxStep.dq) maxStep = { dq, side, joint: j + 1, f, t: +(f / FPS).toFixed(3) };
      }
    }
    out.steps[side] = maxStep;
    out.limits[side] = { minMargin, joints };
    out.residuals[side] = solved[side].res;
  }
  return out;
}

function writeReport(programs, solved, traj, basic) {
  const L = [];
  const P = (s = '') => L.push(s);
  P(`# Exploratory cut: trajectory report`);
  P();
  P(`Generated by \`node src/plan_struggle.js\` from \`src/struggle-program.js\`. ${STRUGGLE_FRAME_COUNT} frames at ${FPS} fps (${STRUGGLE_DURATION} s). The same 7-DOF FR3 chain and Levenberg–Marquardt Jacobian IK as the clean cut solve every frame; the target path adds overshoot, action-block chatter, failed vacuum attempts, test lifts and aborted placements.`);
  P();
  P(`## Summary`);
  P();
  P(`- Failed vacuum attempts (no tile attached): ${traj.stats.failedAttempts} (${Object.entries(traj.stats.attempts).map(([s, a]) => `${s}: ${a.map((c) => `${c.id}×${c.attempts}`).join(', ')}`).join('; ')}).`);
  P(`- Aborted placements (pulled back up before release): ${traj.stats.abortedPlacements}.`);
  P(`- Park/finish: L ${basic.finish.L.toFixed(3)} s, R ${basic.finish.R.toFixed(3)} s (clip ends ${STRUGGLE_DURATION.toFixed(2)} s).`);
  P(`- IK failures: L ${solved.L.failures}, R ${solved.R.failures}.`);
  for (const s of SIDES) {
    const r = solved[s].res;
    P(`- ${s} worst residual: pos ${r.posErr.toExponential(2)} m, tilt ${r.tiltErr.toExponential(2)} rad, yaw ${r.yawErr.toExponential(2)} rad, rot ${r.rotErr.toExponential(2)} rad; min limit margin ${basic.limits[s].minMargin.m.toFixed(4)} rad (q${basic.limits[s].minMargin.joint}, f${basic.limits[s].minMargin.f}).`);
  }
  P();
  P(`## Cycles`);
  P();
  for (const s of SIDES) {
    P(`### Arm ${s}`);
    P();
    P(`| letter | attempts | start (s) | attach (s) | release (s) | end (s) | phases |`);
    P(`|---|---|---|---|---|---|---|`);
    for (const c of programs.arms[s].cycles) {
      P(`| ${c.id} | ${c.attempts} | ${(c.startFrame / FPS).toFixed(3)} | ${(c.attachFrame / FPS).toFixed(3)} | ${(c.releaseFrame / FPS).toFixed(3)} | ${(c.endFrame / FPS).toFixed(3)} | ${c.phases.map((p) => `${p.name}@${p.t.toFixed(2)}`).join(', ')} |`);
    }
    P();
  }
  P(`## Beats`);
  P();
  P(`| t (s) | arm | event |`);
  P(`|---|---|---|`);
  for (const b of traj.beats) P(`| ${b.t.toFixed(2)} | ${b.side} | ${b.text} |`);
  P();
  P(`## Joint ranges and steps`);
  P();
  for (const s of SIDES) {
    P(`- ${s}: max step ${basic.steps[s].dq.toFixed(4)} rad/frame on q${basic.steps[s].joint} at f${basic.steps[s].f} (t=${basic.steps[s].t} s, ${(basic.steps[s].dq * FPS).toFixed(2)} rad/s).`);
    P(`  Ranges: ${basic.limits[s].joints.map((j) => `q${j.joint} [${j.lo}, ${j.hi}] (margin ${j.margin})`).join('; ')}.`);
  }
  P();
  P(`Full mechanical/collision checks are in \`scripts/audit_struggle.mjs\` and \`scripts/audit_geometry.mjs\`.`);
  return L.join('\n') + '\n';
}

function main() {
  const t0 = Date.now();
  const programs = buildStrugglePrograms();
  const solved = solveAll(programs);
  const failures = SIDES.reduce((n, s) => n + solved[s].failures, 0);
  const traj = buildTrajectory(programs, solved);
  const basic = basicAnalysis(programs, solved, traj);
  writeFileSync(OUT_TRAJ, JSON.stringify(traj));
  mkdirSync(path.dirname(OUT_REPORT), { recursive: true });
  writeFileSync(OUT_REPORT, writeReport(programs, solved, traj, basic));
  console.log(`[struggle] solved ${STRUGGLE_FRAME_COUNT * 2} frame targets in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
  console.log(`[struggle] IK failures: ${failures}; L finish ${basic.finish.L}s, R finish ${basic.finish.R}s`);
  for (const s of SIDES) {
    const r = solved[s].res;
    console.log(`[struggle] ${s}: max step ${basic.steps[s].dq.toFixed(4)} rad/frame (q${basic.steps[s].joint} f${basic.steps[s].f}), min margin ${basic.limits[s].minMargin.m.toFixed(4)} (q${basic.limits[s].minMargin.joint} f${basic.limits[s].minMargin.f}), residual pos ${r.posErr.toExponential(2)} rot ${r.rotErr.toExponential(2)}`);
  }
  console.log(`[struggle] wrote ${path.relative(ROOT, OUT_TRAJ)} (${(JSON.stringify(traj).length / 1024).toFixed(0)} KB) and ${path.relative(ROOT, OUT_REPORT)}`);
  if (failures) process.exit(1);
}

main();
