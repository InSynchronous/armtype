// src/test-ik.js
// Self-test for src/ik.js: FK convention (against a three.js matrix chain),
// geometric Jacobian (against central finite differences), an analytic
// feasibility oracle, a dense grid of feasible grasp targets for both arms,
// warm-start behaviour and joint-limit robustness. Exits non-zero on failure.
//
// Run: node src/test-ik.js

import * as THREE from 'three';
import { ARM, SCHEDULE } from './config.js';
import {
  forwardKinematics, geometricJacobian, solveIK, poseError, eePoseFromQ,
  toolTargetRotation, jointLimits, seedQ, wrapAngle, rotationVector,
  IK_DEFAULTS,
} from './ik.js';

const failures = [];
let checks = 0;
function check(cond, msg) {
  checks++;
  if (!cond) failures.push(msg);
}
function section(name) {
  console.log(`\n== ${name} ==`);
}
function fmt(x) {
  return Number.isFinite(x) ? x.toExponential(2) : String(x);
}

// Deterministic PRNG so failures are reproducible.
let rngState = 0x9e3779b9;
function rand() {
  rngState ^= rngState << 13; rngState >>>= 0;
  rngState ^= rngState >>> 17;
  rngState ^= rngState << 5; rngState >>>= 0;
  return rngState / 0x100000000;
}
function randQ(side, margin = 0.02) {
  return jointLimits(side).map(([lo, hi]) => lo + margin + (hi - lo - 2 * margin) * rand());
}

// Row-major 3x3 helpers for the test only.
const mul3 = (A, B) => A.map((row) => [0, 1, 2].map((c) => row[0] * B[0][c] + row[1] * B[1][c] + row[2] * B[2][c]));
const transpose3 = (A) => [0, 1, 2].map((c) => A.map((row) => row[c]));
const det3 = (R) =>
  R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
  R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
  R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
const norm3 = (v) => Math.hypot(v[0], v[1], v[2]);
const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dist3 = (a, b) => norm3(sub3(a, b));

// ---------------------------------------------------------------------------
// 1. FK convention vs a three.js Object3D-style matrix chain
// ---------------------------------------------------------------------------
section('FK vs three.js matrix chain (renderer convention)');
{
  let maxEe = 0, maxShoulder = 0, maxElbow = 0, maxWrist = 0, maxTool = 0, maxWristRot = 0;
  let maxOrtho = 0;
  const N = 400;
  for (const side of ['L', 'R']) {
    for (let k = 0; k < N; k++) {
      const q = randQ(side, 0);
      const fk = forwardKinematics(side, q);

      const M = new THREE.Matrix4().makeTranslation(...ARM.mounts[side]);
      const Ry = new THREE.Matrix4().makeRotationY(q[0]);
      const Ts = new THREE.Matrix4().makeTranslation(0, ARM.shoulderOffset[1], ARM.shoulderOffset[2]);
      const Rx1 = new THREE.Matrix4().makeRotationX(-q[1]);
      const TL1 = new THREE.Matrix4().makeTranslation(0, 0, ARM.L1);
      const Rx2 = new THREE.Matrix4().makeRotationX(-q[2]);
      const TL2 = new THREE.Matrix4().makeTranslation(0, 0, ARM.L2);
      const Rx3 = new THREE.Matrix4().makeRotationX(-q[3]);
      const Rz4 = new THREE.Matrix4().makeRotationZ(q[4]);
      const TLg = new THREE.Matrix4().makeTranslation(0, 0, ARM.Lg);

      const base = M.clone().multiply(Ry).multiply(Ts);
      const shoulderM = base.clone();
      const elbowM = base.clone().multiply(Rx1).multiply(TL1);
      const wristM = elbowM.clone().multiply(Rx2).multiply(TL2);
      const wristFrameM = wristM.clone().multiply(Rx3);
      const toolM = wristFrameM.clone().multiply(Rz4);
      const eeM = toolM.clone().multiply(TLg);

      const pos = (mat) => { const v = new THREE.Vector3().setFromMatrixPosition(mat); return [v.x, v.y, v.z]; };
      const rot = (mat) => { const e = mat.elements; return [0, 1, 2].map((r) => [e[r], e[4 + r], e[8 + r]]); };

      maxShoulder = Math.max(maxShoulder, dist3(pos(shoulderM), fk.shoulder));
      maxElbow = Math.max(maxElbow, dist3(pos(elbowM), fk.elbow));
      maxWrist = Math.max(maxWrist, dist3(pos(wristM), fk.wrist));
      maxEe = Math.max(maxEe, dist3(pos(eeM), fk.ee));
      const tr = rot(toolM);
      const twr = rot(wristFrameM);
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
        maxTool = Math.max(maxTool, Math.abs(tr[r][c] - fk.toolRot[r][c]));
        maxWristRot = Math.max(maxWristRot, Math.abs(twr[r][c] - fk.wristRot[r][c]));
      }
      // Orthonormality / handedness of toolRot.
      const RtR = mul3(transpose3(fk.toolRot), fk.toolRot);
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
        maxOrtho = Math.max(maxOrtho, Math.abs(RtR[r][c] - (r === c ? 1 : 0)));
      }
      maxOrtho = Math.max(maxOrtho, Math.abs(det3(fk.toolRot) - 1));
    }
  }
  console.log(`samples=${2 * N} max|dEE|=${fmt(maxEe)} max|dShoulder|=${fmt(maxShoulder)} max|dElbow|=${fmt(maxElbow)} max|dWrist|=${fmt(maxWrist)}`);
  console.log(`max|dToolRot|=${fmt(maxTool)} max|dWristRot|=${fmt(maxWristRot)} max orthonormality err=${fmt(maxOrtho)}`);
  check(maxEe < 1e-12, `FK EE mismatch vs three.js chain: ${maxEe}`);
  check(maxShoulder < 1e-12 && maxElbow < 1e-12 && maxWrist < 1e-12, 'FK joint position mismatch vs three.js chain');
  check(maxTool < 1e-12 && maxWristRot < 1e-12, 'FK rotation mismatch vs three.js chain');
  check(maxOrtho < 1e-12, `toolRot not orthonormal: ${maxOrtho}`);
}

// Downward-gripper orientation identity: theta = -PI/2, yaw = q0 - q4.
{
  let maxRot = 0, maxTilt = 0, maxYaw = 0;
  const Rtar0 = toolTargetRotation(0.123);
  // Target rotation sanity: +Z is straight down, +X = (cos, 0, -sin).
  check(Math.abs(Rtar0[2][0] + Math.sin(0.123)) < 1e-15 && Math.abs(Rtar0[0][0] - Math.cos(0.123)) < 1e-15, 'toolTargetRotation X axis');
  check(Math.abs(Rtar0[0][1] - Math.sin(0.123)) < 1e-15 && Math.abs(Rtar0[1][1]) < 1e-15 && Math.abs(Rtar0[2][1] - Math.cos(0.123)) < 1e-15, 'toolTargetRotation Y axis');
  check(Math.abs(Rtar0[1][2] + 1) < 1e-15, 'toolTargetRotation Z axis not down');
  check(Math.abs(det3(Rtar0) - 1) < 1e-15, 'toolTargetRotation determinant');
  for (const side of ['L', 'R']) {
    for (let k = 0; k < 200; k++) {
      const lim = jointLimits(side);
      const q0 = lim[0][0] + (lim[0][1] - lim[0][0]) * rand();
      const q1 = lim[1][0] + (lim[1][1] - lim[1][0]) * rand();
      const q2 = lim[2][0] + (lim[2][1] - lim[2][0]) * rand();
      const q3 = -Math.PI / 2 - q1 - q2;
      const q4 = lim[4][0] + (lim[4][1] - lim[4][0]) * rand();
      const q = [q0, q1, q2, q3, q4];
      const fk = forwardKinematics(side, q);
      const yaw = wrapAngle(fk.yaw);
      const Rtar = toolTargetRotation(yaw);
      let dr = 0;
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) dr = Math.max(dr, Math.abs(Rtar[r][c] - fk.toolRot[r][c]));
      maxRot = Math.max(maxRot, dr);
      const err = poseError(side, q, { pos: fk.ee, yaw });
      maxTilt = Math.max(maxTilt, err.tiltErr);
      maxYaw = Math.max(maxYaw, err.yawErr);
    }
  }
  console.log(`vertical gripper: max|R_tool - Ry(q0-q4)Rx(pi/2)|=${fmt(maxRot)} maxTilt=${fmt(maxTilt)} maxYaw=${fmt(maxYaw)}`);
  check(maxRot < 1e-12, 'vertical gripper rotation identity');
  check(maxTilt < 1e-12 && maxYaw < 1e-12, 'vertical gripper pose error');
  // Opposite check: a non-vertical pose must report a non-zero tilt.
  const fkUp = forwardKinematics('L', [0, 0.5, -1.5, 0.5, 0]);
  check(poseError('L', [0, 0.5, -1.5, 0.5, 0], { pos: fkUp.ee, yaw: 0 }).tiltErr > 0.1, 'tiltErr failed to detect non-vertical tool');
  // eePoseFromQ wrapper.
  const ep = eePoseFromQ('R', seedQ('R'));
  check(Array.isArray(ep.pos) && Number.isFinite(ep.yaw) && ep.toolRot.length === 3, 'eePoseFromQ shape');
}

// Rotation-vector (matrix log) round trip, including small and near-PI angles.
{
  let maxErr = 0;
  const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.3, -0.7, 0.648074069840786]];
  const angles = [0, 1e-12, 1e-8, 1e-4, 0.05, 0.5, 1.5, 2.5, 3.1, Math.PI - 1e-5, Math.PI];
  for (const a of axes) {
    const n = Math.hypot(...a);
    const k = a.map((v) => v / n);
    for (const th of angles) {
      const c = Math.cos(th), s = Math.sin(th), C = 1 - c;
      const K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]];
      const R = [0, 1, 2].map((i) => [0, 1, 2].map((j) => (i === j ? c : 0) + C * k[i] * k[j] + s * K[i][j]));
      const rv = rotationVector(R);
      const want = k.map((v) => v * th);
      const ePlus = Math.hypot(rv[0] - want[0], rv[1] - want[1], rv[2] - want[2]);
      const eMinus = Math.hypot(rv[0] + want[0], rv[1] + want[1], rv[2] + want[2]);
      maxErr = Math.max(maxErr, Math.min(ePlus, eMinus));
    }
  }
  console.log(`rotationVector round trip (|v| up to PI): max abs err=${fmt(maxErr)} rad`);
  check(maxErr < 1e-7, `rotationVector round trip error: ${maxErr}`);
}

// Seed mirror symmetry.
{
  const L = seedQ('L'), R = seedQ('R');
  check(Math.abs(L[0] + R[0]) < 1e-15 && Math.abs(L[4] + R[4]) < 1e-15, 'seed q0/q4 mirror');
  check(L[1] === R[1] && L[2] === R[2] && L[3] === R[3], 'seed q1..q3 identical');
  const sL = forwardKinematics('L', L), sR = forwardKinematics('R', R);
  check(Math.abs(sL.ee[0] + sR.ee[0]) < 1e-12 && Math.abs(sL.ee[1] - sR.ee[1]) < 1e-12 && Math.abs(sL.ee[2] - sR.ee[2]) < 1e-12, 'seed EE mirror symmetry');
}

// ---------------------------------------------------------------------------
// 2. Analytic feasibility oracle for vertical targets (test-only)
// ---------------------------------------------------------------------------
// Closed-form inverse for a vertical downward gripper. Returns a
// limit-respecting q when one exists (for forward-facing table targets).
function oracleIK(side, target) {
  const M = ARM.mounts[side];
  const { L1, L2, Lg } = ARM;
  const sy = ARM.shoulderOffset[1], sz = ARM.shoulderOffset[2];
  const [px, py, pz] = target.pos;
  const dx = px - M[0], dz = pz - M[2];
  const rho = Math.hypot(dx, dz);
  if (!(rho > 1e-9)) return null;
  const q0 = Math.atan2(dx, dz);
  const zw = rho - sz;
  const yw = py + Lg - M[1] - sy;
  const d2 = yw * yw + zw * zw;
  const c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c2 < -1 - 1e-12 || c2 > 1 + 1e-12) return null;
  const cc = Math.min(1, Math.max(-1, c2));
  const q2 = -Math.acos(cc); // elbow-bent branch; limits force q2 < 0
  const q1raw = Math.atan2(yw, zw) - Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
  const lim = jointLimits(side);
  const q4base = wrapAngle(q0 - target.yaw);
  for (const k1 of [-1, 0, 1]) {
    const q1 = q1raw + k1 * 2 * Math.PI;
    const q3 = -Math.PI / 2 - q1 - q2;
    for (const k4 of [-1, 0, 1]) {
      const q = [q0, q1, q2, q3, q4base + k4 * 2 * Math.PI];
      let ok = true;
      for (let i = 0; i < 5; i++) if (q[i] < lim[i][0] - 1e-9 || q[i] > lim[i][1] + 1e-9) ok = false;
      if (ok) return q;
    }
  }
  return null;
}

// ---------------------------------------------------------------------------
// 3. Geometric Jacobian vs central finite differences
// ---------------------------------------------------------------------------
section('Jacobian vs central finite differences');
{
  let maxLin = 0, maxAng = 0;
  const eps = 1e-6;
  const N = 300;
  for (const side of ['L', 'R']) {
    for (let k = 0; k < N; k++) {
      const q = randQ(side, 0.03);
      const J = geometricJacobian(side, q);
      for (let j = 0; j < 5; j++) {
        const qp = q.slice(), qm = q.slice();
        qp[j] += eps; qm[j] -= eps;
        const fp = forwardKinematics(side, qp);
        const fm = forwardKinematics(side, qm);
        for (let r = 0; r < 3; r++) {
          const num = (fp.ee[r] - fm.ee[r]) / (2 * eps);
          maxLin = Math.max(maxLin, Math.abs(num - J[r][j]));
        }
        // World-frame angular velocity: log(R(q+eps) * R(q-eps)^T) / (2 eps).
        const rv = rotationVector(mul3(fp.toolRot, transpose3(fm.toolRot)));
        for (let r = 0; r < 3; r++) {
          const num = rv[r] / (2 * eps);
          maxAng = Math.max(maxAng, Math.abs(num - J[3 + r][j]));
        }
      }
    }
  }
  console.log(`samples=${2 * N} max|Jv - FD|=${fmt(maxLin)} max|Jw - FD|=${fmt(maxAng)}`);
  check(maxLin < 1e-6, `Jacobian linear part mismatch: ${maxLin}`);
  check(maxAng < 1e-6, `Jacobian angular part mismatch: ${maxAng}`);
  // Pure roll column: EE lies on the roll axis so linear part is zero.
  const fk = forwardKinematics('L', seedQ('L'));
  const J0 = geometricJacobian('L', seedQ('L'), fk);
  const lin4 = Math.hypot(J0[0][4], J0[1][4], J0[2][4]);
  check(lin4 < 1e-12, `roll column moves EE: ${lin4}`);
}

// ---------------------------------------------------------------------------
// 4. Grid of feasible grasp targets, both arms, several heights and yaws
// ---------------------------------------------------------------------------
section('IK grid over reachable workspace');
{
  const xs = []; for (let ix = 0; ix <= 20; ix++) xs.push(-1.0 + ix * 0.1);
  const zs = []; for (let iz = 0; iz <= 10; iz++) zs.push(0.02 + iz * 0.08);
  const ys = [0.045, 0.155, 0.275, 0.40];
  const yaws = [-0.3, 0.0, 0.3];
  const tol = { pos: 1e-4, tilt: 1e-4, yaw: 1e-4 };

  let feasible = 0, infeasible = 0, oracleChecked = 0;
  let oracleWorst = 0;
  let convDefault = 0, convTight = 0;
  let failDefault = 0, failTight = 0;
  let worstDefault = { pos: 0, tilt: 0, yaw: 0, rot: 0 };
  let worstTight = { pos: 0, tilt: 0, yaw: 0, rot: 0 };
  let maxIterDefault = 0, maxIterTight = 0, sumIterDefault = 0, sumIterTight = 0;
  let limitViolations = 0, fkMismatches = 0, nanCount = 0;
  let minLimitMargin = Infinity;
  const defaultFails = [];
  const tightFails = [];
  const tightOpts = { posTol: 1e-9, tiltTol: 1e-9, yawTol: 1e-9, rotTol: 1e-9, maxIter: 150 };
  const t0 = performance.now();

  for (const side of ['L', 'R']) {
    const lim = jointLimits(side);
    const seed = seedQ(side);
    for (const x of xs) for (const z of zs) for (const y of ys) for (const yaw of yaws) {
      const target = { pos: [x, y, z], yaw };
      const oq = oracleIK(side, target);
      if (!oq) { infeasible++; continue; }
      feasible++;
      // The oracle itself must satisfy the forward kinematics.
      if (oracleChecked < 400) {
        oracleChecked++;
        const fkO = forwardKinematics(side, oq);
        oracleWorst = Math.max(oracleWorst, dist3(fkO.ee, target.pos), poseError(side, oq, target, fkO).rotErr);
      }

      const r = solveIK(side, target, seed);
      const rq = r.q;
      if (!rq.every(Number.isFinite) || !Number.isFinite(r.posErr) || !Number.isFinite(r.tiltErr) || !Number.isFinite(r.yawErr)) { nanCount++; continue; }
      for (let i = 0; i < 5; i++) {
        if (rq[i] < lim[i][0] - 1e-12 || rq[i] > lim[i][1] + 1e-12) limitViolations++;
        minLimitMargin = Math.min(minLimitMargin, rq[i] - lim[i][0], lim[i][1] - rq[i]);
      }
      const fk = forwardKinematics(side, rq);
      const pe = poseError(side, rq, target, fk);
      if (dist3(fk.ee, target.pos) > tol.pos) fkMismatches++;
      if (Math.abs(pe.posErr - r.posErr) > 1e-12 || Math.abs(pe.tiltErr - r.tiltErr) > 1e-12 || Math.abs(pe.yawErr - r.yawErr) > 1e-12) fkMismatches++;
      if (Math.abs(wrapAngle(pe.yawMeasured - fk.yaw)) > 1e-9) fkMismatches++;

      if (r.converged) convDefault++; else { failDefault++; if (defaultFails.length < 8) defaultFails.push({ side, target, iter: r.iter, posErr: r.posErr, tiltErr: r.tiltErr, yawErr: r.yawErr }); }
      maxIterDefault = Math.max(maxIterDefault, r.iter); sumIterDefault += r.iter;
      worstDefault.pos = Math.max(worstDefault.pos, r.posErr);
      worstDefault.tilt = Math.max(worstDefault.tilt, r.tiltErr);
      worstDefault.yaw = Math.max(worstDefault.yaw, r.yawErr);
      worstDefault.rot = Math.max(worstDefault.rot, r.rotErr);

      const rt = solveIK(side, target, seed, tightOpts);
      if (rt.converged) convTight++; else { failTight++; if (tightFails.length < 8) tightFails.push({ side, target, iter: rt.iter, posErr: rt.posErr, tiltErr: rt.tiltErr, yawErr: rt.yawErr }); }
      maxIterTight = Math.max(maxIterTight, rt.iter); sumIterTight += rt.iter;
      worstTight.pos = Math.max(worstTight.pos, rt.posErr);
      worstTight.tilt = Math.max(worstTight.tilt, rt.tiltErr);
      worstTight.yaw = Math.max(worstTight.yaw, rt.yawErr);
      worstTight.rot = Math.max(worstTight.rot, rt.rotErr);
    }
  }
  const ms = performance.now() - t0;
  console.log(`grid targets: ${feasible + infeasible} total, ${feasible} feasible, ${infeasible} infeasible (skipped)`);
  console.log(`oracle self-check (${oracleChecked} sampled): max FK mismatch=${fmt(oracleWorst)}`);
  console.log(`default tol 1e-4: converged=${convDefault}/${feasible} fails=${failDefault} meanIter=${(sumIterDefault / feasible).toFixed(2)} maxIter=${maxIterDefault}`);
  console.log(`  max posErr=${fmt(worstDefault.pos)} tiltErr=${fmt(worstDefault.tilt)} yawErr=${fmt(worstDefault.yaw)} rotErr=${fmt(worstDefault.rot)}`);
  console.log(`tight tol 1e-9:   converged=${convTight}/${feasible} fails=${failTight} meanIter=${(sumIterTight / feasible).toFixed(2)} maxIter=${maxIterTight}`);
  console.log(`  max posErr=${fmt(worstTight.pos)} tiltErr=${fmt(worstTight.tilt)} yawErr=${fmt(worstTight.yaw)} rotErr=${fmt(worstTight.rot)}`);
  console.log(`min joint-limit margin among solutions=${fmt(minLimitMargin)} limitViolations=${limitViolations} fkMismatches=${fkMismatches} nan=${nanCount} (${ms.toFixed(0)} ms)`);
  if (defaultFails.length) console.log('sample default failures:', JSON.stringify(defaultFails));
  if (tightFails.length) console.log('sample tight failures:', JSON.stringify(tightFails));

  check(oracleWorst < 1e-9, `analytic oracle inconsistent: ${oracleWorst}`);
  check(feasible > 2500, `too few feasible grid targets: ${feasible}`);
  check(failDefault === 0, `default-tolerance grid failures: ${failDefault}`);
  check(failTight === 0, `tight-tolerance grid failures: ${failTight}`);
  check(worstDefault.pos <= tol.pos && worstDefault.tilt <= tol.tilt && worstDefault.yaw <= tol.yaw, 'default grid residual exceeds 1e-4');
  check(worstTight.pos < 1e-8 && worstTight.tilt < 1e-8 && worstTight.yaw < 1e-8 && worstTight.rot < 1e-8, 'tight grid residual exceeds 1e-8');
  check(limitViolations === 0, `joint limit violations: ${limitViolations}`);
  check(fkMismatches === 0, `FK / reported error mismatches: ${fkMismatches}`);
  check(nanCount === 0, `non-finite solutions: ${nanCount}`);
}

// Named poses from config (picks, places, parks) for both arms.
section('Config poses (picks, places, parks)');
{
  const { LETTERS, SCHEDULE } = await import('./config.js');
  let worst = 0;
  let allOk = true;
  const rows = [];
  for (const side of ['L', 'R']) {
    const arm = SCHEDULE.arms[side];
    const seed = seedQ(side);
    for (const [name, pose] of [['parkStart', arm.parkStart], ['parkEnd', arm.parkEnd]]) {
      const r = solveIK(side, { pos: [pose.x, pose.y, pose.z], yaw: pose.yaw }, seed, { posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8 });
      worst = Math.max(worst, r.posErr, r.tiltErr, r.yawErr);
      if (!r.converged) allOk = false;
      rows.push(`${side} ${name.padEnd(9)} conv=${r.converged} iter=${r.iter} q=[${r.q.map((v) => v.toFixed(3)).join(', ')}]`);
    }
  }
  for (const l of LETTERS) {
    for (const kind of ['pick', 'place']) {
      const p = l[kind];
      const target = { pos: [p.x, l.graspY, p.z], yaw: kind === 'pick' ? p.yaw : 0 };
      const r = solveIK(l.arm, target, seedQ(l.arm), { posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8 });
      worst = Math.max(worst, r.posErr, r.tiltErr, r.yawErr);
      if (!r.converged) allOk = false;
      rows.push(`${l.arm} ${l.id}.${kind.padEnd(5)} conv=${r.converged} iter=${r.iter} q=[${r.q.map((v) => v.toFixed(3)).join(', ')}]`);
    }
  }
  for (const row of rows) console.log(row);
  console.log(`worst residual over ${rows.length} config poses=${fmt(worst)}`);
  check(allOk, 'a config pick/place/park pose failed IK');
  check(worst < 1e-7, `config pose residual too high: ${worst}`);
}

// ---------------------------------------------------------------------------
// 5. Warm-start continuity along a smooth Cartesian path
// ---------------------------------------------------------------------------
section('Warm-start along a smooth path');
{
  // Sweep an EE target from left pick to left place while raising y in an arc.
  const start = { pos: [-0.61, 0.155, 0.095], yaw: -0.16 };
  const end = { pos: [-0.82, 0.275, 0.36], yaw: 0.0 };
  const steps = 90;
  let qPrev = seedQ('L');
  let warmOk = 0, warmIter = 0, warmIterMax = 0, warmWorst = 0;
  let coldIter = 0;
  let maxDq = 0;
  const lim = jointLimits('L');
  const opts = { posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8 };
  for (let k = 0; k <= steps; k++) {
    const s = k / steps;
    const e = s * s * (3 - 2 * s);
    const target = {
      pos: [start.pos[0] + (end.pos[0] - start.pos[0]) * e, start.pos[1] + (end.pos[1] - start.pos[1]) * e + 0.2 * Math.sin(Math.PI * e), start.pos[2] + (end.pos[2] - start.pos[2]) * e],
      yaw: start.yaw + (end.yaw - start.yaw) * e,
    };
    const rw = solveIK('L', target, qPrev, opts);
    const rc = solveIK('L', target, seedQ('L'), opts);
    if (k > 0) for (let i = 0; i < 5; i++) maxDq = Math.max(maxDq, Math.abs(rw.q[i] - qPrev[i]));
    if (rw.converged) warmOk++;
    warmIter += rw.iter; warmIterMax = Math.max(warmIterMax, rw.iter);
    warmWorst = Math.max(warmWorst, rw.posErr, rw.tiltErr, rw.yawErr);
    for (let i = 0; i < 5; i++) check(rw.q[i] >= lim[i][0] - 1e-12 && rw.q[i] <= lim[i][1] + 1e-12, 'warm-start path left joint limits');
    qPrev = rw.q;
    coldIter += rc.iter;
  }
  console.log(`frames=${steps + 1} warm converged=${warmOk}/${steps + 1} meanIter warm=${(warmIter / (steps + 1)).toFixed(2)} cold=${(coldIter / (steps + 1)).toFixed(2)} maxIter=${warmIterMax}`);
  console.log(`max residual=${fmt(warmWorst)} max per-step |dq|=${fmt(maxDq)} rad`);
  check(warmOk === steps + 1, 'warm-start path failed to converge');
  check(warmWorst < 1e-8, `warm-start residual too high: ${warmWorst}`);
  check(maxDq < 0.2, `warm-start path jumped: ${maxDq}`);
}

// ---------------------------------------------------------------------------
// 6. Joint-limit robustness: infeasible targets must fail cleanly within limits
// ---------------------------------------------------------------------------
section('Joint-limit and infeasible-target robustness');
{
  const limL = jointLimits('L');
  let maxMarginViolation = 0;
  let bad = 0;
  const TOL = IK_DEFAULTS.posTol;
  const infeasible = [
    // far out of reach
    { side: 'L', target: { pos: [-2.2, 0.2, 0.2], yaw: 0 } },
    { side: 'R', target: { pos: [2.2, 0.2, 0.2], yaw: 0 } },
    // below the table / behind the wall side
    { side: 'L', target: { pos: [-0.4, -0.3, 0.2], yaw: 0 } },
    { side: 'R', target: { pos: [0.4, -0.3, 0.2], yaw: 0 } },
    // unreachable yaw for each side: L needs q0 - q4 = +2.8 (q0 <= 0.80, q4 >= -1.85)
    { side: 'L', target: { pos: [-0.5, 0.155, 0.2], yaw: 2.8 } },
    // R needs q0 - q4 = -2.8 (q0 >= -0.80, q4 <= 1.85)
    { side: 'R', target: { pos: [0.5, 0.155, 0.2], yaw: -2.8 } },
    // too close to the shoulder column (would need |q2| > 2.55)
    { side: 'L', target: { pos: [-0.3, 0.75, -0.38], yaw: 0 } },
    { side: 'R', target: { pos: [0.3, 0.75, -0.38], yaw: 0 } },
  ];
  for (const { side, target } of infeasible) {
    let r;
    try {
      r = solveIK(side, target, seedQ(side));
    } catch (e) {
      bad++;
      console.log(`threw on ${side} ${JSON.stringify(target)}: ${e.message}`);
      continue;
    }
    const lim = jointLimits(side);
    const finite = r.q.every(Number.isFinite);
    let worstOut = 0;
    for (let i = 0; i < 5; i++) worstOut = Math.max(worstOut, lim[i][0] - r.q[i], r.q[i] - lim[i][1]);
    maxMarginViolation = Math.max(maxMarginViolation, worstOut);
    const residualOk = r.posErr > TOL || r.tiltErr > TOL || r.yawErr > TOL;
    console.log(`${side} target=${JSON.stringify(target)} converged=${r.converged} iter=${r.iter} finite=${finite} posErr=${fmt(r.posErr)} tiltErr=${fmt(r.tiltErr)} yawErr=${fmt(r.yawErr)} worstLimitOut=${fmt(worstOut)}`);
    if (r.converged) bad++;
    if (!finite) bad++;
    if (worstOut > 1e-12) bad++;
    if (r.converged && !residualOk) bad++;
  }
  check(bad === 0, `infeasible-target handling problems: ${bad}`);
  check(maxMarginViolation <= 1e-12, `limit clamp exceeded: ${maxMarginViolation}`);

  // qInit outside limits must be clamped, not trusted.
  const rClamp = solveIK('L', { pos: [-0.61, 0.155, 0.095], yaw: -0.16 }, [-9, 9, -9, 9, -9], { maxIter: 200, posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8 });
  let out = 0;
  for (let i = 0; i < 5; i++) out = Math.max(out, limL[i][0] - rClamp.q[i], rClamp.q[i] - limL[i][1]);
  console.log(`out-of-limits qInit -> converged=${rClamp.converged} iter=${rClamp.iter} limitOut=${fmt(out)}`);
  check(rClamp.converged && out <= 1e-12, 'out-of-limits qInit not clamped/recovered');

  // Optional posture bias must not prevent exact convergence.
  {
    const target = { pos: [-0.61, 0.155, 0.095], yaw: -0.16 };
    const rp = solveIK('L', target, seedQ('L'), { postureBias: 0.05, posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8, maxIter: 150 });
    const rp0 = solveIK('L', target, seedQ('L'), { posTol: 1e-8, tiltTol: 1e-8, yawTol: 1e-8, rotTol: 1e-8, maxIter: 150 });
    console.log(`postureBias=0.05 -> converged=${rp.converged} iter=${rp.iter} posErr=${fmt(rp.posErr)} (without bias iter=${rp0.iter})`);
    check(rp.converged && rp.posErr <= 1e-8 && rp.tiltErr <= 1e-8 && rp.yawErr <= 1e-8, 'postureBias harmed convergence');
  }

  // Malformed targets throw a clear error.
  let threw = false;
  try { solveIK('L', { pos: [0, NaN, 0], yaw: 0 }, seedQ('L')); } catch { threw = true; }
  check(threw, 'non-finite target did not throw');
  threw = false;
  try { solveIK('X', { pos: [0, 0.2, 0.2], yaw: 0 }, seedQ('L')); } catch { threw = true; }
  check(threw, 'unknown side did not throw');
}

// ---------------------------------------------------------------------------
// Summary
// ---------------------------------------------------------------------------
console.log(`\n${checks} checks, ${failures.length} failures`);
if (failures.length) {
  for (const f of failures.slice(0, 20)) console.log('FAIL:', f);
  process.exit(1);
}
console.log('test-ik: all checks passed');
