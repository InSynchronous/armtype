// src/fr3_ik.js
// Forward kinematics, geometric Jacobian, pose error and damped-least-squares
// (Levenberg-Marquardt) inverse kinematics for the 7-DOF Franka FR3 arms in
// config.js. Pure ESM, plain arrays, no DOM or three.js dependency.
//
// Kinematic convention (must match the renderer):
//   URDF chain (Z up): for i = 0..6
//     origin offset FR3_KIN[i].xyz, fixed roll Rx(FR3_KIN[i].roll), revolute Rz(q[i])
//   after joint 7 pivot: flange at local (0, 0, FR3_FLANGE_Z = 0.107)
//   tip = flange + R_flange * [0, 0, ROBOT.toolLength]
//   world: p_world = mount + R_base * p_urdf, R_world = R_base * R_urdf
//   with R_base = ROBOT.baseRot = Rx(-PI/2) (URDF X->X, Y->-Z, Z->Y).
//
// Tool frame for a vertical vacuum pick at letter heading `yaw`:
//   R_tool = Ry(yaw) * Rx(+PI/2)
//   local +Z -> world -Y (straight down), local +Y -> world +Z at yaw 0,
//   local +X -> world +X at yaw 0.
//
// Targets are { pos: [tipx, tipy, tipz], yaw } where pos is the cup contact
// point. The flange target is { pos: tip + [0, toolLength, 0], R: R_tool }.
//
// Conventions: joints q[0..6] in radians; rotations are row-major 3x3 nested
// arrays R[row][col]; vectors are [x, y, z] world metres (Y up).

import { FR3_KIN, FR3_FLANGE_Z, ROBOT } from './config.js';

export const N_JOINTS = 7;
export const TOOL_LENGTH = ROBOT.toolLength;
const HALF_PI = Math.PI / 2;
const TWO_PI = Math.PI * 2;

// ---------------------------------------------------------------------------
// Small vector / matrix helpers
// ---------------------------------------------------------------------------

export function wrapAngle(a) {
  let x = a % TWO_PI;
  if (x > Math.PI) x -= TWO_PI;
  else if (x <= -Math.PI) x += TWO_PI;
  return x;
}

export function clamp(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}

export const v3 = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ],
  norm: (a) => Math.hypot(a[0], a[1], a[2]),
  dist: (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]),
};

export function rotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
}
export function rotY(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
}
export function rotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
}

export function mul3(A, B) {
  const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    const a0 = A[i][0], a1 = A[i][1], a2 = A[i][2];
    for (let j = 0; j < 3; j++) {
      C[i][j] = a0 * B[0][j] + a1 * B[1][j] + a2 * B[2][j];
    }
  }
  return C;
}

export function transpose3(A) {
  return [
    [A[0][0], A[1][0], A[2][0]],
    [A[0][1], A[1][1], A[2][1]],
    [A[0][2], A[1][2], A[2][2]],
  ];
}

export function mulVec(R, v) {
  return [
    R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
    R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
    R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
  ];
}

export function mat4FromRT(R, p) {
  return [
    [R[0][0], R[0][1], R[0][2], p[0]],
    [R[1][0], R[1][1], R[1][2], p[1]],
    [R[2][0], R[2][1], R[2][2], p[2]],
    [0, 0, 0, 1],
  ];
}

// Rotation vector (axis * angle, world frame) of a rotation matrix.
// Shepperd quaternion extraction, accurate from 0 to PI.
export function rotationVector(R) {
  const m00 = R[0][0], m01 = R[0][1], m02 = R[0][2];
  const m10 = R[1][0], m11 = R[1][1], m12 = R[1][2];
  const m20 = R[2][0], m21 = R[2][1], m22 = R[2][2];
  const tr = m00 + m11 + m22;
  let w, x, y, z;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s;
    x = (m21 - m12) / s;
    y = (m02 - m20) / s;
    z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
  const vn = Math.hypot(x, y, z);
  if (vn < 1e-14) {
    // Near identity: rotvec = 2 * vec(q) * (1 + O(theta^2)).
    return [2 * x, 2 * y, 2 * z];
  }
  const angle = 2 * Math.atan2(vn, w);
  const k = angle / vn;
  return [x * k, y * k, z * k];
}

// ---------------------------------------------------------------------------
// Limits, seeds, targets
// ---------------------------------------------------------------------------

export function jointLimits() {
  return ROBOT.limits.map(([lo, hi]) => [lo, hi]);
}

export function clampQ(q) {
  const lim = ROBOT.limits;
  const out = new Array(N_JOINTS);
  for (let i = 0; i < N_JOINTS; i++) {
    const v = q[i];
    out[i] = Number.isFinite(v) ? clamp(v, lim[i][0], lim[i][1]) : lim[i][0];
  }
  return out;
}

// Tool (flange) frame for a straight-down cup with heading `yaw`:
// Ry(yaw) * Rx(+PI/2). Columns: X = (c, 0, -s), Y = (s, 0, c), Z = (0, -1, 0).
export function toolRotation(yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [
    [c, s, 0],
    [0, 0, -1],
    [-s, c, 0],
  ];
}

// Flange target for a cup-tip target { pos, yaw }.
// tip = flange + R_tool * [0, 0, toolLength], so flange = tip - R_tool * [0, 0, L].
export function targetFlangePose(target) {
  if (!target || !Array.isArray(target.pos) || target.pos.length !== 3 || !Number.isFinite(target.yaw)) {
    throw new Error('targetFlangePose: target must be { pos: [x, y, z], yaw } with finite numbers');
  }
  if (!target.pos.every(Number.isFinite)) throw new Error('targetFlangePose: target.pos has non-finite values');
  const R = toolRotation(target.yaw);
  const off = mulVec(R, [0, 0, TOOL_LENGTH]);
  return {
    pos: [target.pos[0] - off[0], target.pos[1] - off[1], target.pos[2] - off[2]],
    R,
  };
}

// Default neutral posture each arm is gently pulled toward in the nullspace
// and used as the first seed of seedCandidates(). It sits in the middle of the
// branch found by the planner: elbow held high and rolled up-forward, forearm
// pitched so the wrist stays clear of its pitch limits (FR3 joint 6 is limited
// to [0.4398, 4.6216], joint 4 to [-3.077, -0.1169]), base yawed slightly
// toward the bench. The chain is not left/right symmetric, so L and R differ.
export const POSTURE = {
  L: [-0.25, -0.60, -1.25, -2.45, -0.75, 2.15, -1.05],
  R: [-0.25, -0.60, -1.25, -2.45, -0.75, 2.15, -1.05],
};

export function seedQ(side) {
  if (!ROBOT.mounts[side]) throw new Error(`seedQ: unknown side "${side}"`);
  return POSTURE[side].slice();
}

// Comfort centre in the middle of each joint range, used for seeding.
function midQ() {
  return ROBOT.limits.map(([lo, hi]) => 0.5 * (lo + hi));
}

// ---------------------------------------------------------------------------
// Forward kinematics (world frame)
// ---------------------------------------------------------------------------

// Returns world-space data for q:
//   joints[i] = { origin, axis, R }: joint i pivot, unit rotation axis and the
//     world rotation of the frame after joint i's rotation (drives link i+1).
//   flangePos, flangeRot, flangeMat (4x4), tip (cup contact point),
//   toolZ (flange +Z axis, points straight down when vertical),
//   yaw = atan2(flangeRot[0][1], flangeRot[0][0]) (true heading when vertical).
export function forwardKinematics(side, q) {
  if (!ROBOT.mounts[side]) throw new Error(`forwardKinematics: unknown side "${side}"`);
  if (!q || q.length !== N_JOINTS) throw new Error('forwardKinematics: q must have 7 joint angles');
  let R = ROBOT.baseRot.map((row) => row.slice());
  let p = ROBOT.mounts[side].slice();
  const joints = [];
  for (let i = 0; i < N_JOINTS; i++) {
    const k = FR3_KIN[i];
    p = v3.add(p, mulVec(R, k.xyz));
    if (k.roll !== 0) R = mul3(R, rotX(k.roll));
    const axis = [R[0][2], R[1][2], R[2][2]];
    const origin = p.slice();
    R = mul3(R, rotZ(q[i]));
    joints.push({ origin, axis, R });
  }
  const flangePos = v3.add(p, mulVec(R, [0, 0, FR3_FLANGE_Z]));
  const flangeRot = R;
  const tip = v3.add(flangePos, mulVec(flangeRot, [0, 0, TOOL_LENGTH]));
  const toolZ = [flangeRot[0][2], flangeRot[1][2], flangeRot[2][2]];
  const yaw = wrapAngle(Math.atan2(flangeRot[0][1], flangeRot[0][0]));
  return {
    side,
    q: q.slice(),
    joints,
    flangePos,
    flangeRot,
    flangeMat: mat4FromRT(flangeRot, flangePos),
    tip,
    toolZ,
    yaw,
  };
}

// ---------------------------------------------------------------------------
// Geometric Jacobian (6x7, world frame)
// ---------------------------------------------------------------------------

// Rows 0..2: linear velocity of the cup tip (m/s per rad/s); rows 3..5: angular
// velocity of the flange in world coordinates. Column j = d(pose)/dq_j.
// Joint j rotates about world axis a_j through origin o_j, so
//   Jv_j = a_j x (tip - o_j),  Jw_j = a_j.
export function geometricJacobian(side, q, fk) {
  const f = fk || forwardKinematics(side, q);
  const J = Array.from({ length: 6 }, () => new Array(N_JOINTS).fill(0));
  for (let j = 0; j < N_JOINTS; j++) {
    const { origin, axis } = f.joints[j];
    const r = v3.sub(f.tip, origin);
    const v = v3.cross(axis, r);
    J[0][j] = v[0];
    J[1][j] = v[1];
    J[2][j] = v[2];
    J[3][j] = axis[0];
    J[4][j] = axis[1];
    J[5][j] = axis[2];
  }
  return J;
}

// ---------------------------------------------------------------------------
// Pose error
// ---------------------------------------------------------------------------

// Error between FK(q) and target { pos, yaw } (pos = cup tip target):
//   posErrVec : flange target - flange current (same as tip error), world metres
//   rotVec    : rotation vector of R_target * R_flange^T (world, radians)
//   tiltErr   : angle between flange +Z and world -Y (straight down)
//   yawErr    : wrapped target.yaw - measured yaw (radians)
export function poseError(side, q, target, fk) {
  const f = fk || forwardKinematics(side, q);
  const tp = targetFlangePose(target);
  const posErrVec = v3.sub(tp.pos, f.flangePos);
  const Rerr = mul3(tp.R, transpose3(f.flangeRot));
  const rotVec = rotationVector(Rerr);
  const posErr = v3.norm(posErrVec);
  const rotErr = v3.norm(rotVec);
  const a = f.toolZ;
  const tiltErr = Math.atan2(Math.hypot(a[0], a[2]), -a[1]);
  const yawMeasured = wrapAngle(Math.atan2(f.flangeRot[0][1], f.flangeRot[0][0]));
  const yawErr = wrapAngle(target.yaw - yawMeasured);
  return {
    posErrVec,
    rotVec,
    posErr,
    rotErr,
    tiltErr,
    yawErr,
    yawMeasured,
    flangeTarget: tp.pos,
    tip: f.tip,
    flange: f.flangePos,
    fk: f,
  };
}

// Tip target error measured at the cup point directly (independent check).
export function tipError(side, q, target, fk) {
  const f = fk || forwardKinematics(side, q);
  return v3.norm(v3.sub(target.pos, f.tip));
}

// ---------------------------------------------------------------------------
// Nullspace of the 6x7 geometric Jacobian (generalized cross product)
// ---------------------------------------------------------------------------

function detN(A, n) {
  const M = new Array(n);
  for (let i = 0; i < n; i++) {
    const row = new Array(n);
    for (let j = 0; j < n; j++) row[j] = A[i][j];
    M[i] = row;
  }
  let d = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    let best = Math.abs(M[c][c]);
    for (let r = c + 1; r < n; r++) {
      const v = Math.abs(M[r][c]);
      if (v > best) { best = v; p = r; }
    }
    if (best < 1e-300) return 0;
    if (p !== c) { const t = M[c]; M[c] = M[p]; M[p] = t; d = -d; }
    d *= M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      if (f === 0) continue;
      for (let k = c; k < n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return d;
}

// Unit nullspace vector of a full-rank 6x7 Jacobian: n_i = (-1)^i det(J without
// column i). norm is sqrt(det(J J^T)); it collapses at task-space singularities.
export function nullVector(J) {
  const n = new Array(N_JOINTS);
  for (let i = 0; i < N_JOINTS; i++) {
    const M = J.map((row) => {
      const r = new Array(6);
      let k = 0;
      for (let j = 0; j < N_JOINTS; j++) if (j !== i) r[k++] = row[j];
      return r;
    });
    n[i] = (i % 2 === 0 ? 1 : -1) * detN(M, 6);
  }
  const norm = Math.hypot(...n);
  if (!(norm > 0)) return { n: new Array(N_JOINTS).fill(0), norm: 0 };
  return { n: n.map((x) => x / norm), norm };
}

// ---------------------------------------------------------------------------
// Small dense linear solver (Gaussian elimination, partial pivoting)
// ---------------------------------------------------------------------------

function solveLinear(A, b) {
  const n = b.length;
  const M = new Array(n);
  for (let i = 0; i < n; i++) {
    const row = new Array(n + 1);
    for (let j = 0; j < n; j++) row[j] = A[i][j];
    row[n] = b[i];
    M[i] = row;
  }
  for (let col = 0; col < n; col++) {
    let piv = col;
    let best = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(M[r][col]);
      if (v > best) { best = v; piv = r; }
    }
    if (!(best > 1e-300)) return null;
    if (piv !== col) { const tmp = M[col]; M[col] = M[piv]; M[piv] = tmp; }
    const d = M[col][col];
    for (let r = col + 1; r < n; r++) {
      const f = M[r][col] / d;
      if (f === 0) continue;
      for (let c = col; c <= n; c++) M[r][c] -= f * M[col][c];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let c = r + 1; c < n; c++) s -= M[r][c] * x[c];
    x[r] = s / M[r][r];
  }
  return x;
}

// ---------------------------------------------------------------------------
// Levenberg-Marquardt IK with active-set limits and nullspace posture bias
// ---------------------------------------------------------------------------

export const IK_DEFAULTS = {
  posTol: 1e-8,     // m (hard contract 1e-4; aim ~1e-8)
  tiltTol: 1e-8,    // rad
  yawTol: 1e-8,     // rad
  rotTol: 1e-8,     // rad, norm of full rotation-vector error
  maxIter: 200,
  lambda: 1e-3,     // initial damping added to J^T J diagonal
  lambdaMin: 1e-11,
  lambdaMax: 1e8,
  lambdaUp: 5,
  lambdaDown: 0.3,
  maxStep: 0.35,    // rad, infinity-norm clamp per iteration
  maxInner: 30,     // damping retries per iteration
  postureWeight: 0.05, // gentle pull toward postureQ inside the nullspace
  postureGain: 1.0,
  postureQ: null,   // 7-vector; defaults to seedQ(side)
  nullGain: 0,      // explicit nullspace drift step toward postureQ after convergence
  maxDriftSteps: 2, // nullspace drift steps per solve
};

// Solve FK(side, q) == target { pos: [tipx, tipy, tipz], yaw }.
//   qInit : warm start (array of 7), clamped to limits. Defaults to seedQ(side).
//   opts  : overrides for IK_DEFAULTS.
// Returns { q, posErr, tiltErr, yawErr, rotErr, iter, converged, lambda, cost,
//           target, fk }.
//
// LM step: minimise
//   ||J_f dq_f - e||^2 + lambda ||dq_f||^2 + lambda w ||dq_f - k (qPost - q)||^2
// over the active-set-free joints f, which gives
//   (J_f^T J_f + lambda (1 + w) I) dq_f = J_f^T e + lambda w k (qPost_f - q_f).
// As lambda shrinks the posture term vanishes from the range space and only
// moves the arm along the 1-D self-motion manifold.
//
// Explicit redundancy resolution (nullGain > 0): once the task error is within
// tolerance, take a step dq = nullGain * n * n^T (qPost - q) along the unit
// nullspace vector n of J (clamped to the joint limits), then re-converge the
// task with LM. The returned q is always LM-converged for the task; the drift
// only changes where the arm sits on its self-motion manifold.
export function solveIK(side, target, qInit, opts = {}) {
  if (!ROBOT.mounts[side]) throw new Error(`solveIK: unknown side "${side}"`);
  const o = { ...IK_DEFAULTS, ...opts };
  const lim = ROBOT.limits;
  targetFlangePose(target); // validates target
  const qPost = o.postureQ ? clampQ(o.postureQ) : seedQ(side);
  const w = Math.max(0, o.postureWeight || 0);
  const k = o.postureGain ?? 1;
  const lamScale = 1 + w;
  const nullGain = o.nullGain || 0;

  let q = qInit ? clampQ(qInit) : seedQ(side);
  let fk = forwardKinematics(side, q);
  let err = poseError(side, q, target, fk);
  let cost = err.posErr * err.posErr + err.rotErr * err.rotErr;
  let lambda = o.lambda;
  let iter = 0;
  let innerTotal = 0;
  let driftSteps = 0;

  const convergedOf = (e) =>
    e.posErr <= o.posTol && e.tiltErr <= o.tiltTol && e.yawErr <= o.yawTol && e.rotErr <= o.rotTol;
  let converged = convergedOf(err);
  let best = converged ? { q: q.slice(), fk, err, cost } : { q: q.slice(), fk, err, cost };
  let haveConverged = converged;

  const e6 = new Array(6);
  const g = new Array(N_JOINTS).fill(0);
  const A = Array.from({ length: N_JOINTS }, () => new Array(N_JOINTS).fill(0));
  const b = new Array(N_JOINTS).fill(0);
  const free = [];
  const dq = new Array(N_JOINTS).fill(0);
  const qTry = new Array(N_JOINTS);

  while (iter < o.maxIter || (converged && nullGain > 0 && driftSteps < o.maxDriftSteps)) {
    if (converged) {
      if (haveConverged === false || cost <= best.cost) best = { q: q.slice(), fk, err, cost };
      haveConverged = true;
      if (!(nullGain > 0) || driftSteps >= o.maxDriftSteps) break;
      // Explicit nullspace drift toward qPost, then re-converge the task.
      const Jn = geometricJacobian(side, q, fk);
      const { n: nv, norm: nnorm } = nullVector(Jn);
      if (!(nnorm > 1e-12)) break;
      let dot = 0;
      for (let i = 0; i < N_JOINTS; i++) dot += nv[i] * (qPost[i] - q[i]);
      const dd = nullGain * dot;
      if (Math.abs(dd) < 1e-5) break;
      let moved = false;
      for (const sc of [1, 0.5, 0.25]) {
        const stepLen = dd * sc;
        if (Math.abs(stepLen) < 1e-5) break;
        let clipped = false;
        for (let i = 0; i < N_JOINTS; i++) {
          const v = q[i] + stepLen * nv[i];
          if (v < lim[i][0] || v > lim[i][1]) { clipped = true; break; }
          qTry[i] = v;
        }
        if (clipped) continue;
        const fkN = forwardKinematics(side, qTry);
        const errN = poseError(side, qTry, target, fkN);
        // accept the nudge only if the task error stays in the basin of the solver
        if (errN.posErr < 0.03 && errN.rotErr < 0.08) {
          q = qTry.slice();
          fk = fkN;
          err = errN;
          cost = errN.posErr * errN.posErr + errN.rotErr * errN.rotErr;
          converged = convergedOf(err);
          lambda = Math.max(lambda, 1e-5);
          driftSteps++;
          moved = true;
          break;
        }
      }
      if (!moved) break;
      continue;
    }
    if (iter >= o.maxIter) break;
    iter++;
    const J = geometricJacobian(side, q, fk);
    e6[0] = err.posErrVec[0]; e6[1] = err.posErrVec[1]; e6[2] = err.posErrVec[2];
    e6[3] = err.rotVec[0]; e6[4] = err.rotVec[1]; e6[5] = err.rotVec[2];

    // g = J^T e (uphill direction of the task objective).
    free.length = 0;
    for (let i = 0; i < N_JOINTS; i++) {
      let s = 0;
      for (let r = 0; r < 6; r++) s += J[r][i] * e6[r];
      g[i] = s;
      const atLo = q[i] <= lim[i][0] + 1e-12;
      const atHi = q[i] >= lim[i][1] - 1e-12;
      const outward = (atLo && s < 0) || (atHi && s > 0);
      if (!outward) free.push(i);
    }
    const nf = free.length;
    if (nf === 0) break;

    let accepted = false;
    for (let attempt = 0; attempt < o.maxInner; attempt++) {
      innerTotal++;
      for (let a = 0; a < nf; a++) {
        const i = free[a];
        let bi = g[i];
        if (w > 0) bi += lambda * w * k * (qPost[i] - q[i]);
        b[a] = bi;
        for (let c = a; c < nf; c++) {
          const j = free[c];
          let s = 0;
          for (let r = 0; r < 6; r++) s += J[r][i] * J[r][j];
          A[a][c] = s;
          A[c][a] = s;
        }
        A[a][a] += lambda * lamScale;
      }
      const sol = solveLinear(A.map((row, i) => row.slice(0, nf)), b.slice(0, nf));
      if (!sol || !sol.every(Number.isFinite)) {
        lambda = Math.min(lambda * o.lambdaUp, o.lambdaMax);
        if (lambda >= o.lambdaMax) break;
        continue;
      }
      for (let i = 0; i < N_JOINTS; i++) dq[i] = 0;
      for (let a = 0; a < nf; a++) dq[free[a]] = sol[a];

      // Per-iteration step clamp (infinity norm).
      let maxAbs = 0;
      for (let i = 0; i < N_JOINTS; i++) {
        const v = Math.abs(dq[i]);
        if (v > maxAbs) maxAbs = v;
      }
      if (maxAbs > o.maxStep) {
        const sc = o.maxStep / maxAbs;
        for (let i = 0; i < N_JOINTS; i++) dq[i] *= sc;
      }

      for (let i = 0; i < N_JOINTS; i++) qTry[i] = clamp(q[i] + dq[i], lim[i][0], lim[i][1]);
      const fkTry = forwardKinematics(side, qTry);
      const errTry = poseError(side, qTry, target, fkTry);
      const costTry = errTry.posErr * errTry.posErr + errTry.rotErr * errTry.rotErr;

      if (Number.isFinite(costTry) && costTry < cost) {
        q = qTry.slice();
        fk = fkTry;
        err = errTry;
        cost = costTry;
        lambda = Math.max(lambda * o.lambdaDown, o.lambdaMin);
        accepted = true;
        break;
      }
      lambda = Math.min(lambda * o.lambdaUp, o.lambdaMax);
      if (lambda >= o.lambdaMax) break;
    }
    if (!accepted) break;
    converged = convergedOf(err);
    if (converged) {
      if (!haveConverged || cost <= best.cost) best = { q: q.slice(), fk, err, cost };
      haveConverged = true;
    }
  }

  // Prefer the current iterate if it converged and is not worse than best;
  // otherwise fall back to the best converged iterate, or the lower-cost one.
  let use = converged && (!haveConverged || cost <= best.cost * (1 + 1e-12)) ? { q, fk, err, cost } : best;
  if (!haveConverged && cost < best.cost) use = { q, fk, err, cost };
  return {
    q: use.q.slice(),
    posErr: use.err.posErr,
    tiltErr: use.err.tiltErr,
    yawErr: use.err.yawErr,
    rotErr: use.err.rotErr,
    iter,
    innerTotal,
    driftSteps,
    converged: convergedOf(use.err),
    lambda,
    cost: use.cost,
    target: { pos: target.pos.slice(), yaw: target.yaw },
    fk: use.fk,
  };
}

// ---------------------------------------------------------------------------
// Multi-seed branch search
// ---------------------------------------------------------------------------

// Deterministic joint-space seed list: posture seed, mirrored posture, comfort
// centre, plus a fixed pseudo-random (mulberry32) scatter inside the limits.
// Joint 2 (elbow roll) is sampled mostly around 0 to avoid rolled-over elbows.
export function seedCandidates(count = 96) {
  const lim = ROBOT.limits;
  const mid = midQ();
  const out = [];
  out.push({ q: POSTURE.L.slice(), label: 'postureL' });
  out.push({ q: POSTURE.R.slice(), label: 'postureR' });
  out.push({
    q: [-0.5, -0.3, 0.2, -2.0, 0.0, 2.6, 0.6].map((v, i) => clamp(v, lim[i][0], lim[i][1])),
    label: 'comfortA',
  });
  out.push({
    q: [0.8, -0.3, -0.2, -2.0, 0.0, 2.6, -0.6].map((v, i) => clamp(v, lim[i][0], lim[i][1])),
    label: 'comfortB',
  });
  out.push({ q: mid, label: 'mid' });
  let a = 0x9e3779b9 >>> 0;
  const rnd = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  while (out.length < count) {
    const q = new Array(N_JOINTS);
    for (let i = 0; i < N_JOINTS; i++) {
      const [lo, hi] = lim[i];
      q[i] = lo + (0.04 + 0.92 * rnd()) * (hi - lo);
    }
    // bias the shoulder/elbow toward reaching forward-down rather than random flails
    q[1] = lim[1][0] + (0.15 + 0.7 * rnd()) * (lim[1][1] - lim[1][0]);
    out.push({ q, label: `rand${out.length}` });
  }
  return out;
}

// Score a converged solution (higher is better): joint-limit margin, elbow
// height and wrist neutrality, plus closeness to the posture seed.
export function scoreSolution(side, q, fk) {
  const lim = ROBOT.limits;
  const f = fk || forwardKinematics(side, q);
  const post = POSTURE[side];
  let minMargin = Infinity;
  let marginSum = 0;
  for (let i = 0; i < N_JOINTS; i++) {
    const m = Math.min(q[i] - lim[i][0], lim[i][1] - q[i]);
    if (m < minMargin) minMargin = m;
    marginSum += Math.min(m, 0.5) / 0.5;
  }
  const elbowY = f.joints[3].origin[1];
  const wristY = f.joints[5].origin[1];
  let postDist = 0;
  for (let i = 0; i < N_JOINTS; i++) postDist += (q[i] - post[i]) ** 2;
  return {
    score:
      2.0 * Math.min(minMargin, 0.6) +
      0.35 * (marginSum / N_JOINTS) +
      1.2 * Math.max(0, elbowY - 0.25) -
      0.25 * Math.max(0, wristY - elbowY) -
      0.12 * Math.sqrt(postDist),
    minMargin,
    elbowY,
    wristY,
    postDist: Math.sqrt(postDist),
  };
}

// Find robust initial solutions for a target by solving from many seeds.
// Returns { best, solutions } where solutions are converged, deduplicated
// (max |dq| > 0.2 rad) and sorted by descending score.
export function findSolutions(side, target, opts = {}) {
  const count = opts.seeds ?? 96;
  const seedList = opts.seedList || seedCandidates(count);
  const solveOpts = { ...opts, postureQ: opts.postureQ || POSTURE[side] };
  const sols = [];
  for (const s of seedList) {
    const r = solveIK(side, target, s.q, { ...solveOpts, postureWeight: 0 });
    if (!r.converged) continue;
    let dup = false;
    for (const e of sols) {
      let dmax = 0;
      for (let i = 0; i < N_JOINTS; i++) dmax = Math.max(dmax, Math.abs(e.q[i] - r.q[i]));
      if (dmax < 0.2) { dup = true; break; }
    }
    if (dup) continue;
    // polish with the gentle posture bias so the reported q is the final one
    const rp = solveIK(side, target, r.q, solveOpts);
    const use = rp.converged ? rp : r;
    const sc = scoreSolution(side, use.q, use.fk);
    sols.push({ q: use.q.slice(), seed: s.label, iter: r.iter + (rp.converged ? rp.iter : 0), ...sc, res: use });
  }
  sols.sort((a, b) => b.score - a.score);
  return { best: sols[0] || null, solutions: sols };
}

// Convenience: full pose from q.
export function poseFromQ(side, q) {
  const f = forwardKinematics(side, q);
  return { tip: f.tip, flangePos: f.flangePos, flangeRot: f.flangeRot, yaw: f.yaw, toolZ: f.toolZ };
}
