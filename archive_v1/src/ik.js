// src/ik.js
// Forward kinematics, geometric Jacobian and damped-least-squares (Levenberg-
// Marquardt) inverse kinematics for the two-arm robot defined in config.js.
// Pure ESM, no DOM or three.js dependency (plain arrays), importable in Node.
//
// Kinematic convention (must match the renderer):
//   mount M -> Ry(q0) -> shoulder offset (0, sy, sz)
//   shoulderPivot.rotation.x = -q1, upper arm along local +Z, length L1
//   elbowPivot.rotation.x    = -q2, forearm along local +Z, length L2
//   wristPivot.rotation.x    = -q3, tool group at wrist pivot
//   toolRot.rotation.z       = q4, end-effector at tool-local (0, 0, Lg)
//   wristRot = Ry(q0) * Rx(-(q1+q2+q3)); toolRot = wristRot * Rz(q4)
//   A vertical downward gripper has toolRot = Ry(yaw) * Rx(+PI/2), yaw = q0 - q4.
//
// Conventions used in this module:
//   - Joint vectors are plain arrays [q0, q1, q2, q3, q4] in radians.
//   - Rotation matrices are row-major 3x3 nested arrays: R[row][col].
//   - Vectors are plain arrays [x, y, z].
//   - Targets are { pos: [x, y, z], yaw } where pos is the EE / grasp point
//     and yaw is the letter yaw about +Y for a vertical downward gripper.

import { ARM } from './config.js';

const L1 = ARM.L1;
const L2 = ARM.L2;
const Lg = ARM.Lg;
const SY = ARM.shoulderOffset[1];
const SZ = ARM.shoulderOffset[2];
const HALF_PI = Math.PI / 2;

// ---------------------------------------------------------------------------
// Small vector / matrix helpers
// ---------------------------------------------------------------------------

export function wrapAngle(a) {
  const twoPi = Math.PI * 2;
  let x = a % twoPi;
  if (x > Math.PI) x -= twoPi;
  else if (x <= -Math.PI) x += twoPi;
  return x;
}

function clamp(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}

function rotY(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
}

function rotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
}

function rotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
}

function mul3(A, B) {
  const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    const ai0 = A[i][0], ai1 = A[i][1], ai2 = A[i][2];
    for (let j = 0; j < 3; j++) {
      C[i][j] = ai0 * B[0][j] + ai1 * B[1][j] + ai2 * B[2][j];
    }
  }
  return C;
}

function transpose3(A) {
  return [
    [A[0][0], A[1][0], A[2][0]],
    [A[0][1], A[1][1], A[2][1]],
    [A[0][2], A[1][2], A[2][2]],
  ];
}

function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function sub3(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function dot3(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function norm3(a) {
  return Math.hypot(a[0], a[1], a[2]);
}

// Rotation vector (axis * angle, world frame) of a rotation matrix.
// Uses Shepperd's quaternion extraction so it stays accurate from 0 to PI.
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
// Model description helpers
// ---------------------------------------------------------------------------

export function jointLimits(side) {
  if (side !== 'L' && side !== 'R') throw new Error(`jointLimits: unknown side "${side}"`);
  const l = ARM.limits;
  return [
    [l.q0[side][0], l.q0[side][1]],
    [l.q1[0], l.q1[1]],
    [l.q2[0], l.q2[1]],
    [l.q3[0], l.q3[1]],
    [l.q4[0], l.q4[1]],
  ];
}

export function seedQ(side) {
  if (side !== 'L' && side !== 'R') throw new Error(`seedQ: unknown side "${side}"`);
  const s = ARM.seed;
  const mir = side === 'L' ? 1 : -1; // right arm mirrors sign of q0 / q4
  return [mir * s.q0, s.q1, s.q2, s.q3, mir * s.q4];
}

export function clampQ(side, q) {
  const lim = jointLimits(side);
  const out = new Array(5);
  for (let i = 0; i < 5; i++) {
    const v = q[i];
    out[i] = Number.isFinite(v) ? clamp(v, lim[i][0], lim[i][1]) : lim[i][0];
  }
  return out;
}

// Target orientation of the tool frame for a vertical downward gripper with
// letter yaw `yaw` about +Y: Ry(yaw) * Rx(+PI/2). Columns: X=(c,0,-s), Y=(s,0,c),
// Z=(0,-1,0) (tool +Z points straight down).
export function toolTargetRotation(yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [
    [c, s, 0],
    [0, 0, -1],
    [-s, c, 0],
  ];
}

// ---------------------------------------------------------------------------
// Forward kinematics
// ---------------------------------------------------------------------------

// Returns world-space joint positions, rotations and derived axes for q.
//   shoulder, elbow, wrist, ee : [x, y, z] world coordinates
//   wristRot : Ry(q0) * Rx(-theta), theta = q1+q2+q3
//   toolRot  : wristRot * Rz(q4)
//   yaw      : wrapped q0 - q4 (letter yaw when the gripper is vertical)
export function forwardKinematics(side, q) {
  if (side !== 'L' && side !== 'R') throw new Error(`forwardKinematics: unknown side "${side}"`);
  const M = ARM.mounts[side];
  const q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3], q4 = q[4];

  const s0 = Math.sin(q0), c0 = Math.cos(q0);
  const s1 = Math.sin(q1), c1 = Math.cos(q1);
  const q12 = q1 + q2;
  const s12 = Math.sin(q12), c12 = Math.cos(q12);
  const theta = q12 + q3;
  const st = Math.sin(theta), ct = Math.cos(theta);

  // Local turret-frame (y, z) offsets from the mount; world = M + (z*s0, y, z*c0),
  // plus the fixed shoulder offset (0, SY, SZ) rotated by Ry(q0).
  const shoulder = [M[0] + SZ * s0, M[1] + SY, M[2] + SZ * c0];

  const eY = L1 * s1;
  const eZ = L1 * c1;
  const elbow = [shoulder[0] + eZ * s0, shoulder[1] + eY, shoulder[2] + eZ * c0];

  const wY = eY + L2 * s12;
  const wZ = eZ + L2 * c12;
  const wrist = [shoulder[0] + wZ * s0, shoulder[1] + wY, shoulder[2] + wZ * c0];

  const xY = wY + Lg * st;
  const xZ = wZ + Lg * ct;
  const ee = [shoulder[0] + xZ * s0, shoulder[1] + xY, shoulder[2] + xZ * c0];

  const wristRot = mul3(rotY(q0), rotX(-theta));
  const toolRot = mul3(wristRot, rotZ(q4));

  return {
    side,
    q: [q0, q1, q2, q3, q4],
    theta,
    shoulder,
    elbow,
    wrist,
    ee,
    wristRot,
    toolRot,
    yaw: wrapAngle(q0 - q4),
    // World pitch axis (shared by q1, q2, q3): -Ry(q0) * X = (-cos q0, 0, sin q0).
    pitchAxis: [-c0, 0, s0],
    // Tool +Z axis in world (gripper pointing direction).
    toolZ: [toolRot[0][2], toolRot[1][2], toolRot[2][2]],
  };
}

// ---------------------------------------------------------------------------
// Geometric Jacobian (6x5, world frame)
// ---------------------------------------------------------------------------

// Rows 0..2: linear velocity of EE (m/s per rad/s), rows 3..5: angular velocity
// of the tool frame in world coordinates. Column j = d(pose)/dq_j.
export function geometricJacobian(side, q, fk) {
  const f = fk || forwardKinematics(side, q);
  const M = ARM.mounts[side];
  const ee = f.ee;
  const J = [
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0],
  ];

  // q0: yaw about +Y through the mount.
  const v0 = cross([0, 1, 0], sub3(ee, M));
  J[0][0] = v0[0]; J[1][0] = v0[1]; J[2][0] = v0[2];
  J[3][0] = 0; J[4][0] = 1; J[5][0] = 0;

  // q1, q2, q3: pitch about the same world axis a = (-cos q0, 0, sin q0) through
  // shoulder, elbow and wrist pivot respectively (rotation.x = -qk).
  const a = f.pitchAxis;
  const origins = [f.shoulder, f.elbow, f.wrist];
  for (let k = 0; k < 3; k++) {
    const col = k + 1;
    const v = cross(a, sub3(ee, origins[k]));
    J[0][col] = v[0]; J[1][col] = v[1]; J[2][col] = v[2];
    J[3][col] = a[0]; J[4][col] = a[1]; J[5][col] = a[2];
  }

  // q4: roll about the tool axis through the wrist pivot. The EE lies on this
  // axis so the linear part is zero (kept general for numerical safety).
  const a4 = f.toolZ;
  const v4 = cross(a4, sub3(ee, f.wrist));
  J[0][4] = v4[0]; J[1][4] = v4[1]; J[2][4] = v4[2];
  J[3][4] = a4[0]; J[4][4] = a4[1]; J[5][4] = a4[2];

  return J;
}

// ---------------------------------------------------------------------------
// Pose error
// ---------------------------------------------------------------------------

// Error between current FK(q) and target { pos, yaw }:
//   posErrVec : target.pos - ee                      (world, metres)
//   rotVec    : rotation vector of R_target * R_tool^T (world, radians)
//   tiltErr   : angle between tool +Z and world -Y   (radians)
//   yawErr    : wrapped target.yaw - measured yaw     (radians)
//   posErr, rotErr : Euclidean norms of posErrVec / rotVec
export function poseError(side, q, target, fk) {
  const f = fk || forwardKinematics(side, q);
  const p = target.pos;
  const Rtar = toolTargetRotation(target.yaw);
  const posErrVec = [p[0] - f.ee[0], p[1] - f.ee[1], p[2] - f.ee[2]];
  const Rerr = mul3(Rtar, transpose3(f.toolRot));
  const rotVec = rotationVector(Rerr);
  const posErr = norm3(posErrVec);
  const rotErr = norm3(rotVec);
  const toolZ = f.toolZ;
  const tiltErr = Math.acos(clamp(-toolZ[1], -1, 1));
  const yawMeasured = Math.atan2(-f.toolRot[2][0], f.toolRot[0][0]);
  const yawErr = wrapAngle(target.yaw - yawMeasured);
  return {
    posErrVec,
    rotVec,
    posErr,
    rotErr,
    tiltErr,
    yawErr,
    yawMeasured,
    ee: f.ee,
    fk: f,
  };
}

// ---------------------------------------------------------------------------
// Small dense linear solver (Gaussian elimination with partial pivoting)
// ---------------------------------------------------------------------------

function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let piv = col;
    let best = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(M[r][col]);
      if (v > best) { best = v; piv = r; }
    }
    if (!(best > 1e-15)) return null;
    if (piv !== col) {
      const tmp = M[col]; M[col] = M[piv]; M[piv] = tmp;
    }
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
// Damped-least-squares IK (Levenberg-Marquardt with projected joint limits)
// ---------------------------------------------------------------------------

export const IK_DEFAULTS = {
  posTol: 1e-4,   // m
  tiltTol: 1e-4,  // rad
  yawTol: 1e-4,   // rad
  rotTol: 1e-4,   // rad, norm of full rotation-vector error
  maxIter: 120,
  lambda: 1e-3,     // initial damping (added to J^T J diagonal)
  lambdaMin: 1e-10,
  lambdaMax: 1e8,
  maxStep: 0.35,    // rad, infinity-norm clamp per iteration
  postureBias: 0,   // >= 0; small pull toward postureQ (seed by default)
  postureQ: null,   // optional 5-vector
};

// Solve for q such that FK(side, q) matches target { pos, yaw }.
//   qInit: warm start (array of 5); clamped to limits. Defaults to seedQ(side).
//   opts : overrides for IK_DEFAULTS.
// Returns { q, posErr, tiltErr, yawErr, rotErr, iter, converged, lambda,
//           cost, target, initial?:... }.
// The returned q always satisfies the joint limits (within floating point).
export function solveIK(side, target, qInit, opts = {}) {
  const o = { ...IK_DEFAULTS, ...opts };
  const lim = jointLimits(side);
  if (!target || !Array.isArray(target.pos) || target.pos.length !== 3 || !Number.isFinite(target.yaw)) {
    throw new Error('solveIK: target must be { pos: [x, y, z], yaw } with finite numbers');
  }
  if (!target.pos.every(Number.isFinite)) throw new Error('solveIK: target.pos has non-finite values');
  const posTol = o.posTol, tiltTol = o.tiltTol, yawTol = o.yawTol, rotTol = o.rotTol;
  const maxIter = o.maxIter;
  const maxStep = o.maxStep;
  const lambdaMin = o.lambdaMin, lambdaMax = o.lambdaMax;
  const postureW = o.postureBias || 0;
  const qPost = o.postureQ || seedQ(side);

  let q = qInit ? clampQ(side, qInit) : seedQ(side);
  let fk = forwardKinematics(side, q);
  let err = poseError(side, q, target, fk);
  let cost = norm3(err.posErrVec) ** 2 + norm3(err.rotVec) ** 2;
  let lambda = o.lambda;
  let iter = 0;
  const isConverged = (e) =>
    e.posErr <= posTol && e.tiltErr <= tiltTol && e.yawErr <= yawTol && e.rotErr <= rotTol;
  let converged = isConverged(err);
  const best = { q: q.slice(), err, cost };
  const e6 = new Array(6);

  while (!converged && iter < maxIter) {
    iter++;
    const J = geometricJacobian(side, q, fk);
    e6[0] = err.posErrVec[0]; e6[1] = err.posErrVec[1]; e6[2] = err.posErrVec[2];
    e6[3] = err.rotVec[0]; e6[4] = err.rotVec[1]; e6[5] = err.rotVec[2];

    // Gradient g = J^T e. Freeze joints that sit on a limit and push outward.
    const g = [0, 0, 0, 0, 0];
    for (let i = 0; i < 5; i++) {
      let s = 0;
      for (let r = 0; r < 6; r++) s += J[r][i] * e6[r];
      g[i] = s;
    }
    const free = [];
    for (let i = 0; i < 5; i++) {
      const atLo = q[i] <= lim[i][0] + 1e-12;
      const atHi = q[i] >= lim[i][1] - 1e-12;
      const outward = (atLo && g[i] < 0) || (atHi && g[i] > 0);
      if (!outward) free.push(i);
    }
    if (free.length === 0) break;

    const nf = free.length;
    let accepted = false;
    for (let attempt = 0; attempt < 24 && !accepted; attempt++) {
      // Build reduced normal equations: (Jf^T Jf + lambda I) dqf = Jf^T e.
      const A = Array.from({ length: nf }, () => new Array(nf).fill(0));
      const b = new Array(nf).fill(0);
      for (let a = 0; a < nf; a++) {
        const i = free[a];
        let bi = g[i];
        if (postureW > 0) bi += lambda * postureW * (qPost[i] - q[i]);
        b[a] = bi;
        for (let c = a; c < nf; c++) {
          const j = free[c];
          let s = 0;
          for (let r = 0; r < 6; r++) s += J[r][i] * J[r][j];
          A[a][c] = s;
          A[c][a] = s;
        }
        A[a][a] += lambda;
      }

      const dqFree = solveLinear(A, b);
      if (!dqFree || !dqFree.every(Number.isFinite)) {
        lambda = Math.min(lambda * 10, lambdaMax);
        continue;
      }

      const dq = [0, 0, 0, 0, 0];
      for (let a = 0; a < nf; a++) dq[free[a]] = dqFree[a];

      // Per-iteration step clamp (infinity norm).
      let maxAbs = 0;
      for (let i = 0; i < 5; i++) {
        const v = Math.abs(dq[i]);
        if (v > maxAbs) maxAbs = v;
      }
      if (maxAbs > maxStep) {
        const sc = maxStep / maxAbs;
        for (let i = 0; i < 5; i++) dq[i] *= sc;
      }

      const qTry = new Array(5);
      for (let i = 0; i < 5; i++) qTry[i] = clamp(q[i] + dq[i], lim[i][0], lim[i][1]);
      const fkTry = forwardKinematics(side, qTry);
      const errTry = poseError(side, qTry, target, fkTry);
      const costTry = norm3(errTry.posErrVec) ** 2 + norm3(errTry.rotVec) ** 2;

      if (Number.isFinite(costTry) && costTry < cost) {
        q = qTry; fk = fkTry; err = errTry; cost = costTry;
        lambda = Math.max(lambda * 0.3, lambdaMin);
        accepted = true;
        if (cost < best.cost) {
          best.q = q.slice();
          best.err = err;
          best.cost = cost;
        }
      } else {
        lambda = Math.min(lambda * 5, lambdaMax);
        if (lambda >= lambdaMax) break;
      }
    }
    if (!accepted) break;
    converged = isConverged(err);
  }

  // Report the best iterate found (always within limits).
  const finalQ = converged || best.cost >= cost ? q : best.q;
  const finalErr = finalQ === q ? err : best.err;
  return {
    q: finalQ.slice(),
    posErr: finalErr.posErr,
    tiltErr: finalErr.tiltErr,
    yawErr: finalErr.yawErr,
    rotErr: finalErr.rotErr,
    iter,
    converged,
    lambda,
    cost: finalQ === q ? cost : best.cost,
    target: { pos: target.pos.slice(), yaw: target.yaw },
  };
}

// Convenience: full EE pose (position + rotation + yaw) from joint vector.
export function eePoseFromQ(side, q) {
  const f = forwardKinematics(side, q);
  return { pos: f.ee, yaw: f.yaw, toolRot: f.toolRot, wristRot: f.wristRot };
}
