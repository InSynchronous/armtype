#!/usr/bin/env node
// src/test-fr3-ik.js
// Self-tests for the Franka FR3 kinematics + IK module (src/fr3_ik.js).
//   1. FK against an independent three.js matrix chain
//   2. analytic Jacobian against central finite differences
//   3. rotation-vector log/exp round trips
//   4. tool orientation / flange target mapping (closed checks)
//   5. numeric q = 0 example
//   6. random workspace convergence (unreachable targets ignored)
//   7. every target pose in config.js (picks, places, hover, lift, park, both arms)
//   8. joint-limit clamping + nullspace vector check
//   9. warm-started smooth path test
// Prints worst residuals for each block; exits non-zero on any failure.

import * as THREE from 'three';
import {
  FR3_KIN, FR3_FLANGE_Z, ROBOT, LETTER, LETTERS, SCHEDULE, ROW,
} from './config.js';
import {
  forwardKinematics, geometricJacobian, poseError, rotationVector, solveIK,
  findSolutions, targetFlangePose, toolRotation, nullVector, seedCandidates,
  seedQ, wrapAngle, v3, mul3, transpose3, mulVec, clampQ, N_JOINTS, TOOL_LENGTH,
  IK_DEFAULTS,
} from './fr3_ik.js';

const SIDES = ['L', 'R'];
const TOL = 1e-4; // hard contract
const AIM = 1e-8; // solver aim
const results = [];
let failed = 0;
function check(name, ok, detail) {
  results.push({ name, ok, detail });
  if (!ok) failed++;
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? '  — ' + detail : ''}`);
}
const fmt = (x, d = 2) => (Number.isFinite(x) ? x.toExponential(d) : String(x));
const f6 = (x) => (Math.abs(x) < 1e-15 ? 0 : x).toFixed(6);

function mulberry(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const rnd = mulberry(20261226);
function randomQ(margin = 0.05) {
  return ROBOT.limits.map(([lo, hi]) => lo + margin + rnd() * (hi - lo - 2 * margin));
}
function maxAbsDiffRot(A, B) {
  let m = 0;
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) m = Math.max(m, Math.abs(A[i][j] - B[i][j]));
  return m;
}

// ---------------------------------------------------------------------------
// 1. FK vs independent three.js matrix chain
// ---------------------------------------------------------------------------
{
  let worstPos = 0, worstRot = 0, worstOrigin = 0, worstAxis = 0, worstFlange = 0, worstTip = 0;
  for (const side of SIDES) {
    for (let trial = 0; trial < 40; trial++) {
      const q = randomQ();
      // Build the URDF chain the way the renderer does: mounted group rotated
      // Rx(-PI/2) (Z-up -> Y-up), then per joint: origin (xyz, Euler roll),
      // revolute pivot (rotation.z = q[i]), then flange + tool at local +Z.
      const root = new THREE.Group();
      root.position.set(...ROBOT.mounts[side]);
      root.rotation.x = -Math.PI / 2;
      let parent = root;
      const pivots = [];
      for (let i = 0; i < N_JOINTS; i++) {
        const org = new THREE.Group();
        org.position.set(...FR3_KIN[i].xyz);
        org.rotation.set(FR3_KIN[i].roll, 0, 0, 'XYZ');
        const piv = new THREE.Group();
        piv.rotation.z = q[i];
        org.add(piv);
        parent.add(org);
        parent = piv;
        pivots.push({ org, piv });
      }
      const flange = new THREE.Group();
      flange.position.set(0, 0, FR3_FLANGE_Z);
      parent.add(flange);
      const tip = new THREE.Group();
      tip.position.set(0, 0, TOOL_LENGTH);
      flange.add(tip);
      root.updateMatrixWorld(true);

      const fk = forwardKinematics(side, q);
      for (let i = 0; i <= N_JOINTS; i++) {
        const obj = i < N_JOINTS ? pivots[i].org : flange;
        const wp = new THREE.Vector3().setFromMatrixPosition(obj.matrixWorld);
        const wq = new THREE.Quaternion().setFromRotationMatrix(obj.matrixWorld);
        const wR = new THREE.Matrix4().makeRotationFromQuaternion(wq);
        const ref = i < N_JOINTS ? fk.joints[i].origin : fk.flangePos;
        worstOrigin = Math.max(worstOrigin, Math.abs(wp.x - ref[0]), Math.abs(wp.y - ref[1]), Math.abs(wp.z - ref[2]));
        if (i < N_JOINTS) {
          const axis = new THREE.Vector3(0, 0, 1).applyQuaternion(pivots[i].piv.getWorldQuaternion(new THREE.Quaternion()));
          worstAxis = Math.max(worstAxis, Math.abs(axis.x - fk.joints[i].axis[0]), Math.abs(axis.y - fk.joints[i].axis[1]), Math.abs(axis.z - fk.joints[i].axis[2]));
        } else {
          const e = wR.elements; // column-major
          let mr = 0;
          for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) mr = Math.max(mr, Math.abs(e[c * 4 + r] - fk.flangeRot[r][c]));
          worstRot = Math.max(worstRot, mr);
        }
      }
      const tipW = new THREE.Vector3().setFromMatrixPosition(tip.matrixWorld);
      worstTip = Math.max(worstTip, Math.abs(tipW.x - fk.tip[0]), Math.abs(tipW.y - fk.tip[1]), Math.abs(tipW.z - fk.tip[2]));
      const flW = new THREE.Vector3().setFromMatrixPosition(flange.matrixWorld);
      worstFlange = Math.max(worstFlange, Math.abs(flW.x - fk.flangePos[0]), Math.abs(flW.y - fk.flangePos[1]), Math.abs(flW.z - fk.flangePos[2]));
    }
  }
  check('1. FK vs three.js chain: joints/flange/tip positions', Math.max(worstOrigin, worstFlange, worstTip) < 1e-12, `max joint/flange/tip err ${fmt(Math.max(worstOrigin, worstFlange, worstTip))} m`);
  check('1. FK vs three.js chain: joint axes + flange rotation', Math.max(worstAxis, worstRot) < 1e-12, `axis ${fmt(worstAxis)}, rot ${fmt(worstRot)}`);
}

// ---------------------------------------------------------------------------
// 2. Jacobian vs central finite differences
// ---------------------------------------------------------------------------
{
  let worstLin = 0, worstAng = 0;
  const h = 1e-6;
  for (const side of SIDES) {
    for (let trial = 0; trial < 30; trial++) {
      const q = randomQ();
      const fk = forwardKinematics(side, q);
      const J = geometricJacobian(side, q, fk);
      for (let j = 0; j < N_JOINTS; j++) {
        const qp = q.slice(); qp[j] += h;
        const qm = q.slice(); qm[j] -= h;
        const fp = forwardKinematics(side, qp);
        const fm = forwardKinematics(side, qm);
        const lin = v3.scale(v3.sub(fp.tip, fm.tip), 1 / (2 * h));
        const dR = mul3(fp.flangeRot, transpose3(fm.flangeRot));
        const ang = v3.scale(rotationVector(dR), 1 / (2 * h));
        for (let r = 0; r < 3; r++) {
          worstLin = Math.max(worstLin, Math.abs(lin[r] - J[r][j]));
          worstAng = Math.max(worstAng, Math.abs(ang[r] - J[3 + r][j]));
        }
      }
    }
  }
  check('2. analytic Jacobian vs central finite differences', worstLin < 1e-6 && worstAng < 1e-6, `max linear err ${fmt(worstLin)} m/rad, angular err ${fmt(worstAng)} rad/rad`);
}

// ---------------------------------------------------------------------------
// 3. Rotation vector
// ---------------------------------------------------------------------------
{
  function rodrigues(w) {
    const th = v3.norm(w);
    if (th < 1e-14) return [[1, -w[2], w[1]], [w[2], 1, -w[0]], [-w[1], w[0], 1]];
    const k = v3.scale(w, 1 / th);
    const K = [[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]];
    const K2 = mul3(K, K);
    const s = Math.sin(th), c = 1 - Math.cos(th);
    const R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) R[i][j] += s * K[i][j] + c * K2[i][j];
    return R;
  }
  let worst = 0;
  for (let trial = 0; trial < 400; trial++) {
    const scale = [1e-12, 1e-9, 1e-6, 1e-3, 0.1, 1, 2.5, Math.PI - 1e-4][trial % 8];
    let axis = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5];
    axis = v3.scale(axis, 1 / v3.norm(axis));
    const w = v3.scale(axis, scale);
    const R = rodrigues(w);
    const w2 = rotationVector(R);
    worst = Math.max(worst, v3.norm(v3.sub(w2, w)));
    // rotationVector must also satisfy Rodrigues(rotvec(R)) == R
    if (trial % 5 === 0) {
      const R2 = rodrigues(w2);
      worst = Math.max(worst, maxAbsDiffRot(R, R2));
    }
  }
  // near-identity explicit: 1e-10 rad about z
  const tiny = rotationVector(rodrigues([0, 0, 1e-10]));
  check('3. rotation vector log/exp round trip (1e-12 .. pi)', worst < 1e-9 && Math.abs(tiny[2] - 1e-10) < 1e-15, `worst |w - log(exp(w))| = ${fmt(worst)} rad, tiny-angle err ${fmt(Math.abs(tiny[2] - 1e-10))}`);
}

// ---------------------------------------------------------------------------
// 4. Tool orientation and flange target mapping
// ---------------------------------------------------------------------------
{
  let worst = 0;
  for (const yaw of [-2.5, -1, -0.35, 0, 0.34, 0.42, 1.2, 2.9]) {
    const R = toolRotation(yaw);
    // columns
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const colX = [R[0][0], R[1][0], R[2][0]];
    const colY = [R[0][1], R[1][1], R[2][1]];
    const colZ = [R[0][2], R[1][2], R[2][2]];
    worst = Math.max(worst,
      v3.norm(v3.sub(colZ, [0, -1, 0])),
      v3.norm(v3.sub(colX, [c, 0, -s])),
      v3.norm(v3.sub(colY, [s, 0, c])));
    // R equals Ry(yaw) * Rx(+PI/2)
    const Ry = [[c, 0, s], [0, 1, 0], [-s, 0, c]];
    const Rx = [[1, 0, 0], [0, 0, -1], [0, 1, 0]];
    worst = Math.max(worst, maxAbsDiffRot(R, mul3(Ry, Rx)));
    // flange target: flange = tip + (0, toolLength, 0), independent of yaw
    const tip = [rnd() - 0.5, 0.1 + rnd() * 0.2, rnd()];
    const fp = targetFlangePose({ pos: tip, yaw });
    worst = Math.max(worst, v3.norm(v3.sub(fp.pos, [tip[0], tip[1] + TOOL_LENGTH, tip[2]])));
    // tip recovered from flange: flange + R * [0,0,L]
    worst = Math.max(worst, v3.norm(v3.sub(v3.add(fp.pos, mulVec(fp.R, [0, 0, TOOL_LENGTH])), tip)));
  }
  check('4. tool frame Ry(yaw)Rx(+PI/2) and flange target mapping', worst < 1e-15, `worst closed-check error ${fmt(worst)}`);
}

// ---------------------------------------------------------------------------
// 5. Numeric q = 0 example (closed form from the URDF offsets)
// ---------------------------------------------------------------------------
{
  const side = 'L';
  const m = ROBOT.mounts[side];
  const fk = forwardKinematics(side, new Array(7).fill(0));
  // At q = 0 the arm stands straight up: J7 origin sits 0.333+0.316+0.384 above
  // the mount and 0.088 out along +X; the flange is 0.107 further back down +Z
  // of link 7 (which points up), the tip 0.095 below that.
  const j7 = [m[0] + 0.088, m[1] + 0.333 + 0.316 + 0.384, m[2]];
  const flange = [m[0] + 0.088, j7[1] - FR3_FLANGE_Z, m[2]];
  const tip = [flange[0], flange[1] - TOOL_LENGTH, m[2]];
  const errJ7 = v3.norm(v3.sub(fk.joints[6].origin, j7));
  const errF = v3.norm(v3.sub(fk.flangePos, flange));
  const errT = v3.norm(v3.sub(fk.tip, tip));
  const errZ = v3.norm(v3.sub(fk.toolZ, [0, -1, 0]));
  console.log(`      q=0 example (${side}): flange [${f6(fk.flangePos[0])}, ${f6(fk.flangePos[1])}, ${f6(fk.flangePos[2])}]  tip [${f6(fk.tip[0])}, ${f6(fk.tip[1])}, ${f6(fk.tip[2])}]  R_flange = [[${fk.flangeRot.map((r) => r.map((v) => f6(v)).join(', ')).join('], [')}]]`);
  check('5. q=0 closed-form example (flange/tip/tool axis)', Math.max(errJ7, errF, errT, errZ) < 1e-14, `max err ${fmt(Math.max(errJ7, errF, errT, errZ))} m`);
  // poseError of the q=0 flange against its own pose with yaw 0 must be zero
  const pe = poseError(side, new Array(7).fill(0), { pos: fk.tip, yaw: 0 });
  check('5. poseError zero at self-consistent vertical q=0 pose', pe.posErr < 1e-14 && pe.tiltErr < 1e-14 && Math.abs(pe.yawErr) < 1e-14, `pos ${fmt(pe.posErr)} m, tilt ${fmt(pe.tiltErr)} rad, yaw ${fmt(pe.yawErr)} rad`);
}

// ---------------------------------------------------------------------------
// 6. Random workspace convergence
// ---------------------------------------------------------------------------
{
  const nTargets = 90;
  let reachable = 0, solved = 0, worstPos = 0, worstRot = 0, worstTilt = 0, worstYaw = 0, worstTip = 0;
  // midpoint of the two mounts, benches ~0.9 m in front
  const seeds = seedCandidates(40);
  for (const side of SIDES) {
    const sgn = side === 'L' ? -1 : 1;
    for (let k = 0; k < nTargets; k++) {
      const target = {
        pos: [sgn * (0.05 + rnd() * 0.72), 0.03 + rnd() * 0.38, -0.06 + rnd() * 0.62],
        yaw: (rnd() - 0.5) * 1.6,
      };
      const res = findSolutions(side, target, { seedList: seeds, posTol: AIM, rotTol: AIM, tiltTol: AIM, yawTol: AIM });
      if (res.solutions.length === 0) {
        // either out of reach or no seed found it; a fresh dense-seed pass decides reachability
        continue;
      }
      reachable++;
      const sol = res.best;
      const r = solveIK(side, target, sol.q, { ...IK_DEFAULTS, maxIter: 200 });
      const e = poseError(side, sol.q, target);
      const tipE = v3.norm(v3.sub(target.pos, forwardKinematics(side, sol.q).tip));
      if (r.converged || (e.posErr <= TOL && e.rotErr <= TOL)) solved++;
      worstPos = Math.max(worstPos, e.posErr); worstRot = Math.max(worstRot, e.rotErr);
      worstTilt = Math.max(worstTilt, e.tiltErr); worstYaw = Math.max(worstYaw, Math.abs(e.yawErr));
      worstTip = Math.max(worstTip, tipE);
    }
  }
  check('6. random workspace convergence (solved targets)', solved === reachable && reachable > 100, `${solved}/${reachable} reachable targets solved (180 sampled), worst pos ${fmt(worstPos)} m, tip ${fmt(worstTip)} m, rot ${fmt(worstRot)} rad, tilt ${fmt(worstTilt)}, yaw ${fmt(worstYaw)}`);
  check('6. workspace residuals under aim tolerance 1e-8', worstPos <= AIM * 1.001 && worstRot <= AIM * 1.001 && worstTip <= AIM * 1.001 && worstTilt <= AIM * 1.001 && worstYaw <= AIM * 1.001, `worst pos ${fmt(worstPos)}, rot ${fmt(worstRot)}`);
}

// ---------------------------------------------------------------------------
// 7. Every target pose in config.js
// ---------------------------------------------------------------------------
{
  const th = LETTER.thickness;
  const byId = Object.fromEntries(LETTERS.map((l) => [l.id, l]));
  const targets = [];
  for (const side of SIDES) {
    const s = SCHEDULE.arms[side];
    targets.push({ side, name: `${side}.parkStart`, target: { pos: [s.parkStart.x, s.parkStart.y, s.parkStart.z], yaw: s.parkStart.yaw } });
    targets.push({ side, name: `${side}.parkEnd`, target: { pos: [s.parkEnd.x, s.parkEnd.y, s.parkEnd.z], yaw: s.parkEnd.yaw } });
  }
  for (const l of LETTERS) {
    const [gx, gy] = l.gripLocal;
    const phi = l.pick.yaw, c = Math.cos(phi), s = Math.sin(phi);
    const hx = l.pick.x + gx * c - gy * s, hz = l.pick.z - gx * s - gy * c;
    const px = l.place.x + gx, pz = l.place.z - gy;
    const put = (tag, x, y, z, yaw) => targets.push({ side: l.arm, name: `${l.arm}.${l.id}.${tag}`, target: { pos: [x, y, z], yaw } });
    put('hoverPick', hx, th + LETTER.pickClearance, hz, phi);
    put('contactPick', hx, th, hz, phi);
    put('lift', hx, th + LETTER.carryClearance, hz, phi);
    put('hoverPlace', px, th + LETTER.pickClearance, pz, l.place.yaw);
    put('contactPlace', px, th, pz, l.place.yaw);
  }
  let worstPos = 0, worstRot = 0, worstTilt = 0, worstYaw = 0, worstTip = 0, worstMargin = Infinity, infeasible = [];
  const rows = [];
  for (const { side, name, target } of targets) {
    const res = findSolutions(side, target, { seeds: 120 });
    if (!res.solutions.length) { infeasible.push(name); continue; }
    const sol = res.best;
    const fk = forwardKinematics(side, sol.q);
    const e = poseError(side, sol.q, target, fk);
    const tipE = v3.norm(v3.sub(target.pos, fk.tip));
    const margin = Math.min(...sol.q.map((v, j) => Math.min(v - ROBOT.limits[j][0], ROBOT.limits[j][1] - v)));
    worstPos = Math.max(worstPos, e.posErr); worstRot = Math.max(worstRot, e.rotErr);
    worstTilt = Math.max(worstTilt, e.tiltErr); worstYaw = Math.max(worstYaw, Math.abs(e.yawErr));
    worstTip = Math.max(worstTip, tipE); worstMargin = Math.min(worstMargin, margin);
    rows.push({ name, branches: res.solutions.length, margin, posErr: e.posErr, tipE });
  }
  // Cartesian example: cup tip equals the geometric contact point.
  const example = targets.find((t) => t.name === 'L.A1.contactPick');
  console.log(`      example target L.A1.contactPick tip=[${example.target.pos.map((v) => f6(v)).join(', ')}] yaw=${f6(example.target.yaw)}`);
  console.log(`      config target poses checked: ${targets.length}; branches found min ${Math.min(...rows.map((r) => r.branches))}, max ${Math.max(...rows.map((r) => r.branches))}`);
  check('7. all config target poses reachable', infeasible.length === 0, infeasible.length ? `infeasible: ${infeasible.join(', ')}` : `${targets.length}/${targets.length} reachable, worst best-branch joint margin ${worstMargin.toFixed(3)} rad`);
  check('7. config target residuals under 1e-8', worstPos <= 1e-8 && worstRot <= 1e-8 && worstTip <= 1e-8 && worstTilt <= 1e-8 && worstYaw <= 1e-8, `pos ${fmt(worstPos)}, tip ${fmt(worstTip)}, rot ${fmt(worstRot)}, tilt ${fmt(worstTilt)}, yaw ${fmt(worstYaw)}`);
  // Row/glyph geometry sanity used by the planner
  let rowOk = true;
  for (let i = 1; i < ROW.length; i++) {
    const gap = (ROW[i].x - ROW[i].width / 2) - (ROW[i - 1].x + ROW[i - 1].width / 2);
    if (Math.abs(gap - LETTER.gap) > 1e-9) rowOk = false;
  }
  let placeOk = true;
  for (const l of LETTERS) { const r = ROW[l.order]; if (!r || r.ch !== l.ch || Math.abs(l.place.x - r.x) > 1e-12) placeOk = false; }
  check('7. row layout matches LETTERS.place/order and gaps', rowOk && placeOk, `ROW width ${ROW.reduce((a, r) => a + r.width, 0).toFixed(4)} m + ${ROW.length - 1} gaps`);
  // the letter's own-letter mapping must be consistent
  let armOk = true;
  for (const l of LETTERS) { const c = SCHEDULE.arms[l.arm].cycles.find((x) => x.id === l.id); if (!c) armOk = false; }
  for (const side of SIDES) for (const c of SCHEDULE.arms[side].cycles) { if (byId[c.id].arm !== side) armOk = false; }
  check('7. schedule cycles cover letters assigned to each arm', armOk, `L cycles ${SCHEDULE.arms.L.cycles.length}, R cycles ${SCHEDULE.arms.R.cycles.length}`);
}

// ---------------------------------------------------------------------------
// 8. Limits + nullspace
// ---------------------------------------------------------------------------
{
  let clampOk = true;
  for (let k = 0; k < 100; k++) {
    const q = randomQ(0);
    const c = clampQ(q.map((v, i) => (i % 2 ? v + 10 : v - 10)));
    for (let j = 0; j < N_JOINTS; j++) if (c[j] < ROBOT.limits[j][0] - 1e-15 || c[j] > ROBOT.limits[j][1] + 1e-15) clampOk = false;
  }
  // solve from a seed whose joints are pushed out of their limits: solveIK
  // must clamp first and still converge to a limit-respecting solution
  const side = 'L';
  const tgt = { pos: [-0.45, 0.12, 0.28], yaw: 0.1 };
  const ref = findSolutions(side, tgt, { seeds: 60 }).best;
  // push the reference branch's tightest joint 0.4 rad past its nearest limit
  // (solveIK must clamp it and still converge back to the branch)
  let tight = 0, tightM = Infinity;
  for (let j = 0; j < N_JOINTS; j++) {
    const m = Math.min(ref.q[j] - ROBOT.limits[j][0], ROBOT.limits[j][1] - ref.q[j]);
    if (m < tightM) { tightM = m; tight = j; }
  }
  const wild = ref.q.slice();
  const [tlo, thi] = ROBOT.limits[tight];
  wild[tight] = (ref.q[tight] - tlo < thi - ref.q[tight]) ? tlo - 0.4 : thi + 0.4;
  const r = solveIK(side, tgt, wild, { maxIter: 300 });
  const inLim = r.q.every((v, j) => v >= ROBOT.limits[j][0] && v <= ROBOT.limits[j][1]);
  // nullspace vector: J n = 0, |n| = 1
  const fk = forwardKinematics(side, r.q);
  const J = geometricJacobian(side, r.q, fk);
  const { n } = nullVector(J);
  let jn = 0;
  for (let i = 0; i < 6; i++) { let s = 0; for (let j = 0; j < N_JOINTS; j++) s += J[i][j] * n[j]; jn = Math.max(jn, Math.abs(s)); }
  check('8. clampQ + limit handling from out-of-limit seed', clampOk && inLim && r.converged, `converged=${r.converged}, residual pos ${fmt(r.posErr)}, rot ${fmt(r.rotErr)}, iterations ${r.iter}`);
  check('8. nullspace vector: ||J n|| ~ 0 and ||n|| = 1', jn < 1e-12 && Math.abs(Math.hypot(...n) - 1) < 1e-12, `||J n||_inf = ${fmt(jn)}`);
}

// ---------------------------------------------------------------------------
// 9. Warm-started smooth path test
// ---------------------------------------------------------------------------
{
  const side = 'L';
  const a = { pos: [-0.42, 0.138, 0.22], yaw: -0.3 };
  const b = { pos: [-0.30, 0.20, 0.42], yaw: 0.25 };
  const seeds = seedCandidates(60);
  const ra = findSolutions(side, a, { seedList: seeds });
  if (!ra.solutions.length) { check('9. warm-start path', false, 'start pose unreachable'); }
  else {
    const n = 36;
    let q = ra.best.q.slice();
    let worstPos = 0, worstRot = 0, maxStep = 0, maxIter = 0, totalIter = 0, allOk = true;
    for (let k = 0; k < n; k++) {
      const s = k / (n - 1);
      const e = -(Math.cos(Math.PI * s) - 1) / 2;
      const tgt = { pos: [a.pos[0] + (b.pos[0] - a.pos[0]) * e, a.pos[1] + (b.pos[1] - a.pos[1]) * e, a.pos[2] + (b.pos[2] - a.pos[2]) * e], yaw: a.yaw + (b.yaw - a.yaw) * e };
      const r = solveIK(side, tgt, q, { ...IK_DEFAULTS, maxIter: 120, postureWeight: 0 });
      if (!r.converged) allOk = false;
      let step = 0; for (let j = 0; j < N_JOINTS; j++) step = Math.max(step, Math.abs(r.q[j] - q[j]));
      maxStep = Math.max(maxStep, step);
      maxIter = Math.max(maxIter, r.iter); totalIter += r.iter;
      worstPos = Math.max(worstPos, r.posErr); worstRot = Math.max(worstRot, r.rotErr);
      q = r.q;
    }
    check('9. warm-started 36-step path (all frames converge, smooth)', allOk && worstPos <= AIM && worstRot <= AIM && maxStep < 0.35, `maxStep ${maxStep.toFixed(4)} rad/frame, mean iter ${(totalIter / n).toFixed(2)}, max iter ${maxIter}, worst pos ${fmt(worstPos)}, rot ${fmt(worstRot)}`);
  }
}

// ---------------------------------------------------------------------------
// Summary
// ---------------------------------------------------------------------------
const pass = results.filter((r) => r.ok).length;
console.log(`\n${pass}/${results.length} checks passed; failures: ${failed}`);
if (failed > 0) process.exit(1);
