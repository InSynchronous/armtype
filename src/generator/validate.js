// Fast planner-side collision/kinematics validation for generated trajectories.
// Independent audits (scripts/audit_geometry.mjs) still run on the reference
// cuts; this module keeps every generated job inside the same physical bounds.
import {
  LETTER, LETTERS as BASE_LETTERS, ROBOT, SCHEDULE, FPS,
} from '../config.js';

const SIDES = ['L', 'R'];
const TH = LETTER.thickness;
const radii = ROBOT.linkRadii;
const CUP_R = LETTER.cupDiameter / 2;

const cl = (x) => Math.min(1, Math.max(0, x));
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const wrap = (a) => { let x = a % (2 * Math.PI); if (x > Math.PI) x -= 2 * Math.PI; else if (x <= -Math.PI) x += 2 * Math.PI; return x; };

function segDist(p1, q1, p2, q2) {
  const d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
  let s, t;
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
function makeBox(def, pos, yaw) {
  return { c: pos.slice(), yaw, cs: Math.cos(yaw), sn: Math.sin(yaw), hx: def.width / 2, hy: TH / 2, hz: def.depth / 2 };
}
function pointBox(p, box) {
  const dx = p[0] - box.c[0], dy = p[1] - box.c[1], dz = p[2] - box.c[2];
  const lx = box.cs * dx - box.sn * dz, lz = box.sn * dx + box.cs * dz;
  const ex = Math.max(0, Math.abs(lx) - box.hx), ey = Math.max(0, Math.abs(dy) - box.hy), ez = Math.max(0, Math.abs(lz) - box.hz);
  return Math.hypot(ex, ey, ez);
}
function segBoxClearance(a, b, box, radiusFn, cutoff = 0.14) {
  const mid = mul(add(a, b), 0.5), halfLen = 0.5 * Math.hypot(...sub(b, a));
  const rMax = Math.max(radiusFn(0), radiusFn(0.5), radiusFn(1));
  if (pointBox(mid, box) - halfLen - rMax > cutoff) return cutoff;
  const f = (s) => pointBox([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s], box) - radiusFn(s);
  const NS = 36; let bestS = 0, bestV = Infinity;
  for (let i = 0; i <= NS; i++) { const s = i / NS, v = f(s); if (v < bestV) { bestV = v; bestS = s; } }
  let lo = Math.max(0, bestS - 1 / NS), hi = Math.min(1, bestS + 1 / NS);
  const gr = (Math.sqrt(5) - 1) / 2;
  let x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo), f1 = f(x1), f2 = f(x2);
  for (let it = 0; it < 28; it++) {
    if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = f(x1); }
    else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = f(x2); }
  }
  return Math.min(bestV, f((lo + hi) / 2));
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
  if (vg > 0) return { gap: rel.overlap ? vg : Math.hypot(vg, rel.gap), overlap: false };
  return rel.overlap ? { gap: -1, overlap: true } : { gap: rel.gap, overlap: false };
}

export function validateTrajectory(traj, { minHoldFrames = 20 } = {}) {
  const errors = [];
  const err = (m) => { if (errors.length < 24) errors.push(m); };
  const defs = traj.letterDefs;
  const byId = Object.fromEntries(defs.map((d) => [d.id, d]));
  const N = traj.frames.length;
  const links = {};
  for (const side of SIDES) for (const c of traj.cycles[side]) {
    links[c.letterId] = { side, attachFrame: c.attachFrame, releaseFrame: c.releaseFrame, cycle: c };
  }
  const inWindow = (side, letterId, f) => (traj.contactWindows[side] || []).some((w) => w.letterId === letterId && f >= w.startFrame && f <= w.endFrame);

  const stats = {
    minMargin: Infinity, maxPos: 0, maxRot: 0, maxStep: 0, minInterCenter: Infinity, minInterSurface: Infinity,
    minOther: Infinity, minHeldLinks: Infinity, minHeldOther: Infinity, minContact: Infinity,
    minLetterGap: Infinity, overlaps: 0, minLinkY: Infinity, minToolY: Infinity, minTipY: Infinity, maxSwitchJump: 0,
  };
  const prevQ = { L: null, R: null }, prevLetter = {};
  let heldStateErr = 0;

  for (let f = 0; f < N; f++) {
    const fr = traj.frames[f];
    const arms = {}, letters = {};
    for (const side of SIDES) {
      const a = fr.arms[side];
      if (!a || !Array.isArray(a.q) || a.q.length !== 7) { err(`frame ${f} ${side}: missing q`); continue; }
      const fk = a.fk;
      // limits
      for (let j = 0; j < 7; j++) {
        const m = Math.min(a.q[j] - ROBOT.limits[j][0], ROBOT.limits[j][1] - a.q[j]);
        if (m < 0) err(`f${f} ${side} q${j + 1} limit`);
        if (m < stats.minMargin) stats.minMargin = m;
      }
      const res = a.res || { posErr: 0, rotErr: 0 };
      stats.maxPos = Math.max(stats.maxPos, res.posErr); stats.maxRot = Math.max(stats.maxRot, res.rotErr);
      if (res.posErr > 1e-5 || res.rotErr > 1e-5) err(`f${f} ${side}: IK residual ${res.posErr.toExponential(1)}/${res.rotErr.toExponential(1)}`);
      if (fk.toolZ[1] > -0.999) err(`f${f} ${side}: tool tilted (${fk.toolZ[1].toFixed(4)})`);
      const tip = fk.tip;
      if (tip[1] < TH - 1e-6) err(`f${f} ${side}: tip below tile top ${tip[1].toFixed(5)}`);
      stats.minTipY = Math.min(stats.minTipY, tip[1]);
      const caps = [fk.joints[1].origin, fk.joints[3].origin, fk.joints[4].origin, fk.joints[6].origin, fk.flangePos, tip];
      for (let i = 0; i < 4; i++) {
        const lo = Math.min(caps[i][1], caps[i + 1][1]) - radii[i];
        stats.minLinkY = Math.min(stats.minLinkY, lo);
        if (lo < 0.005) err(`f${f} ${side}: link${i} bench clearance ${lo.toFixed(4)}`);
      }
      let toolLo = Math.min(caps[4][1], caps[5][1]);
      for (let i = 0; i <= 32; i++) {
        const u = i / 32, y = caps[4][1] + (caps[5][1] - caps[4][1]) * u;
        toolLo = Math.min(toolLo, y - radii[4] * (1 - u) * (1 - u));
      }
      stats.minToolY = Math.min(stats.minToolY, toolLo);
      if (toolLo < 0.005) err(`f${f} ${side}: tool bench clearance ${toolLo.toFixed(4)}`);
      if (prevQ[side]) {
        for (let j = 0; j < 7; j++) {
          const d = Math.abs(a.q[j] - prevQ[side][j]);
          if (d > stats.maxStep) stats.maxStep = d;
        }
      }
      // holds / switches
      if (a.vacuum < -1e-9 || a.vacuum > 1 + 1e-9) err(`f${f} ${side}: vacuum out of range`);
      prevQ[side] = a.q.slice();
      arms[side] = { q: a.q, fk, tip, yawCmd: fk.yaw, caps, vacuum: a.vacuum };
    }
    if (!arms.L || !arms.R) continue;
    // inter-arm capsule clearance
    for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) {
      const d = segDist(arms.L.caps[i], arms.L.caps[i + 1], arms.R.caps[j], arms.R.caps[j + 1]);
      if (d < stats.minInterCenter) stats.minInterCenter = d;
      const g = d - radii[i] - radii[j];
      if (g < stats.minInterSurface) stats.minInterSurface = g;
    }
    // letters
    for (const def of defs) {
      const st = fr.letters[def.id];
      const link = links[def.id];
      if (!st || !link) { err(`f${f}: missing letter ${def.id}`); continue; }
      const expectHeld = f >= link.attachFrame && f < link.releaseFrame;
      if (st.held !== expectHeld) { heldStateErr++; err(`f${f} ${def.id}: held=${st.held} expected ${expectHeld}`); }
      const A = arms[link.side];
      if (st.held) {
        const [gx, gy] = def.gripLocal; const phi = A.yawCmd; const c = Math.cos(phi), s = Math.sin(phi);
        const exp = [A.tip[0] - (gx * c - gy * s), A.tip[1] - TH / 2, A.tip[2] - (-gx * s - gy * c)];
        const e = Math.hypot(st.pos[0] - exp[0], st.pos[1] - exp[1], st.pos[2] - exp[2]);
        if (e > 3e-5) err(`f${f} ${def.id}: held offset ${e.toExponential(1)}`);
        if (Math.abs(wrap(st.yaw - phi)) > 3e-5) err(`f${f} ${def.id}: held yaw mismatch`);
      } else {
        const rest = f < link.attachFrame ? [def.pick.x, TH / 2, def.pick.z, def.pick.yaw] : [def.place.x, TH / 2, def.place.z, def.place.yaw];
        const e = Math.hypot(st.pos[0] - rest[0], st.pos[1] - rest[1], st.pos[2] - rest[2]) + Math.abs(wrap(st.yaw - rest[3]));
        if (e > 3e-5) err(`f${f} ${def.id}: resting pose error ${e.toExponential(1)}`);
      }
      if (st.pos[1] - TH / 2 < -1e-6) err(`f${f} ${def.id}: below bench`);
      if (f > 0) {
        const pv = prevLetter[def.id];
        if (pv && pv.held !== st.held) {
          const jump = Math.hypot(st.pos[0] - pv.pos[0], st.pos[1] - pv.pos[1], st.pos[2] - pv.pos[2]);
          stats.maxSwitchJump = Math.max(stats.maxSwitchJump, jump);
          if (jump > 2e-3) err(`f${f} ${def.id}: ${jump.toExponential(2)} jump at held switch`);
        }
      }
      prevLetter[def.id] = { pos: st.pos.slice(), held: st.held };
      letters[def.id] = { pos: st.pos, yaw: st.yaw, held: st.held, box: makeBox(def, st.pos, st.yaw) };
    }
    // letter pairs
    for (let a = 0; a < defs.length; a++) for (let b = a + 1; b < defs.length; b++) {
      const da = defs[a], db = defs[b];
      const A = letters[da.id]?.box, B = letters[db.id]?.box;
      if (!A || !B) continue;
      const rel = flatGap(A, B);
      if (rel.overlap || rel.gap <= 0) { stats.overlaps++; err(`f${f}: letters ${da.id}/${db.id} overlap`); }
      if (rel.gap < stats.minLetterGap) stats.minLetterGap = rel.gap;
    }
    // arm/tool vs letters
    for (const side of SIDES) {
      const A = arms[side];
      for (const def of defs) {
        const st = letters[def.id]; if (!st) continue;
        const box = st.box;
        const ownHeld = st.held && def.side === side;
        const contactWin = !st.held && inWindow(side, def.id, f);
        for (let seg = 0; seg < 5; seg++) {
          const tool = seg === 4;
          if (tool && ownHeld) continue;
          let radiusFn;
          if (tool && contactWin) radiusFn = (u) => radii[4] * (1 - u) * (1 - u);
          else if (tool) radiusFn = () => CUP_R;
          else radiusFn = () => radii[seg];
          const c = segBoxClearance(A.caps[seg], A.caps[seg + 1], box, radiusFn, 0.14);
          if (ownHeld) {
            if (!tool) { stats.minHeldLinks = Math.min(stats.minHeldLinks, c); if (c < -1.5e-3) err(`f${f} ${side}: link${seg} hits own held ${def.id} (${c.toFixed(4)})`); }
          } else if (tool && contactWin) {
            stats.minContact = Math.min(stats.minContact, c);
            if (c < -3e-3) err(`f${f} ${side}: tool penetrates own contact ${def.id} (${c.toFixed(4)})`);
          } else {
            if (c < stats.minOther) stats.minOther = c;
            if (c < -1.5e-3) err(`f${f} ${side}: capsule${seg} hits ${def.id} (${c.toFixed(4)})`);
          }
        }
      }
    }
    // held letter vs other arm
    for (const def of defs) {
      const st = letters[def.id]; if (!st || !st.held) continue;
      const other = def.side === 'L' ? 'R' : 'L';
      const A = arms[other];
      for (let seg = 0; seg < 5; seg++) {
        const radiusFn = seg === 4 ? () => CUP_R : () => radii[seg];
        const c = segBoxClearance(A.caps[seg], A.caps[seg + 1], st.box, radiusFn, 0.14);
        if (c < stats.minHeldOther) stats.minHeldOther = c;
        if (c < -1.5e-3) err(`f${f} ${other}: capsule${seg} hits held ${def.id} (${c.toFixed(4)})`);
      }
    }
  }

  if (stats.maxStep > 0.47) err(`max joint step ${stats.maxStep.toFixed(3)} > 0.47 rad/frame`);
  if (stats.minInterCenter < 0.13) err(`inter-arm centreline ${stats.minInterCenter.toFixed(3)} < 0.13 m`);
  if (stats.minInterSurface < 0.018) err(`inter-arm surface gap ${stats.minInterSurface.toFixed(3)} < 0.018 m`);
  if (stats.minMargin < 0.015) err(`min joint limit margin ${stats.minMargin.toFixed(3)} < 0.015 rad`);
  if (stats.overlaps) err(`${stats.overlaps} letter overlaps`);
  // final state, park hold
  const last = traj.frames[N - 1];
  for (const def of defs) {
    const st = last.letters[def.id];
    if (!st) { err(`final frame missing ${def.id}`); continue; }
    if (st.held) err(`final ${def.id} still held`);
    if (Math.hypot(st.pos[0] - def.place.x, st.pos[2] - def.place.z) > 1e-4 || Math.abs(wrap(st.yaw)) > 1e-4) err(`final ${def.id} off row`);
  }
  for (const side of SIDES) {
    const qEnd = last.arms[side].q;
    let stableFrom = N - 1;
    for (let f = N - 1; f >= 0; f--) {
      const q = traj.frames[f].arms[side].q;
      let same = true; for (let j = 0; j < 7; j++) if (Math.abs(q[j] - qEnd[j]) > 1e-6) { same = false; break; }
      if (!same) break;
      stableFrom = f;
    }
    const hold = N - stableFrom;
    if (hold < minHoldFrames) err(`${side}: final hold ${hold}f < ${minHoldFrames}f`);
    if ((traj.cycles[side] || []).length > 0) {
      const pe = SCHEDULE.arms[side].parkEnd;
      const tip = last.arms[side].fk.tip;
      if (Math.hypot(tip[0] - pe.x, tip[1] - pe.y, tip[2] - pe.z) > 2e-3) err(`${side}: final pose not at parkEnd`);
    }
  }
  return { ok: errors.length === 0, errors, stats };
}

// Compatibility helper for tests that want the static reference letters.
export function baseLetters() { return BASE_LETTERS; }
