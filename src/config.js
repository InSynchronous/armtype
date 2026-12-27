// v2 configuration: photoreal dark workshop cell, two official Franka FR3 arms,
// flat extruded letters picked with vacuum cups. World: metres, Y up, +Z toward
// camera, bench top at y = 0, wall at z = -0.62.

export const FPS = 30;
export const DURATION = 14.0;
export const WORD = 'AHSAN.FOO';

// Poppins ExtraBold geometry widths divided by cap height (measured offline).
export const GLYPH_METRICS = {
  A: { w: 1.049, h: 0.979 },
  H: { w: 0.895, h: 0.979 },
  S: { w: 0.761, h: 1.004 },
  N: { w: 0.926, h: 0.979 },
  F: { w: 0.678, h: 0.979 },
  O: { w: 1.001, h: 1.004 },
  '.': { w: 0.318, h: 0.282 },
};

// Flat tiles lying on the workbench. Glyph "up" points toward -Z; top face is +Y.
export const LETTER = {
  capHeight: 0.18,
  dotWidth: 0.318 * 0.18,    // 0.05724
  dotDepth: 0.282 * 0.18,    // 0.05076
  depth: 0.012,              // extruded body thickness
  bevel: 0.002,              // total thickness = depth + 2*bevel = 0.016
  thickness: 0.016,
  gap: 0.036,
  rowZ: 0.33,
  pickClearance: 0.11,       // hover height of cup tip above grasp contact height
  carryClearance: 0.13,      // lift height (cup tip above contact)
  transferLift: 0.16,        // extra arc at mid-transfer
  // Vacuum pad point on the glyph, in glyph-plane coords (x right, y up from
  // glyph centre). Chosen on solid strokes so a 36 mm cup can seal.
  gripLocal: {
    A: [0.0, 0.060],
    H: [-0.058, 0.060],
    S: [0.0, 0.0],
    N: [0.0, 0.0],
    F: [-0.030, 0.012],
    O: [0.0, 0.066],
    '.': [0.0, 0.0],
  },
  cupDiameter: 0.036,
};

export function glyphWidth(ch) {
  if (ch === '.') return LETTER.dotWidth;
  return GLYPH_METRICS[ch].w * LETTER.capHeight;
}
export function glyphHeight(ch) {
  if (ch === '.') return LETTER.dotDepth;
  return GLYPH_METRICS[ch].h * LETTER.capHeight;
}

function computeRow() {
  const chars = [...WORD];
  const widths = chars.map(glyphWidth);
  const total = widths.reduce((a, b) => a + b, 0) + LETTER.gap * (chars.length - 1);
  let cursor = -total / 2;
  return chars.map((ch, i) => {
    const x = cursor + widths[i] / 2;
    cursor += widths[i] + LETTER.gap;
    return { ch, x, width: widths[i] };
  });
}
export const ROW = computeRow();
export const ROW_TOTAL_WIDTH = ROW[ROW.length - 1].x + ROW[ROW.length - 1].width / 2 - (ROW[0].x - ROW[0].width / 2);

// ---------------------------------------------------------------- robots ----
// Official Franka FR3 kinematics (franka_description robots/fr3/kinematics.yaml).
// Chain in URDF coordinates (Z up, X forward, Y left):
//   link0 --T(0,0,.333) Rz(q1)--> link1 --Rx(-90) Rz(q2)--> link2
//   --T(0,-.316,0) Rx(90) Rz(q3)--> link3 --T(.0825,0,0) Rx(90) Rz(q4)--> link4
//   --T(-.0825,.384,0) Rx(-90) Rz(q5)--> link5 --Rx(90) Rz(q6)--> link6
//   --T(.088,0,0) Rx(90) Rz(q7)--> link7 --T(0,0,.107)--> flange (link8)
// Tool cup contact plane lies toolLength further along flange +Z.
export const FR3_KIN = [
  { xyz: [0, 0, 0.333], roll: 0 },
  { xyz: [0, 0, 0], roll: -Math.PI / 2 },
  { xyz: [0, -0.316, 0], roll: Math.PI / 2 },
  { xyz: [0.0825, 0, 0], roll: Math.PI / 2 },
  { xyz: [-0.0825, 0.384, 0], roll: -Math.PI / 2 },
  { xyz: [0, 0, 0], roll: Math.PI / 2 },
  { xyz: [0.088, 0, 0], roll: Math.PI / 2 },
];
export const FR3_FLANGE_Z = 0.107;

export const ROBOT = {
  toolLength: 0.095,         // flange plane -> suction cup contact plane
  cupDiameter: 0.036,
  mounts: {
    L: [-0.42, 0.06, -0.24],
    R: [0.42, 0.06, -0.24],
  },
  // URDF base -> world rotation: X->X, Y->-Z, Z->Y (Z-up to Y-up). Row-major.
  baseRot: [
    [1, 0, 0],
    [0, 0, 1],
    [0, -1, 0],
  ],
  limits: [
    [-2.9007, 2.9007],
    [-1.8361, 1.8361],
    [-2.9007, 2.9007],
    [-3.0770, -0.1169],
    [-2.8763, 2.8763],
    [0.4398, 4.6216],
    [-3.0508, 3.0508],
  ],
  // Collision capsule radii for planner proxies (shoulder->elbow, elbow->forearm,
  // forearm->wrist, wrist->flange, flange->tip).
  linkRadii: [0.07, 0.058, 0.062, 0.052, 0.032],
};

// Flat letters, arm assignment, scatter and order. pick.x/z is the glyph centre
// on the bench, pick.yaw rotates the glyph about +Y (0 = upright to camera).
export const LETTERS = [
  { id: 'A1',  ch: 'A', arm: 'L', pick: { x: -0.58, z:  0.12, yaw: -0.35 }, order: 0, color: 'blue' },
  { id: 'H',   ch: 'H', arm: 'L', pick: { x: -0.52, z:  0.55, yaw:  0.34 }, order: 1, color: 'blue' },
  { id: 'S',   ch: 'S', arm: 'L', pick: { x: -0.25, z:  0.13, yaw:  0.30 }, order: 2, color: 'blue' },
  { id: 'A2',  ch: 'A', arm: 'L', pick: { x: -0.22, z:  0.55, yaw: -0.26 }, order: 3, color: 'blue' },
  { id: 'N',   ch: 'N', arm: 'R', pick: { x:  0.26, z:  0.12, yaw: -0.22 }, order: 4, color: 'blue' },
  { id: 'DOT', ch: '.', arm: 'R', pick: { x:  0.10, z:  0.47, yaw:  0.00 }, order: 5, color: 'yellow' },
  { id: 'F',   ch: 'F', arm: 'R', pick: { x:  0.57, z:  0.12, yaw:  0.42 }, order: 6, color: 'yellow' },
  { id: 'O1',  ch: 'O', arm: 'R', pick: { x:  0.32, z:  0.55, yaw:  0.36 }, order: 7, color: 'yellow' },
  { id: 'O2',  ch: 'O', arm: 'R', pick: { x:  0.59, z:  0.55, yaw: -0.32 }, order: 8, color: 'yellow' },
].map((l) => {
  const r = ROW[l.order];
  const g = LETTER.gripLocal[l.ch];
  // Keep every glyph on the same baseline: the period is much shorter than the
  // cap-height letters, so its centre sits toward the camera by the height gap.
  const baselineShift = l.ch === '.' ? (LETTER.capHeight - LETTER.dotDepth) / 2 : 0;
  return {
    ...l,
    place: { x: r.x, z: LETTER.rowZ + baselineShift, yaw: 0 },
    width: glyphWidth(l.ch),
    depth: glyphHeight(l.ch),
    height: LETTER.thickness,
    thickness: LETTER.thickness,
    topY: LETTER.thickness,
    gripLocal: [g[0], g[1]],
    colorHex: l.color === 'yellow' ? 0xe8a21a : 0x1433d6,
  };
});

export const SCHEDULE = {
  arms: {
    L: {
      start: 0.55,
      cycles: [
        { id: 'A1', phase: { approach: 0.42, descend: 0.24, grip: 0.15, lift: 0.24, transfer: 0.58, lower: 0.26, release: 0.15, retract: 0.24, settle: 0.10 } },
        { id: 'H',  phase: { approach: 0.46, descend: 0.25, grip: 0.15, lift: 0.24, transfer: 0.62, lower: 0.27, release: 0.15, retract: 0.25, settle: 0.10 } },
        { id: 'S',  phase: { approach: 0.42, descend: 0.24, grip: 0.15, lift: 0.24, transfer: 0.58, lower: 0.26, release: 0.15, retract: 0.24, settle: 0.10 } },
        { id: 'A2', phase: { approach: 0.50, descend: 0.25, grip: 0.15, lift: 0.24, transfer: 0.62, lower: 0.27, release: 0.15, retract: 0.25, settle: 0.12 } },
      ],
      parkStart: { x: -0.44, z: 0.20, y: 0.31, yaw: 0.0 },
      parkEnd:   { x: -0.64, z: 0.34, y: 0.36, yaw: 0.0 },
    },
    R: {
      start: 0.60,
      cycles: [
        { id: 'N',   phase: { approach: 0.40, descend: 0.22, grip: 0.14, lift: 0.22, transfer: 0.50, lower: 0.24, release: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'DOT', phase: { approach: 0.48, descend: 0.20, grip: 0.14, lift: 0.20, transfer: 0.42, lower: 0.22, release: 0.14, retract: 0.20, settle: 0.08 } },
        { id: 'F',   phase: { approach: 0.52, descend: 0.22, grip: 0.14, lift: 0.22, transfer: 0.48, lower: 0.24, release: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'O1',  phase: { approach: 0.44, descend: 0.22, grip: 0.14, lift: 0.22, transfer: 0.48, lower: 0.24, release: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'O2',  phase: { approach: 0.48, descend: 0.23, grip: 0.14, lift: 0.22, transfer: 0.54, lower: 0.25, release: 0.14, retract: 0.24, settle: 0.10 } },
      ],
      parkStart: { x: 0.44, z: 0.20, y: 0.31, yaw: 0.0 },
      parkEnd:   { x: 0.64, z: 0.34, y: 0.36, yaw: 0.0 },
    },
  },
  camera: {
    fov: 36,
    start: { pos: [0.06, 1.60, 2.08], look: [0.0, 0.02, 0.00] },
    end:   { pos: [0.03, 1.52, 1.86], look: [0.0, 0.02, 0.06] },
  },
};

export const COLORS = {
  blue: 0x2f4be0,
  yellow: 0xf2b616,
};

export const SCENE = {
  wallZ: -0.62,
  tableY: 0.0,
  bench: { xMin: -1.5, xMax: 1.5, zMin: -0.62, zMax: 0.92, thickness: 0.075 },
  background: 0x0b0c0e,
};

export function easeInOutCubic(x) {
  x = Math.min(1, Math.max(0, x));
  return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2;
}
export function easeInOutSine(x) {
  x = Math.min(1, Math.max(0, x));
  return -(Math.cos(Math.PI * x) - 1) / 2;
}
export function smoothstep(a, b, x) {
  const t = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return t * t * (3 - 2 * t);
}
export function lerp(a, b, t) { return a + (b - a) * t; }
