// Shared scene, robot, letter-layout and timing configuration.
// World: metres, Y up, +Z toward camera, wall at z = -0.62, tabletop at y = 0.

export const FPS = 30;
export const DURATION = 14.0;
export const WORD = 'AHSAN.FOO';

// Poppins ExtraBold geometry widths divided by cap height (measured offline).
// Keeping these here lets both the planner and the browser scene share one layout.
export const GLYPH_METRICS = {
  A: { w: 1.049, h: 0.979, yMin: 0.0 },
  H: { w: 0.895, h: 0.979, yMin: 0.0 },
  S: { w: 0.761, h: 1.004, yMin: -0.010 },
  N: { w: 0.926, h: 0.979, yMin: 0.0 },
  F: { w: 0.678, h: 0.979, yMin: 0.0 },
  O: { w: 1.001, h: 1.004, yMin: -0.010 },
  '.': { w: 0.318, h: 0.282, yMin: -0.011 },
};

export const LETTER = {
  capHeight: 0.20,          // height of A/H/S/N/F/O
  dotDiameter: 0.0636,      // period rendered as a short round cylinder
  dotHeight: 0.0564,
  depth: 0.040,             // extruded body depth
  bevel: 0.006,             // bevel adds 2 * bevel to total thickness
  gap: 0.040,               // gap between glyph bounding boxes in the final row
  rowZ: 0.36,               // z of the final word row on the tabletop
  pickClearance: 0.12,      // hover height above grasp pose at pick/place
  carryClearance: 0.17,     // lift height after grasping / before lowering
  transferLift: 0.21,       // extra arc height at mid-transfer
  gripInset: 0.045,         // grasp point below top edge for letters
  dotGripY: 0.045,          // grasp point height for the round period tile
  jawClosedGap: 0.052,      // matches total letter thickness at closed jaw
  jawTravel: 0.030,
};

export function glyphWidth(ch) {
  if (ch === '.') return LETTER.dotDiameter;
  return GLYPH_METRICS[ch].w * LETTER.capHeight;
}
export function glyphHeight(ch) {
  if (ch === '.') return LETTER.dotHeight;
  return GLYPH_METRICS[ch].h * LETTER.capHeight;
}
export function glyphGraspY(ch) {
  if (ch === '.') return LETTER.dotGripY;
  return LETTER.capHeight - LETTER.gripInset;
}
export function glyphOffsetY(ch) {
  // Letter centre relative to the EE grasp point while held.
  if (ch === '.') return LETTER.dotHeight / 2 - LETTER.dotGripY;
  return LETTER.capHeight / 2 - (LETTER.capHeight - LETTER.gripInset);
}

// Final row positions, computed from glyph widths + gap, centred on x = 0.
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

// Robot kinematics. Chain (per arm):
//   mount -> yaw q0 about +Y -> shoulder offset (0, sy, sz)
//   -> pitch q1 about local +X (rot.x = -q1) -> upper arm L1
//   -> pitch q2 about local +X (rot.x = -q2) -> forearm L2
//   -> pitch q3 about local +X (rot.x = -q3) -> wrist pivot, gripper along local +Z
//   -> tool roll q4 about local +Z (rot.z = q4); EE lies at local (0, 0, Lg)
// With q1+q2+q3 = -PI/2 the gripper points straight down; letter yaw = q0 - q4.
export const ARM = {
  L1: 0.57,
  L2: 0.57,
  Lg: 0.25,
  shoulderOffset: [0.0, 0.13, 0.09],
  mounts: {
    L: [-0.28, 0.68, -0.42],
    R: [ 0.28, 0.68, -0.42],
  },
  limits: {
    // per-arm q0 limits are resolved by side (L prefers negative yaw, R positive)
    q0: { L: [-1.15, 0.80], R: [-0.80, 1.15] },
    q1: [-0.45, 1.75],
    q2: [-2.55, -0.18],
    q3: [-2.10, 0.90],
    q4: [-1.85, 1.85],
  },
  // Comfortable seed postures for IK (left arm; right arm mirrors sign of q0/q4).
  seed: { q0: -0.45, q1: 0.55, q2: -1.55, q3: -0.57, q4: -0.45 },
};

// Letter scatter, assignment, colours and cycle schedule.
// pick x/z is the letter centre on the tabletop, yaw in radians (about +Y).
// arm: which arm owns the pick-and-place cycle. order is global placement slot = index in WORD.
export const LETTERS = [
  { id: 'A1', ch: 'A', arm: 'L', pick: { x: -0.52, z: 0.060, yaw: -0.16 }, order: 0, color: 'blue' },
  { id: 'H',  ch: 'H', arm: 'L', pick: { x: -0.74, z: 0.585, yaw:  0.22 }, order: 1, color: 'blue' },
  { id: 'S',  ch: 'S', arm: 'L', pick: { x: -0.20, z: 0.090, yaw:  0.25 }, order: 2, color: 'blue' },
  { id: 'A2', ch: 'A', arm: 'L', pick: { x: -0.36, z: 0.660, yaw: -0.27 }, order: 3, color: 'blue' },
  { id: 'N',  ch: 'N', arm: 'R', pick: { x:  0.31, z: 0.060, yaw: -0.23 }, order: 4, color: 'blue' },
  { id: 'DOT',ch: '.', arm: 'R', pick: { x:  0.06, z: 0.600, yaw:  0.00 }, order: 5, color: 'yellow' },
  { id: 'F',  ch: 'F', arm: 'R', pick: { x:  0.63, z: 0.060, yaw:  0.24 }, order: 6, color: 'yellow' },
  { id: 'O1', ch: 'O', arm: 'R', pick: { x:  0.85, z: 0.460, yaw: -0.21 }, order: 7, color: 'yellow' },
  { id: 'O2', ch: 'O', arm: 'R', pick: { x:  0.54, z: 0.655, yaw:  0.29 }, order: 8, color: 'yellow' },
].map((l) => {
  const r = ROW[l.order];
  return {
    ...l,
    place: { x: r.x, z: LETTER.rowZ, yaw: 0 },
    width: glyphWidth(l.ch),
    // Nominal rendered tile height (tiles.js scales every beveled glyph to this
    // height, so centre = height / 2 is flush with the tabletop). Raw ink height
    // is kept as inkHeight for reference.
    height: l.ch === '.' ? LETTER.dotHeight : LETTER.capHeight,
    inkHeight: glyphHeight(l.ch),
    graspY: glyphGraspY(l.ch),
    offsetY: glyphOffsetY(l.ch),
  };
});

export const SCHEDULE = {
  // Per-arm cycle timings (seconds). Cycle = approach, descend, close, lift,
  // transfer, lower, open, retract, settle. Each arm runs its own pipeline.
  arms: {
    L: {
      start: 0.55,
      cycles: [
        { id: 'A1', phase: { approach: 0.42, descend: 0.24, close: 0.15, lift: 0.24, transfer: 0.58, lower: 0.26, open: 0.15, retract: 0.24, settle: 0.10 } },
        { id: 'H',  phase: { approach: 0.44, descend: 0.25, close: 0.15, lift: 0.24, transfer: 0.62, lower: 0.27, open: 0.15, retract: 0.25, settle: 0.10 } },
        { id: 'S',  phase: { approach: 0.42, descend: 0.24, close: 0.15, lift: 0.24, transfer: 0.58, lower: 0.26, open: 0.15, retract: 0.24, settle: 0.10 } },
        { id: 'A2', phase: { approach: 0.50, descend: 0.25, close: 0.15, lift: 0.24, transfer: 0.62, lower: 0.27, open: 0.15, retract: 0.25, settle: 0.12 } },
      ],
      parkStart: { x: -0.66, y: 0.40, z: 0.10, yaw: 0.0 },
      parkEnd:   { x: -0.84, y: 0.42, z: 0.34, yaw: 0.0 },
    },
    R: {
      start: 0.60,
      cycles: [
        { id: 'N',   phase: { approach: 0.38, descend: 0.22, close: 0.14, lift: 0.22, transfer: 0.50, lower: 0.24, open: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'DOT', phase: { approach: 0.48, descend: 0.20, close: 0.14, lift: 0.20, transfer: 0.42, lower: 0.22, open: 0.14, retract: 0.20, settle: 0.08 } },
        { id: 'F',   phase: { approach: 0.52, descend: 0.22, close: 0.14, lift: 0.22, transfer: 0.48, lower: 0.24, open: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'O1',  phase: { approach: 0.44, descend: 0.22, close: 0.14, lift: 0.22, transfer: 0.48, lower: 0.24, open: 0.14, retract: 0.22, settle: 0.08 } },
        { id: 'O2',  phase: { approach: 0.48, descend: 0.23, close: 0.14, lift: 0.22, transfer: 0.54, lower: 0.25, open: 0.14, retract: 0.24, settle: 0.10 } },
      ],
      parkStart: { x: 0.66, y: 0.40, z: 0.10, yaw: 0.0 },
      parkEnd:   { x: 0.84, y: 0.42, z: 0.34, yaw: 0.0 },
    },
  },
  // Slow camera push-in; eased so the final word gets a gentle hero move.
  camera: {
    fov: 35,
    start: { pos: [0.10, 1.40, 3.30], look: [0.0, 0.50, 0.05] },
    end:   { pos: [0.00, 1.25, 2.86], look: [0.0, 0.46, 0.25] },
  },
};

export const COLORS = {
  blue: 0x1839f2,
  yellow: 0xeda100,
};

export const SCENE = {
  wallZ: -0.62,
  tableY: 0.0,
  table: { xMin: -2.6, xMax: 2.6, zMin: -0.56, zMax: 1.45, thickness: 0.06 },
  background: 0x9da1a6,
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
