// Text normalization, glyph metrics and layout for the custom-text generator.
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';
import { LETTER, SCHEDULE, ROBOT } from '../config.js';

const DATA = JSON.parse(fs.readFileSync(fileURLToPath(new URL('../../assets/fonts/glyphs.generated.json', import.meta.url)), 'utf8'));

export const GLYPH_DATA = DATA;
export const ALLOWED_CHARS = DATA.allowed;
export const MAX_LETTERS = 10;
export const MAX_TEXT_LENGTH = 20;
export const ROW_Z = LETTER.rowZ;
export const MIN_SCALE = 0.7;
export const ROW_FILL = 0.78;
export const DEFAULT_MAX_ROW_WIDTH = 1.78;

export const EXAMPLES = ['AHSAN.FOO', 'HELLO WORLD', 'NICE!', 'LEVEL UP!', 'ROBOT?', 'GOOD DAY', 'OK', '2026'];

export function glyphAdvice() {
  return "A-Z, 0-9 and . , ! ? - + & : '";
}

export function normalizeText(raw) {
  if (typeof raw !== 'string') return { ok: false, error: 'Type something first.' };
  let s = raw.normalize('NFD').replace(/[\u0300-\u036f]/g, '').toUpperCase();
  s = s.replace(/[\u2018\u2019`\u00b4]/g, "'").replace(/[\u201c\u201d]/g, '').replace(/[\u2013\u2014\u2212]/g, '-');
  s = s.replace(/\s+/g, ' ').trim();
  if (!s) return { ok: false, error: 'Type something first.' };
  const bad = [...new Set([...s].filter((ch) => ch !== ' ' && !ALLOWED_CHARS.includes(ch)))];
  if (bad.length) {
    return { ok: false, error: `No tile for ${bad.slice(0, 3).map((c) => `"${c}"`).join(', ')}. Use ${glyphAdvice()}.` };
  }
  const letterCount = [...s].filter((c) => c !== ' ').length;
  if (letterCount === 0) return { ok: false, error: 'Type at least one letter.' };
  if (letterCount > MAX_LETTERS) return { ok: false, error: `${letterCount} letters is too many. The table fits ${MAX_LETTERS}.` };
  if (s.length > MAX_TEXT_LENGTH) return { ok: false, error: `Keep it under ${MAX_TEXT_LENGTH} characters including spaces.` };
  return { ok: true, text: s, letterCount };
}

export function sizeFactorFor(scale) {
  // Outline coordinates in DATA are raw font units (1000 per em); cap height
  // is DATA.capUnits / 1000 at TextGeometry size 1.
  return (LETTER.capHeight * scale - 2 * LETTER.bevel) / (DATA.capUnits / 1000);
}

export function glyphMetrics(ch, scale) {
  const c = DATA.chars[ch];
  if (!c) throw new Error(`unsupported glyph ${JSON.stringify(ch)}`);
  const sf = sizeFactorFor(scale);
  const capH = LETTER.capHeight * scale;
  const width = (c.width / 1000) * sf + 2 * LETTER.bevel;
  const depth = (c.height / 1000) * sf + 2 * LETTER.bevel;
  const toLocal = (raw) => [
    ((raw[0] - c.centerX) / 1000) * sf,
    (raw[1] / 1000) * sf - capH / 2,
  ];
  return {
    width, depth, capHeight: capH, sizeFactor: sf,
    grips: { top: toLocal(c.gripTopRaw), mid: toLocal(c.gripMidRaw) },
    sealed: { top: (c.sealedTopUnits / 1000) * sf, mid: (c.sealedMidUnits / 1000) * sf },
  };
}

// Baseline-aligned row layout. Returns letters (non-space) in order, with
// placeX, placeZ, width, depth, gripLocal and index in the full token stream.
export function layoutRow(text, scale) {
  const gap = LETTER.gap * Math.max(0.84, Math.min(1, scale));
  const letterCount = [...text].filter((c) => c !== ' ').length;
  // Two short words would park both end-effectors over adjacent centre slots;
  // extra row spacing keeps the arms apart for 1-3 letter texts.
  const rowGap = letterCount <= 2 ? Math.max(gap, 0.155) : letterCount === 3 ? Math.max(gap, 0.074) : gap;
  const spaceW = 0.024 * scale;
  const tokens = [];
  let ni = 0;
  for (const ch of [...text]) {
    if (ch === ' ') { tokens.push({ space: true, width: spaceW }); continue; }
    const m = glyphMetrics(ch, scale);
    tokens.push({ space: false, ch, idx: ni++, width: m.width, depth: m.depth, grips: m.grips, sealed: m.sealed, metrics: m });
  }
  const total = tokens.reduce((s, t) => s + t.width, 0) + rowGap * Math.max(0, tokens.length - 1);
  let cursor = -total / 2;
  const letters = [];
  for (const t of tokens) {
    const center = cursor + t.width / 2;
    cursor += t.width + rowGap;
    if (t.space) continue;
    letters.push({
      idx: t.idx, ch: t.ch, placeX: center, placeZ: ROW_Z, placeYaw: 0,
      width: t.width, depth: t.depth, grips: t.grips, sealed: t.sealed,
    });
  }
  return { letters, rowWidth: total, gap: rowGap, scale };
}

// The row width of the original AHSAN.FOO reference at scale 1; used to keep
// the camera framing of the reference clip when that text is generated.
export const ROW_REF_WIDTH = layoutRow('AHSAN.FOO', 1).rowWidth;

// Scatter slot bank per arm (world metres, mirrored across x = 0). Slots are
// tile-centre poses; rear slots hold top-grip glyphs, front slots take the rest.
export function armSlots(side) {
  const s = side === 'L' ? -1 : 1;
  return {
    f1: { x: s * 0.16, z: 0.120, yaw: -s * 0.22 },
    f2: { x: s * 0.37, z: 0.115, yaw: -s * 0.06 },
    f3: { x: s * 0.580, z: 0.120, yaw: s * 0.34 },
    r1: { x: s * 0.315, z: 0.540, yaw: s * 0.30 },
    r2: { x: s * 0.615, z: 0.540, yaw: -s * 0.30 },
  };
}

export const SLOT_SETS = {
  1: ['f2'],
  2: ['f3', 'r1'],
  3: ['f1', 'f3', 'r1'],
  4: ['f1', 'f3', 'r1', 'r2'],
  5: ['f1', 'f2', 'f3', 'r1', 'r2'],
};

// Pull a rear-lane tile toward the shoulder until its cup contact point sits
// inside the arm's comfortable reach, even when the grip point is at the lower
// edge of the glyph. Front-lane slots need no adjustment.
function reachablePick({ side, slot, slotKey, gripLocal, scale }) {
  let cx = slot.x, cz = slot.z;
  if (slot.z <= 0.4) return { x: cx, z: cz };
  const [gx, gy] = gripLocal;
  const phi = slot.yaw, c = Math.cos(phi), s = Math.sin(phi);
  const ox = gx * c - gy * s;
  const oz = -gx * s - gy * c;
  const shoulder = { x: ROBOT.mounts[side][0], z: ROBOT.mounts[side][2] };
  const flangeY = LETTER.thickness + ROBOT.toolLength;
  const shoulderY = ROBOT.mounts[side][1] + 0.333;
  const dy = flangeY - shoulderY;
  const MAX_R = 0.818;
  const zLim = 0.512;
  for (let it = 0; it < 4; it++) {
    let tx = cx + ox, tz = cz + oz;
    if (tz > zLim) { cz -= (tz - zLim); tx = cx + ox; tz = cz + oz; }
    const dx = tx - shoulder.x, dz = tz - shoulder.z;
    const h = Math.hypot(dx, dz);
    const hMax = Math.sqrt(Math.max(0, MAX_R * MAX_R - dy * dy));
    if (h > hMax && h > 1e-6) {
      const ex = h - hMax;
      cx -= (dx / h) * ex;
      cz -= (dz / h) * ex;
    } else break;
  }
  // never dead-centre the tile under the flange: cap inward travel to the lane's inner bound
  const innerBound = side === 'L' ? -0.055 : 0.055;
  if (side === 'L') cx = Math.min(cx, innerBound); else cx = Math.max(cx, innerBound);
  return { x: cx, z: cz };
}

export function cameraForRow(rowWidth) {
  const base = SCHEDULE.camera;
  // Keep the same full-arm studio framing for every text; wider rows pull the
  // camera back a touch, short rows leave more negative space instead of cropping arms.
  const k = Math.min(1.12, Math.max(0.985, 1.0 + 0.35 * Math.max(0, rowWidth - 1.65) - 0.012 * Math.max(0, 1.4 - rowWidth)));
  const scaleAround = (pos, look) => [
    look[0] + (pos[0] - look[0]) * k,
    look[1] + (pos[1] - look[1]) * k,
    look[2] + (pos[2] - look[2]) * k,
  ];
  return {
    fov: base.fov,
    start: { pos: scaleAround(base.start.pos, base.start.look), look: base.start.look.slice() },
    end: { pos: scaleAround(base.end.pos, base.end.look), look: base.end.look.slice() },
    zoom: k,
  };
}

// Build letter definitions, arm blocks, colors, scatter and row placement.
export function buildComposition(text, { scale = 1, palette = 'split' } = {}) {
  const laid = layoutRow(text, scale);
  const letters = laid.letters;
  const n = letters.length;
  const nL = n === 1 ? 1 : Math.floor(n / 2);
  const nR = n - nL;
  const firstDot = [...text].indexOf('.');
  const dotLetterIdx = firstDot >= 0 ? [...text.slice(0, firstDot)].filter((c) => c !== ' ').length : -1;
  // i is the non-space letter index (0..n-1)
  const colorFor = (i) => {
    if (palette === 'blue') return 'blue';
    if (palette === 'gold') return 'yellow';
    if (dotLetterIdx >= 0) return i < dotLetterIdx ? 'blue' : 'yellow';
    return i < nL ? 'blue' : 'yellow';
  };

  const defs = [];
  for (let s = 0; s < 2; s++) {
    const side = s === 0 ? 'L' : 'R';
    const start = s === 0 ? 0 : nL;
    const count = s === 0 ? nL : nR;
    const slots = armSlots(side);
    const free = (SLOT_SETS[count] || []).slice();
    // Two-pass slot assignment: low-grip glyphs (period, comma, hyphen) take the
    // front lane first; top-grip glyphs take rear slots first so the cup contact
    // sits forward of the tile centre and stays inside the arm's reach.
    const frontKeys = free.filter((k) => k[0] === 'f');
    const rearKeys = free.filter((k) => k[0] === 'r');
    const assign = new Array(count).fill(null);
    const isLow = (j) => letters[start + j].grips.top[1] < 0.022 * scale;
    for (let j = 0; j < count; j++) if (isLow(j)) assign[j] = frontKeys.shift() || rearKeys.shift();
    for (let j = 0; j < count; j++) if (!assign[j]) assign[j] = rearKeys.shift() || frontKeys.shift();
    for (let j = 0; j < count; j++) {
      const L = letters[start + j];
      const slotKey = assign[j];
      const slot = slots[slotKey];
      const id = `T${start + j}`;
      // Front lane uses the mid-glyph grip (contact stays near the tile centre);
      // rear lane uses the top grip (contact shifts toward the robot).
      const front = slotKey[0] === 'f';
      const gripLocal = front ? L.grips.mid : L.grips.top;
      const sealedRadius = front ? L.sealed.mid : L.sealed.top;
      const pick = reachablePick({ side, slot, slotKey, gripLocal, scale });
      defs.push({
        id, index: start + j, side,
        ch: L.ch,
        color: colorFor(start + j),
        width: +L.width.toFixed(5), depth: +L.depth.toFixed(5),
        gripLocal: gripLocal.map((v) => +v.toFixed(6)),
        sealedRadius: +sealedRadius.toFixed(5),
        pick: { x: +pick.x.toFixed(5), z: +pick.z.toFixed(5), yaw: slot.yaw },
        place: { x: +L.placeX.toFixed(5), z: L.placeZ, yaw: 0 },
        disc: false,
        scale,
      });
    }
  }
  defs.sort((a, b) => a.index - b.index);
  const arms = {
    L: defs.filter((d) => d.side === 'L'),
    R: defs.filter((d) => d.side === 'R'),
  };
  return {
    scale, layout: laid, defs, arms,
    n, nL, nR,
    rowWidth: laid.rowWidth,
    camera: cameraForRow(laid.rowWidth),
  };
}

// OBB helpers in the XZ plane for quick scatter/row gap checks.
export function makeFlatBox(def, x, z, yaw) {
  return { c: [x, 0, z], yaw, cs: Math.cos(yaw), sn: Math.sin(yaw), hx: def.width / 2, hz: def.depth / 2 };
}

export function rectGapXZ(A, B) {
  const uA = [A.cs, -A.sn], wA = [A.sn, A.cs], uB = [B.cs, -B.sn], wB = [B.sn, B.cs];
  const dx = B.c[0] - A.c[0], dz = B.c[2] - A.c[2];
  let maxSep = -Infinity;
  for (const ax of [uA, wA, uB, wB]) {
    const rA = Math.abs(ax[0] * uA[0] + ax[1] * uA[1]) * A.hx + Math.abs(ax[0] * wA[0] + ax[1] * wA[1]) * A.hz;
    const rB = Math.abs(ax[0] * uB[0] + ax[1] * uB[1]) * B.hx + Math.abs(ax[0] * wB[0] + ax[1] * wB[1]) * B.hz;
    const sep = Math.abs(dx * ax[0] + dz * ax[1]) - (rA + rB);
    if (sep > maxSep) maxSep = sep;
  }
  if (maxSep < 0) return { gap: 0, overlap: true };
  const corner = (O) => [[-1, -1], [-1, 1], [1, 1], [1, -1]].map(([sx, sz]) => {
    const lx = sx * O.hx, lz = sz * O.hz;
    return [O.c[0] + O.cs * lx + O.sn * lz, O.c[2] - O.sn * lx + O.cs * lz];
  });
  const cA = corner(A), cB = corner(B);
  const seg2 = (a, b, c, d) => {
    const d1x = b[0] - a[0], d1z = b[1] - a[1], d2x = d[0] - c[0], d2z = d[1] - c[1], rx = a[0] - c[0], rz = a[1] - c[1];
    const aa = d1x * d1x + d1z * d1z, ee = d2x * d2x + d2z * d2z, ff = d2x * rx + d2z * rz, cc = d1x * rx + d1z * rz, bb = d1x * d2x + d1z * d2z, den = aa * ee - bb * bb;
    let s = den > 1e-18 ? Math.min(1, Math.max(0, (bb * ff - cc * ee) / den)) : 0;
    let t = (bb * s + ff) / ee;
    if (t < 0) { t = 0; s = Math.max(0, Math.min(1, -cc / aa)); } else if (t > 1) { t = 1; s = Math.max(0, Math.min(1, (bb - cc) / aa)); }
    return Math.hypot((a[0] + s * d1x) - (c[0] + t * d2x), (a[1] + s * d1z) - (c[1] + t * d2z));
  };
  let best = Infinity;
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) best = Math.min(best, seg2(cA[i], cA[(i + 1) % 4], cB[j], cB[(j + 1) % 4]));
  return { gap: best, overlap: false };
}

export function scatterMinGap(defs) {
  let best = { gap: Infinity, a: null, b: null };
  for (let i = 0; i < defs.length; i++) {
    const A = makeFlatBox(defs[i], defs[i].pick.x, defs[i].pick.z, defs[i].pick.yaw);
    for (let j = i + 1; j < defs.length; j++) {
      const B = makeFlatBox(defs[j], defs[j].pick.x, defs[j].pick.z, defs[j].pick.yaw);
      const r = rectGapXZ(A, B);
      if (r.gap < best.gap) best = { gap: r.gap, a: defs[i].id, b: defs[j].id, overlap: r.overlap };
    }
  }
  return best;
}

// Next candidate scale after a failed layout attempt.
export function nextScale(scale) {
  return +(scale * 0.94).toFixed(3);
}
