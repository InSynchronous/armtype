#!/usr/bin/env node
// Builds assets/fonts/glyphs.generated.json: metrics + best vacuum-pad grip
// point for every supported character, from the Poppins ExtraBold typeface.
//
// Run: node scripts/build-glyphs.mjs
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const FONT_PATH = path.join(ROOT, 'assets/fonts/Poppins-ExtraBold.typeface.json');
const OUT_PATH = path.join(ROOT, 'assets/fonts/glyphs.generated.json');
const ALLOWED = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,!?-+&:'";
const CAP_UNITS = 979; // font units of the cap-height at resolution 1000

const font = JSON.parse(fs.readFileSync(FONT_PATH, 'utf8'));

function parseContours(o) {
  const raw = o.trim().split(/\s+/);
  const contours = [];
  let cur = [];
  let i = 0, px = 0, py = 0, cmd = null;
  const push = (x, y) => cur.push([x, y]);
  while (i < raw.length) {
    const t = raw[i];
    if (/^[a-z]$/.test(t)) {
      cmd = t; i++;
      if (cmd === 'z') { if (cur.length) { contours.push(cur); cur = []; } }
      continue;
    }
    const n = cmd === 'm' || cmd === 'l' ? 2 : cmd === 'q' ? 4 : cmd === 'b' ? 6 : 0;
    const nums = [];
    for (let k = 0; k < n; k++) nums.push(parseFloat(raw[i++]));
    if (cmd === 'm' || cmd === 'l') {
      px = nums[0]; py = nums[1]; push(px, py);
    } else if (cmd === 'q') {
      const [x1, y1, x, y] = nums;
      for (let s = 1; s <= 12; s++) {
        const u = s / 12, v = 1 - u;
        push(v * v * px + 2 * u * v * x1 + u * u * x, v * v * py + 2 * u * v * y1 + u * u * y);
      }
      px = x; py = y;
    } else if (cmd === 'b') {
      const [x1, y1, x2, y2, x, y] = nums;
      for (let s = 1; s <= 16; s++) {
        const u = s / 16, v = 1 - u;
        push(v * v * v * px + 3 * v * v * u * x1 + 3 * v * u * u * x2 + u * u * u * x,
             v * v * v * py + 3 * v * v * u * y1 + 3 * v * u * u * y2 + u * u * u * y);
      }
      px = x; py = y;
    }
  }
  if (cur.length) contours.push(cur);
  return contours;
}

function insideContours(px, py, contours) {
  let inside = false;
  for (const poly of contours) {
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const [xi, yi] = poly[i], [xj, yj] = poly[j];
      if (((yi > py) !== (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi)) inside = !inside;
    }
  }
  return inside;
}

function distToEdges(px, py, contours) {
  let best = Infinity;
  for (const poly of contours) {
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const ax = poly[j][0], ay = poly[j][1], bx = poly[i][0], by = poly[i][1];
      const dx = bx - ax, dy = by - ay;
      const l2 = dx * dx + dy * dy;
      let t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      const qx = ax + t * dx, qy = ay + t * dy;
      const d = Math.hypot(px - qx, py - qy);
      if (d < best) best = d;
    }
  }
  return best;
}

function bestGrip(rawGlyph) {
  const contours = parseContours(rawGlyph.o);
  const pts = contours.flat();
  const xMin = rawGlyph.x_min, xMax = rawGlyph.x_max;
  const yMin = Math.min(...pts.map((p) => p[1])), yMax = Math.max(...pts.map((p) => p[1]));
  const N = 56;
  const candidates = [];
  for (let i = 0; i <= N; i++) {
    for (let j = 0; j <= N; j++) {
      const x = xMin + ((i + 0.5) / (N + 1)) * (xMax - xMin);
      const y = yMin + ((j + 0.5) / (N + 1)) * (yMax - yMin);
      if (!insideContours(x, y, contours)) continue;
      const r = distToEdges(x, y, contours);
      candidates.push({ x, y, r });
    }
  }
  const cx = (xMin + xMax) / 2;
  const cy = (yMin + yMax) / 2;
  const capMidY = 489.5; // cap-height midline in font units
  const feasible = candidates.filter((p) => p.r >= 104);

  function refine(start, scoreFn) {
    let cur = { ...start };
    let step = 12;
    while (step > 0.35) {
      let moved = false;
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [-1, 1], [1, -1], [-1, -1]]) {
        const nx = cur.x + dx * step, ny = cur.y + dy * step;
        if (!insideContours(nx, ny, contours)) continue;
        const cand = { x: nx, y: ny, r: distToEdges(nx, ny, contours) };
        if (scoreFn(cand) > scoreFn(cur) + 0.01) { cur = cand; moved = true; }
      }
      if (!moved) step *= 0.5;
    }
    return cur;
  }

  // Top grip: highest solid point that still clears the 36 mm cup (r >= 104
  // units). Shifts cup contact toward the robot, keeping rear-lane picks in reach.
  let top, mid;
  if (feasible.length) {
    const topScore = (p) => (p.r >= 104 ? p.y - 0.10 * Math.abs(p.x - cx) + 0.10 * p.r : -1e9);
    const midScore = (p) => (p.r >= 104 ? p.r - 0.085 * Math.hypot(p.x - cx, p.y - capMidY) : -1e9);
    top = refine(feasible.slice().sort((a, b) => topScore(b) - topScore(a))[0], topScore);
    mid = refine(feasible.slice().sort((a, b) => midScore(b) - midScore(a))[0], midScore);
  } else {
    const fallback = (p) => p.r - 0.05 * Math.hypot(p.x - cx, p.y - cy);
    const pick = candidates.slice().sort((a, b) => fallback(b) - fallback(a))[0];
    top = refine(pick, fallback);
    mid = { ...top };
  }
  return {
    contours, top, mid, cx, cy, xMin, xMax,
    yMin: rawGlyph.y_min ?? yMin, yMax: rawGlyph.y_max ?? yMax,
  };
}

const chars = {};
for (const ch of ALLOWED) {
  const g = font.glyphs[ch];
  if (!g) throw new Error(`font missing glyph for ${JSON.stringify(ch)}`);
  const { contours, top, mid, xMin, xMax, yMin, yMax } = bestGrip(g);
  const rawX0 = Math.min(...contours.flat().map((p) => p[0]));
  const rawX1 = Math.max(...contours.flat().map((p) => p[0]));
  const mM = (r) => +((r / 1000) * ((0.18 - 0.004) / 0.979)).toFixed(5);
  chars[ch] = {
    ch,
    ha: g.ha,
    xMin: rawX0, xMax: rawX1, yMin, yMax,
    width: rawX1 - rawX0,
    height: yMax - yMin,
    centerX: (rawX0 + rawX1) / 2,
    centerY: (yMin + yMax) / 2,
    gripTopRaw: [+top.x.toFixed(2), +top.y.toFixed(2)],
    gripMidRaw: [+mid.x.toFixed(2), +mid.y.toFixed(2)],
    sealedTopUnits: +top.r.toFixed(2),
    sealedMidUnits: +mid.r.toFixed(2),
    sealedTopM: mM(top.r),
    sealedMidM: mM(mid.r),
  };
}
const out = {
  font: 'Poppins-ExtraBold',
  capUnits: CAP_UNITS,
  allowed: ALLOWED,
  unitsPerSize: 1000,
  chars,
};
fs.writeFileSync(OUT_PATH, JSON.stringify(out, null, 1));
console.log('wrote', path.relative(ROOT, OUT_PATH));
for (const ch of ALLOWED) {
  const c = chars[ch];
  console.log(ch.padEnd(2), 'w', String(c.width).padStart(4), 'h', String(c.height).padStart(4), 'top', c.gripTopRaw.map((v) => v.toFixed(0).padStart(4)).join(','), 'r', c.sealedTopM.toFixed(4), '| mid', c.gripMidRaw.map((v) => v.toFixed(0).padStart(4)).join(','), 'r', c.sealedMidM.toFixed(4));
}
