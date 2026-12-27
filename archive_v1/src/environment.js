// Static set for the robot-sorting film: graph-paper tabletop, plaster wall with
// botanical shadow play, oak baseboard, and the bolted aluminum gantry.
// Everything here is procedural (canvas textures + generated geometry).
//
// World: metres, Y up, +Z toward camera. Tabletop surface at y = 0, wall at z = -0.62.

import * as THREE from 'three';
import { SCENE, ARM } from './config.js';

const TAU = Math.PI * 2;

/* ----------------------------------------------------------------------------
 * Seeded randomness + noise
 * ------------------------------------------------------------------------- */

function mulberry32(seed) {
  let a = seed >>> 0;
  return function rng() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), 1 | t);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function hashInt(x, y, seed) {
  let h = Math.imul(x | 0, 374761393) ^ Math.imul(y | 0, 668265263) ^ Math.imul(seed | 0, 1442695041);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h ^= h >>> 16;
  return (h >>> 0) / 4294967295;
}

function valueNoise(x, y, seed) {
  const xi = Math.floor(x);
  const yi = Math.floor(y);
  const xf = x - xi;
  const yf = y - yi;
  const u = xf * xf * (3 - 2 * xf);
  const v = yf * yf * (3 - 2 * yf);
  const a = hashInt(xi, yi, seed);
  const b = hashInt(xi + 1, yi, seed);
  const c = hashInt(xi, yi + 1, seed);
  const d = hashInt(xi + 1, yi + 1, seed);
  return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}

function fbm(x, y, seed, octaves = 4, gain = 0.5, lacunarity = 2) {
  let amp = 1;
  let freq = 1;
  let sum = 0;
  let norm = 0;
  for (let o = 0; o < octaves; o++) {
    sum += amp * valueNoise(x * freq, y * freq, seed + o * 1013);
    norm += amp;
    amp *= gain;
    freq *= lacunarity;
  }
  return sum / norm;
}

const clamp01 = (v) => (v < 0 ? 0 : v > 1 ? 1 : v);
const lerp = (a, b, t) => a + (b - a) * t;
const smooth = (a, b, v) => {
  const t = clamp01((v - a) / (b - a));
  return t * t * (3 - 2 * t);
};

/* ----------------------------------------------------------------------------
 * Canvas helpers
 * ------------------------------------------------------------------------- */

function createCanvas(width, height) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  return canvas;
}

function pixelCanvas(width, height, fn) {
  const canvas = createCanvas(width, height);
  const ctx = canvas.getContext('2d');
  const img = ctx.createImageData(width, height);
  const data = img.data;
  let i = 0;
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const v = Math.max(0, Math.min(255, Math.round(fn(x, y) * 255)));
      data[i++] = v;
      data[i++] = v;
      data[i++] = v;
      data[i++] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  return canvas;
}

/** Soft mid-gray fbm tile, meant to be composited with overlay/soft-light. */
function fbmTile(width, height, seed, { base = 0.5, contrast = 0.35, fx = 3, fy = 2, octaves = 5, grain = 0.04 } = {}) {
  return pixelCanvas(width, height, (x, y) => {
    const u = (x / width) * fx;
    const v = (y / height) * fy;
    const n = fbm(u, v, seed, octaves, 0.52, 2.03);
    const gn = hashInt(x, y, seed + 7919) - 0.5;
    return clamp01(base + (n - 0.5) * 2 * contrast + gn * grain);
  });
}

/** Fine random grain tile, mean 0.5. */
function grainTile(width, height, seed, amplitude = 0.22) {
  return pixelCanvas(width, height, (x, y) => clamp01(0.5 + (hashInt(x, y, seed) - 0.5) * 2 * amplitude));
}

function setTextureOptions(tex, { srgb = true, anisotropy = 16, repeat = false } = {}) {
  tex.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace;
  tex.anisotropy = anisotropy;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.wrapS = repeat ? THREE.RepeatWrapping : THREE.ClampToEdgeWrapping;
  tex.wrapT = repeat ? THREE.RepeatWrapping : THREE.ClampToEdgeWrapping;
  tex.needsUpdate = true;
  return tex;
}

/* ----------------------------------------------------------------------------
 * Tabletop graph-paper texture
 * ------------------------------------------------------------------------- */

function buildTabletopTexture({ xMin, xMax, zMin, zMax, size = 4096, anisotropy = 16, seed = 1 }) {
  const W = size;
  const H = Math.round(size * 0.5); // 4096 x 2048, power of two for reliable mips
  const canvas = createCanvas(W, H);
  const ctx = canvas.getContext('2d');
  const widthM = xMax - xMin;
  const depthM = zMax - zMin;
  const sx = W / widthM;
  const sz = H / depthM;

  // Paper base
  ctx.fillStyle = '#e7e3db';
  ctx.fillRect(0, 0, W, H);

  // Broad paper clouds (warm/cool) + fine fibres, all kept quiet beneath the grid.
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  ctx.imageSmoothingQuality = 'high';
  const clouds = fbmTile(320, 160, seed + 31, { base: 0.5, contrast: 0.22, fx: 3.2, fy: 1.6, octaves: 5, grain: 0.015 });
  ctx.globalCompositeOperation = 'overlay';
  ctx.globalAlpha = 0.42;
  ctx.drawImage(clouds, 0, 0, W, H);
  const grain = grainTile(512, 512, seed + 47, 0.2);
  const grainPattern = ctx.createPattern(grain, 'repeat');
  ctx.globalAlpha = 0.075;
  ctx.fillStyle = grainPattern;
  ctx.fillRect(0, 0, W, H);
  ctx.restore();

  // Very soft warm/cool wash so the sheet isn't a dead flat colour.
  const rng = mulberry32(seed + 3);
  ctx.save();
  ctx.globalCompositeOperation = 'soft-light';
  for (let i = 0; i < 7; i++) {
    const cx = rng() * W;
    const cy = rng() * H;
    const r = (0.25 + rng() * 0.45) * W;
    const grad = ctx.createRadialGradient(cx, cy, 0, cx, cy, r);
    const warm = rng() > 0.45;
    grad.addColorStop(0, warm ? 'rgba(255,244,224,0.20)' : 'rgba(214,226,242,0.17)');
    grad.addColorStop(1, 'rgba(255,255,255,0)');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, W, H);
  }
  ctx.restore();

  // Sparse paper fibres (thin, low contrast, never competing with ink)
  ctx.save();
  ctx.lineCap = 'round';
  for (let i = 0; i < 1300; i++) {
    const x = rng() * W;
    const y = rng() * H;
    const len = 5 + rng() * 26;
    const a = rng() * TAU;
    ctx.strokeStyle = rng() > 0.5 ? `rgba(118,112,102,${0.025 + rng() * 0.04})` : `rgba(255,252,244,${0.03 + rng() * 0.05})`;
    ctx.lineWidth = 0.8 + rng() * 1.1;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(a) * len, y + Math.sin(a) * len);
    ctx.stroke();
  }
  ctx.restore();

  // Grid geometry. The camera views the tabletop at a shallow angle, so lines
  // running across the view (constant z) need more texels to read with the same
  // on-screen weight as lines running toward the wall (constant x).
  const FINE = { vx: 2, hz: 5, color: 'rgba(112,136,174,0.38)' };
  const MEDIUM = { vx: 3, hz: 8, color: 'rgba(80,105,150,0.50)' };
  const MAJOR = { vx: 4, hz: 12, color: 'rgba(43,70,122,0.90)' };

  const lineV = (x, w, color) => {
    const px = (x - xMin) * sx;
    ctx.fillStyle = color;
    ctx.fillRect(Math.round(px - w / 2), 0, w, H);
  };
  const lineH = (z, w, color) => {
    const py = (z - zMin) * sz;
    ctx.fillStyle = color;
    ctx.fillRect(0, Math.round(py - w / 2), W, w);
  };

  const kx0 = Math.ceil(xMin / 0.05 - 1e-6);
  const kx1 = Math.floor(xMax / 0.05 + 1e-6);
  const kz0 = Math.ceil(zMin / 0.05 - 1e-6);
  const kz1 = Math.floor(zMax / 0.05 + 1e-6);

  // fine 5 cm, medium 10 cm, major 25 cm
  for (let k = kx0; k <= kx1; k++) {
    if (k % 2 === 0) continue;
    lineV(k * 0.05, FINE.vx, FINE.color);
  }
  for (let k = kz0; k <= kz1; k++) {
    if (k % 2 === 0) continue;
    lineH(k * 0.05, FINE.hz, FINE.color);
  }
  for (let k = kx0; k <= kx1; k++) {
    if (k % 5 === 0 || k % 2 !== 0) continue;
    lineV(k * 0.05, MEDIUM.vx, MEDIUM.color);
  }
  for (let k = kz0; k <= kz1; k++) {
    if (k % 5 === 0 || k % 2 !== 0) continue;
    lineH(k * 0.05, MEDIUM.hz, MEDIUM.color);
  }
  for (let k = kx0; k <= kx1; k++) {
    if (k % 5 !== 0) continue;
    lineV(k * 0.05, MAJOR.vx, MAJOR.color);
  }
  for (let k = kz0; k <= kz1; k++) {
    if (k % 5 !== 0) continue;
    lineH(k * 0.05, MAJOR.hz, MAJOR.color);
  }

  // Slightly darker ink crossings on major/major nodes for a printed feel.
  ctx.save();
  ctx.fillStyle = 'rgba(30,52,96,0.2)';
  for (let kxi = Math.ceil(xMin / 0.25 - 1e-6); kxi <= Math.floor(xMax / 0.25 + 1e-6); kxi++) {
    for (let kzi = Math.ceil(zMin / 0.25 - 1e-6); kzi <= Math.floor(zMax / 0.25 + 1e-6); kzi++) {
      const px = (kxi * 0.25 - xMin) * sx;
      const py = (kzi * 0.25 - zMin) * sz;
      ctx.fillRect(Math.round(px - 3), Math.round(py - 7), 6, 14);
    }
  }
  ctx.restore();

  const texture = new THREE.CanvasTexture(canvas);
  setTextureOptions(texture, { srgb: true, anisotropy });
  texture.name = 'TabletopGridAlbedo';
  return texture;
}

/* ----------------------------------------------------------------------------
 * Wall texture (plaster + panel seams + baked botanical dapple)
 * ------------------------------------------------------------------------- */

function resolveWallToCanvas(x, y, W, H, worldW, worldH) {
  return [((x + worldW / 2) / worldW) * W, ((worldH - y) / worldH) * H];
}

// Leaf silhouette paths are built in metres with the leaf base at the origin
// and the tip pointing along +X.
function pathLeaf(g, len, halfW, shape) {
  g.beginPath();
  g.moveTo(0, 0);
  if (shape === 'long') {
    g.bezierCurveTo(len * 0.14, halfW * 0.5, len * 0.42, halfW * 0.9, len * 0.7, halfW * 0.7);
    g.quadraticCurveTo(len * 0.9, halfW * 0.34, len, 0);
    g.quadraticCurveTo(len * 0.9, -halfW * 0.34, len * 0.7, -halfW * 0.7);
    g.bezierCurveTo(len * 0.42, -halfW * 0.9, len * 0.14, -halfW * 0.5, 0, 0);
  } else if (shape === 'round') {
    g.bezierCurveTo(len * 0.06, halfW * 1.05, len * 0.52, halfW * 1.25, len * 0.82, halfW * 0.62);
    g.quadraticCurveTo(len * 0.98, halfW * 0.24, len, 0);
    g.quadraticCurveTo(len * 0.98, -halfW * 0.24, len * 0.82, -halfW * 0.62);
    g.bezierCurveTo(len * 0.52, -halfW * 1.25, len * 0.06, -halfW * 1.05, 0, 0);
  } else {
    g.bezierCurveTo(len * 0.16, halfW * 0.72, len * 0.46, halfW * 1.04, len * 0.78, halfW * 0.62);
    g.quadraticCurveTo(len * 0.93, halfW * 0.28, len, 0);
    g.quadraticCurveTo(len * 0.93, -halfW * 0.28, len * 0.78, -halfW * 0.62);
    g.bezierCurveTo(len * 0.46, -halfW * 1.04, len * 0.16, -halfW * 0.72, 0, 0);
  }
  g.closePath();
}

function paintLeaf(g, x, y, len, halfW, angle, shape = 'oval', fill = '#39423d', alpha = 0.82, veins = true) {
  g.save();
  g.translate(x, y);
  g.rotate(angle);
  g.globalCompositeOperation = 'source-over';
  g.fillStyle = fill;
  g.globalAlpha = alpha;
  pathLeaf(g, len, halfW, shape);
  g.fill();

  if (veins) {
    g.globalCompositeOperation = 'destination-out';
    g.strokeStyle = '#000';
    g.lineCap = 'round';
    // Midrib: lets a thin thread of wall light through the shadow.
    g.globalAlpha = 0.16;
    g.lineWidth = Math.max(0.009, len * 0.016);
    g.beginPath();
    g.moveTo(len * 0.04, 0);
    g.quadraticCurveTo(len * 0.5, halfW * 0.035, len * 0.95, 0);
    g.stroke();
    // Side veins
    g.globalAlpha = 0.085;
    g.lineWidth = Math.max(0.005, len * 0.007);
    for (let k = 1; k <= 5; k++) {
      const t = 0.14 + k * 0.135;
      const off = halfW * 0.72 * Math.sin(Math.min(1, t + 0.12) * Math.PI);
      for (const side of [-1, 1]) {
        g.beginPath();
        g.moveTo(len * t, side * 0.006);
        g.quadraticCurveTo(len * (t + 0.06), side * off * 0.55, len * (t + 0.115), side * off);
        g.stroke();
      }
    }
  }
  g.restore();
}

function strokeCurve(g, pts, width, color, alpha = 1) {
  g.save();
  g.strokeStyle = color;
  g.globalAlpha = alpha;
  g.lineWidth = width;
  g.lineCap = 'round';
  g.lineJoin = 'round';
  g.beginPath();
  g.moveTo(pts[0][0], pts[0][1]);
  for (let i = 1; i < pts.length - 1; i++) {
    const mx = (pts[i][0] + pts[i + 1][0]) / 2;
    const my = (pts[i][1] + pts[i + 1][1]) / 2;
    g.quadraticCurveTo(pts[i][0], pts[i][1], mx, my);
  }
  const last = pts[pts.length - 1];
  g.lineTo(last[0], last[1]);
  g.stroke();
  g.restore();
}

/**
 * Art-directed botanical gobo, drawn in wall metres with Y up.
 * Stems enter from the outer edges; separate, pointed leaves hang into the
 * visible band (y 0.16 .. 1.55) on the left and right, leaving the centre clean
 * for the gantry and arms.
 */
function buildLeafShadowLayer(seed, layerW = 2048, worldW = 7.2, worldH = 2.6) {
  const layerH = Math.round(layerW * (worldH / worldW));
  const canvas = createCanvas(layerW, layerH);
  const g = canvas.getContext('2d');
  const S = layerW / worldW;
  const FILL = '#35403b';
  g.setTransform(S, 0, 0, -S, (worldW / 2) * S, worldH * S);
  g.lineCap = 'round';
  g.lineJoin = 'round';

  // Arching stems. Only their inner stretches fall inside the hero frame.
  const stems = [
    { pts: [[-3.02, 1.98], [-2.56, 1.73], [-2.12, 1.54], [-1.72, 1.38], [-1.38, 1.24], [-1.1, 1.12]], w: 0.03 },
    { pts: [[-3.2, 1.18], [-2.73, 1.04], [-2.33, 0.92], [-1.98, 0.84], [-1.7, 0.79]], w: 0.025 },
    { pts: [[3.02, 1.95], [2.58, 1.71], [2.16, 1.52], [1.77, 1.37], [1.43, 1.24], [1.14, 1.12]], w: 0.03 },
    { pts: [[3.16, 1.23], [2.72, 1.08], [2.35, 0.97], [2.02, 0.88], [1.74, 0.81]], w: 0.025 },
  ];
  for (const stem of stems) strokeCurve(g, stem.pts, stem.w, FILL, 0.84);

  // Individually placed leaves: [baseX, baseY, length, halfWidth, angle, shape, alpha]
  const leaves = [
    // ---- Left upper spray ----
    [-2.5, 1.7, 0.68, 0.215, -0.36, 'oval', 0.84],
    [-2.1, 1.53, 0.54, 0.175, -0.12, 'oval', 0.82],
    [-2.44, 1.67, 0.62, 0.2, 2.3, 'oval', 0.8],
    [-2.22, 1.59, 0.84, 0.245, -1.14, 'long', 0.82],
    [-1.74, 1.39, 0.56, 0.185, -0.62, 'oval', 0.84],
    [-1.52, 1.31, 0.48, 0.165, 0.46, 'oval', 0.8],
    [-1.36, 1.23, 0.44, 0.15, -0.34, 'oval', 0.82],
    [-1.64, 1.35, 0.5, 0.165, -2.12, 'oval', 0.76],
    // ---- Left lower spray ----
    [-2.73, 1.04, 0.55, 0.19, 0.42, 'oval', 0.82],
    [-2.56, 0.99, 0.58, 0.195, -0.95, 'oval', 0.84],
    [-2.34, 0.925, 0.52, 0.18, 0.14, 'oval', 0.82],
    [-2.12, 0.885, 0.5, 0.175, -0.86, 'oval', 0.84],
    [-1.89, 0.83, 0.46, 0.16, -0.25, 'oval', 0.82],
    [-2.86, 1.08, 0.5, 0.18, -0.52, 'oval', 0.74],
    // ---- Right upper spray ----
    [2.66, 1.74, 0.72, 0.22, -2.78, 'oval', 0.78],
    [2.42, 1.66, 0.62, 0.2, -1.93, 'oval', 0.76],
    [2.3, 1.6, 0.9, 0.25, -2.22, 'long', 0.72],
    [1.95, 1.45, 0.58, 0.19, -2.6, 'oval', 0.8],
    [1.63, 1.32, 0.5, 0.175, -2.45, 'oval', 0.78],
    [2.18, 1.52, 0.48, 0.17, -0.32, 'oval', 0.7],
    // ---- Right lower spray ----
    [2.72, 1.08, 0.52, 0.18, 2.55, 'oval', 0.78],
    [2.35, 0.97, 0.55, 0.185, -2.85, 'oval', 0.8],
    [2.12, 0.905, 0.48, 0.17, -0.65, 'oval', 0.76],
    [2.13, 0.905, 0.52, 0.18, -1.0, 'oval', 0.8],
    [1.9, 0.85, 0.42, 0.155, -0.18, 'oval', 0.76],
    [2.93, 1.12, 0.48, 0.17, -0.48, 'oval', 0.72],
  ];
  for (const [x, y, len, halfW, angle, shape, alpha] of leaves) {
    paintLeaf(g, x, y, len, halfW, angle, shape, FILL, alpha, true);
  }

  // A couple of quiet secondary leaves behind the main sprays for depth.
  paintLeaf(g, -2.78, 1.52, 0.6, 0.19, -0.85, 'oval', '#3d4843', 0.62, false);
  paintLeaf(g, 2.84, 1.48, 0.62, 0.2, -2.2, 'oval', '#3d4843', 0.62, false);
  paintLeaf(g, -1.98, 1.22, 0.42, 0.145, 0.65, 'oval', '#3d4843', 0.55, false);

  return canvas;
}

function buildBokehShadowLayer(seed, layerW = 1024, worldW = 7.2, worldH = 2.6) {
  // Huge, soft organic masses near the outer edges; they sit behind the defined
  // leaves like far-out-of-focus foliage catching the edge of the frame.
  const layerH = Math.round(layerW * (worldH / worldW));
  const canvas = createCanvas(layerW, layerH);
  const g = canvas.getContext('2d');
  const S = layerW / worldW;
  g.setTransform(S, 0, 0, -S, (worldW / 2) * S, worldH * S);
  const blobs = [
    [-2.96, 2.14, 0.96, 0.3, -0.52, 0.38], [-2.98, 0.98, 0.82, 0.27, 0.24, 0.4],
    [-2.4, 0.42, 0.5, 0.18, 0.1, 0.32],
    [2.98, 2.1, 0.94, 0.3, 0.52, 0.36], [3.0, 0.96, 0.8, 0.26, -0.25, 0.4],
    [2.4, 0.38, 0.48, 0.17, -0.08, 0.32],
  ];
  for (const [x, y, len, halfW, rot, a] of blobs) {
    paintLeaf(g, x, y, len, halfW, rot, 'oval', '#43504a', a, false);
  }
  return canvas;
}

function buildPlasterDetailTexture(seed) {
  // Shared bump / roughness detail. Grayscale around 0.86.
  return pixelCanvas(1024, 512, (x, y) => {
    const u = x / 1024;
    const v = y / 512;
    const broad = fbm(u * 14, v * 9, seed + 5, 4, 0.55, 2.1);
    const fine = fbm(u * 96, v * 62, seed + 19, 3, 0.5, 2.2);
    // faint horizontal trowel drag
    const drag = Math.sin((v * 26 + fbm(u * 8, v * 5, seed + 41, 2) * 3.5) * Math.PI) * 0.5 + 0.5;
    const grain = hashInt(x, y, seed + 77) - 0.5;
    return clamp01(0.86 + (broad - 0.5) * 0.22 + (fine - 0.5) * 0.16 + (drag - 0.5) * 0.05 + grain * 0.055);
  });
}

function buildWallTextures({ W = 4096, H = 2048, worldW = 7.2, worldH = 2.6, anisotropy = 16, seed = 1 }) {
  const canvas = createCanvas(W, H);
  const ctx = canvas.getContext('2d');

  // 1. Base plaster gradient (a true mid warm-gray once lit).
  const baseGrad = ctx.createLinearGradient(0, 0, W * 0.25, H);
  baseGrad.addColorStop(0, '#858784');
  baseGrad.addColorStop(0.42, '#7f817e');
  baseGrad.addColorStop(0.78, '#787a77');
  baseGrad.addColorStop(1, '#727471');
  ctx.fillStyle = baseGrad;
  ctx.fillRect(0, 0, W, H);

  // 2. Broad trowel clouds and variation.
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  ctx.imageSmoothingQuality = 'high';
  const clouds = fbmTile(384, 192, seed + 101, { base: 0.5, contrast: 0.22, fx: 4.2, fy: 2.2, octaves: 5, grain: 0.015 });
  ctx.globalCompositeOperation = 'overlay';
  ctx.globalAlpha = 0.4;
  ctx.drawImage(clouds, 0, 0, W, H);
  ctx.restore();

  // 3. Trowel strokes on their own small canvas, lifted from a mid-gray field.
  {
    const tw = 1024;
    const th = 512;
    const tc = createCanvas(tw, th);
    const tg = tc.getContext('2d');
    tg.fillStyle = 'rgb(128,128,128)';
    tg.fillRect(0, 0, tw, th);
    const trng = mulberry32(seed + 211);
    tg.lineCap = 'round';
    for (let i = 0; i < 220; i++) {
      const x = trng() * tw;
      const y = trng() * th;
      const len = 80 + trng() * 360;
      const rise = (trng() - 0.5) * 55;
      const light = trng() > 0.48;
      tg.strokeStyle = light ? `rgba(255,250,240,${0.035 + trng() * 0.06})` : `rgba(20,20,20,${0.03 + trng() * 0.055})`;
      tg.lineWidth = 3 + trng() * 13;
      tg.beginPath();
      tg.moveTo(x - len / 2, y);
      tg.quadraticCurveTo(x, y + rise, x + len / 2, y + rise * 0.25);
      tg.stroke();
    }
    ctx.save();
    ctx.imageSmoothingEnabled = true;
    ctx.imageSmoothingQuality = 'high';
    ctx.globalCompositeOperation = 'overlay';
    ctx.globalAlpha = 0.72;
    ctx.drawImage(tc, 0, 0, W, H);
    ctx.restore();
  }

  // 4. Soft light pool behind the work area (window light falling on the wall).
  const [pcx, pcy] = resolveWallToCanvas(0.08, 0.72, W, H, worldW, worldH);
  ctx.save();
  ctx.translate(pcx, pcy);
  ctx.scale(1.0, 0.62);
  const pool = ctx.createRadialGradient(0, 0, 0, 0, 0, W * 0.36);
  pool.addColorStop(0, 'rgba(240,234,222,0.15)');
  pool.addColorStop(0.55, 'rgba(236,231,220,0.075)');
  pool.addColorStop(1, 'rgba(236,231,220,0)');
  ctx.fillStyle = pool;
  ctx.beginPath();
  ctx.arc(0, 0, W * 0.36, 0, TAU);
  ctx.fill();
  ctx.restore();

  // A little extra light spill from upper-left, opposite the key shadow direction.
  const [scx, scy] = resolveWallToCanvas(-1.85, 1.28, W, H, worldW, worldH);
  ctx.save();
  const spill = ctx.createRadialGradient(scx, scy, 0, scx, scy, W * 0.24);
  spill.addColorStop(0, 'rgba(242,235,222,0.10)');
  spill.addColorStop(1, 'rgba(242,235,222,0)');
  ctx.fillStyle = spill;
  ctx.fillRect(0, 0, W, H);
  ctx.restore();

  // 5. Panel seams (architectural board/formwork joints).
  const drawVerticalSeam = (xWorld) => {
    const [px] = resolveWallToCanvas(xWorld, 0, W, H, worldW, worldH);
    ctx.save();
    // soft grime halo
    const halo = ctx.createLinearGradient(px - 26, 0, px + 26, 0);
    halo.addColorStop(0, 'rgba(36,36,34,0)');
    halo.addColorStop(0.42, 'rgba(36,36,34,0.11)');
    halo.addColorStop(0.58, 'rgba(36,36,34,0.11)');
    halo.addColorStop(1, 'rgba(36,36,34,0)');
    ctx.fillStyle = halo;
    ctx.fillRect(px - 26, 0, 52, H);
    // grooved shadow
    ctx.fillStyle = 'rgba(34,34,32,0.44)';
    ctx.fillRect(px - 2, 0, 4, H);
    ctx.fillStyle = 'rgba(20,20,19,0.4)';
    ctx.fillRect(px - 1, 0, 2, H);
    // light catching the chamfered lip
    ctx.fillStyle = 'rgba(230,226,216,0.2)';
    ctx.fillRect(px + 2, 0, 2, H);
    ctx.fillStyle = 'rgba(230,226,216,0.08)';
    ctx.fillRect(px + 4, 0, 3, H);
    ctx.restore();
  };
  drawVerticalSeam(-2.72);
  drawVerticalSeam(-1.34);
  drawVerticalSeam(1.46);
  drawVerticalSeam(2.84);

  const drawHorizontalSeam = (yWorld) => {
    const [, py] = resolveWallToCanvas(0, yWorld, W, H, worldW, worldH);
    ctx.save();
    const halo = ctx.createLinearGradient(0, py - 34, 0, py + 34);
    halo.addColorStop(0, 'rgba(36,36,34,0)');
    halo.addColorStop(0.44, 'rgba(36,36,34,0.1)');
    halo.addColorStop(0.56, 'rgba(36,36,34,0.1)');
    halo.addColorStop(1, 'rgba(36,36,34,0)');
    ctx.fillStyle = halo;
    ctx.fillRect(0, py - 34, W, 68);
    ctx.fillStyle = 'rgba(34,34,32,0.4)';
    ctx.fillRect(0, py - 3, W, 6);
    ctx.fillStyle = 'rgba(20,20,19,0.36)';
    ctx.fillRect(0, py - 1, W, 2);
    ctx.fillStyle = 'rgba(230,226,216,0.19)';
    ctx.fillRect(0, py + 4, W, 2);
    ctx.fillStyle = 'rgba(230,226,216,0.07)';
    ctx.fillRect(0, py + 6, W, 3);
    ctx.restore();
  };
  drawHorizontalSeam(1.1);
  // A short ghosted seam at the very top edge, mostly out of frame.
  drawHorizontalSeam(2.36);

  // 6. Botanical shadows: a very soft bokeh wash underneath, then the defined
  //    leaf layer blurred just enough to read as cast shadow rather than decal.
  const bokeh = buildBokehShadowLayer(seed);
  const leaves = buildLeafShadowLayer(seed);
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  ctx.imageSmoothingQuality = 'high';
  if ('filter' in ctx) ctx.filter = 'blur(42px)';
  ctx.globalAlpha = 0.17;
  ctx.drawImage(bokeh, 0, 0, W, H);
  if ('filter' in ctx) ctx.filter = 'blur(13px)';
  ctx.globalAlpha = 0.55;
  ctx.drawImage(leaves, 0, 0, W, H);
  ctx.restore();

  // 7. Soft vignette at far left/right edges of the wall.
  const sideShade = ctx.createLinearGradient(0, 0, W, 0);
  sideShade.addColorStop(0, 'rgba(40,40,38,0.16)');
  sideShade.addColorStop(0.2, 'rgba(40,40,38,0.0)');
  sideShade.addColorStop(0.8, 'rgba(40,40,38,0.0)');
  sideShade.addColorStop(1, 'rgba(40,40,38,0.16)');
  ctx.fillStyle = sideShade;
  ctx.fillRect(0, 0, W, H);

  // 8. Fine plaster grain table-wide.
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  ctx.globalCompositeOperation = 'overlay';
  ctx.globalAlpha = 0.22;
  const grain = grainTile(512, 512, seed + 53, 0.2);
  ctx.fillStyle = ctx.createPattern(grain, 'repeat');
  ctx.fillRect(0, 0, W, H);
  ctx.restore();

  const map = new THREE.CanvasTexture(canvas);
  setTextureOptions(map, { srgb: true, anisotropy });
  map.name = 'WallPlasterBotanicalAlbedo';

  const detailCanvas = buildPlasterDetailTexture(seed + 401);
  const detail = new THREE.CanvasTexture(detailCanvas);
  setTextureOptions(detail, { srgb: false, anisotropy });
  detail.wrapS = THREE.RepeatWrapping;
  detail.wrapT = THREE.RepeatWrapping;
  detail.repeat.set(2, 1.2);
  detail.name = 'WallPlasterDetail';

  return { map, detail };
}

/* ----------------------------------------------------------------------------
 * Oak baseboard texture
 * ------------------------------------------------------------------------- */

function buildWoodTexture({ W = 4096, H = 256, anisotropy = 16, seed = 1, worldW = 7.2 }) {
  const canvas = createCanvas(W, H);
  const ctx = canvas.getContext('2d');
  const rng = mulberry32(seed + 907);

  // Rift-sawn warm oak: deeper mid-tones than raw orange, with a lit top edge
  // and a darker foot that helps the strip sit on the rear sill.
  const base = ctx.createLinearGradient(0, 0, 0, H);
  base.addColorStop(0, '#a57049');
  base.addColorStop(0.17, '#99643e');
  base.addColorStop(0.55, '#8f5b37');
  base.addColorStop(0.84, '#825131');
  base.addColorStop(1, '#704329');
  ctx.fillStyle = base;
  ctx.fillRect(0, 0, W, H);

  // Per-board tone shifts (the strip is built from 1.2 m boards).
  const seams = [];
  for (let x = -3.6 + 1.2; x < 3.59; x += 1.2) seams.push(x);
  const edges = [-3.6, ...seams, 3.6];
  for (let i = 0; i < edges.length - 1; i++) {
    const x0 = ((edges[i] + worldW / 2) / worldW) * W;
    const x1 = ((edges[i + 1] + worldW / 2) / worldW) * W;
    const tone = (rng() - 0.5) * 0.12;
    ctx.fillStyle = tone > 0 ? `rgba(255,222,184,${tone})` : `rgba(38,17,6,${-tone})`;
    ctx.fillRect(x0, 0, x1 - x0, H);
  }

  // Long grain: broad soft bands first, then finer figure lines.
  ctx.save();
  ctx.lineCap = 'round';
  const grainCurve = (y, amp, waves, phase) => {
    ctx.beginPath();
    for (let x = -24; x <= W + 24; x += 36) {
      const yy = y
        + Math.sin((x / W) * TAU * waves + phase) * amp
        + Math.sin((x / W) * TAU * (waves + 2.3) + phase * 1.7 + y * 0.02) * amp * 0.3;
      if (x === -24) ctx.moveTo(x, yy);
      else ctx.lineTo(x, yy);
    }
    ctx.stroke();
  };

  // A few soft, wide tone bands add figure without turning the strip into plywood.
  for (let i = 0; i < 22; i++) {
    const y = rng() * H;
    const amp = 3 + rng() * 8;
    const waves = 0.6 + rng() * 1.3;
    const phase = rng() * TAU;
    const dark = rng() > 0.45;
    ctx.strokeStyle = dark
      ? `rgba(72,38,18,${0.03 + rng() * 0.045})`
      : `rgba(242,186,126,${0.025 + rng() * 0.034})`;
    ctx.lineWidth = 7 + rng() * 14;
    grainCurve(y, amp, waves, phase);
  }
  // Restrained fine grain, irregular in strength so it reads as oak, not stripes.
  for (let i = 0; i < 130; i++) {
    const y = rng() * H;
    const amp = 1.5 + rng() * 6;
    const waves = 1 + Math.floor(rng() * 3) + rng() * 0.6;
    const phase = rng() * TAU;
    const dark = rng() > 0.42;
    const strength = Math.pow(rng(), 1.8);
    ctx.strokeStyle = dark
      ? `rgba(64,32,14,${0.045 + strength * 0.13})`
      : `rgba(248,201,145,${0.035 + strength * 0.095})`;
    ctx.lineWidth = 0.8 + rng() * 1.9;
    grainCurve(y, amp, waves, phase);
  }
  // Handful of darker growth lines for rhythm.
  for (let i = 0; i < 9; i++) {
    const y = 12 + rng() * (H - 24);
    ctx.strokeStyle = `rgba(56,28,12,${0.14 + rng() * 0.06})`;
    ctx.lineWidth = 1.4 + rng() * 1.3;
    grainCurve(y, 2.5 + rng() * 5, 0.8 + rng() * 1.6, rng() * TAU);
  }

  // Open pores, medullary ray flecks and a few small sound knots.
  for (let i = 0; i < 150; i++) {
    const x = rng() * W;
    const y = 4 + rng() * (H - 8);
    const len = 9 + rng() * 46;
    ctx.strokeStyle = `rgba(50,24,11,${0.07 + rng() * 0.10})`;
    ctx.lineWidth = 1.0 + rng() * 1.4;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.quadraticCurveTo(x + len * 0.5, y + (rng() - 0.5) * 4, x + len, y + (rng() - 0.5) * 3);
    ctx.stroke();
  }
  for (let i = 0; i < 5; i++) {
    const x = 160 + rng() * (W - 320);
    const y = 34 + rng() * (H - 68);
    const rx = 9 + rng() * 10;
    const ry = 3 + rng() * 3;
    const knot = ctx.createRadialGradient(x, y, 0, x, y, rx * 1.9);
    knot.addColorStop(0, 'rgba(48,23,10,0.28)');
    knot.addColorStop(0.5, 'rgba(70,36,17,0.14)');
    knot.addColorStop(1, 'rgba(70,36,17,0)');
    ctx.save();
    ctx.translate(x, y);
    ctx.scale(1, ry / rx);
    ctx.fillStyle = knot;
    ctx.beginPath();
    ctx.arc(0, 0, rx * 1.9, 0, TAU);
    ctx.fill();
    ctx.restore();
  }
  ctx.restore();

  // Board end joints (kept crisp; they read as fine vertical ticks in frame).
  for (const sx of seams) {
    const px = ((sx + worldW / 2) / worldW) * W;
    ctx.fillStyle = 'rgba(42,20,8,0.58)';
    ctx.fillRect(px - 1.5, 0, 3, H);
    ctx.fillStyle = 'rgba(30,14,6,0.4)';
    ctx.fillRect(px - 0.5, 0, 1, H);
    ctx.fillStyle = 'rgba(255,224,186,0.26)';
    ctx.fillRect(px + 1.5, 0, 2.5, H);
  }

  // Top sheen / bottom contact shade.
  const topShine = ctx.createLinearGradient(0, 0, 0, H * 0.32);
  topShine.addColorStop(0, 'rgba(255,223,184,0.16)');
  topShine.addColorStop(1, 'rgba(255,223,184,0)');
  ctx.fillStyle = topShine;
  ctx.fillRect(0, 0, W, H * 0.32);
  const footShade = ctx.createLinearGradient(0, H * 0.7, 0, H);
  footShade.addColorStop(0, 'rgba(30,14,6,0)');
  footShade.addColorStop(1, 'rgba(30,14,6,0.34)');
  ctx.fillStyle = footShade;
  ctx.fillRect(0, H * 0.7, W, H * 0.3);

  const tex = new THREE.CanvasTexture(canvas);
  setTextureOptions(tex, { srgb: true, anisotropy });
  tex.name = 'OakBaseboardAlbedo';
  return tex;
}

/* ----------------------------------------------------------------------------
 * Rubber service mat texture
 * ------------------------------------------------------------------------- */

function drawMatCanvas(canvas, seed, colorMode) {
  const ctx = canvas.getContext('2d');
  const W = canvas.width;
  const H = canvas.height;
  const rng = mulberry32(seed + 1201);
  if (colorMode) {
    ctx.fillStyle = '#272b2f';
    ctx.fillRect(0, 0, W, H);
    // Ribs run along the long axis of the mat. Spacing is ~7 mm in world space.
    for (let y = 2; y < H; y += 11) {
      ctx.fillStyle = 'rgba(3,5,6,0.86)';
      ctx.fillRect(0, y + 4, W, 4.8);
      ctx.fillStyle = 'rgba(196,208,218,0.30)';
      ctx.fillRect(0, y, W, 2.2);
    }
    // Dust, tiny scuffs and edge wear.
    for (let i = 0; i < 1100; i++) {
      ctx.fillStyle = `rgba(214,220,224,${0.018 + rng() * 0.055})`;
      const s = 0.7 + rng() * 2.0;
      ctx.fillRect(rng() * W, rng() * H, s, s);
    }
    for (let i = 0; i < 18; i++) {
      ctx.strokeStyle = `rgba(222,228,232,${0.025 + rng() * 0.035})`;
      ctx.lineWidth = 0.8 + rng() * 1.2;
      const x = rng() * W;
      const y = rng() * H;
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + 10 + rng() * 24, y + (rng() - 0.5) * 6);
      ctx.stroke();
    }
  } else {
    ctx.fillStyle = 'rgb(110,110,110)';
    ctx.fillRect(0, 0, W, H);
    for (let y = 2; y < H; y += 11) {
      ctx.fillStyle = 'rgba(36,36,36,0.95)';
      ctx.fillRect(0, y + 4, W, 4.4);
      ctx.fillStyle = 'rgba(242,242,242,0.92)';
      ctx.fillRect(0, y, W, 2.2);
    }
    for (let i = 0; i < 400; i++) {
      ctx.fillStyle = `rgba(${rng() > 0.5 ? 240 : 24},${rng() > 0.5 ? 240 : 24},${rng() > 0.5 ? 240 : 24},${0.05 + rng() * 0.09})`;
      ctx.fillRect(rng() * W, rng() * H, 1.5, 1.5);
    }
  }
}

/** Soft contact-occlusion card: either an elliptical falloff or a blurred rounded rectangle. */
function buildContactShadowTexture(kind = 'ellipse', size = 256) {
  const c = createCanvas(size, size);
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, size, size);
  const s = size;
  if (kind === 'ellipse') {
    const g = ctx.createRadialGradient(s / 2, s / 2, 0, s / 2, s / 2, s / 2);
    g.addColorStop(0, 'rgba(0,0,0,0.88)');
    g.addColorStop(0.42, 'rgba(0,0,0,0.62)');
    g.addColorStop(0.72, 'rgba(0,0,0,0.26)');
    g.addColorStop(0.9, 'rgba(0,0,0,0.07)');
    g.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, s, s);
  } else {
    ctx.save();
    if ('filter' in ctx) ctx.filter = 'blur(15px)';
    ctx.fillStyle = 'rgba(0,0,0,0.9)';
    const m = s * 0.22;
    const w = s - 2 * m;
    const h = s * 0.62;
    const x = m;
    const y = (s - h) / 2;
    const r = s * 0.09;
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.lineTo(x + w - r, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + r);
    ctx.lineTo(x + w, y + h - r);
    ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
    ctx.lineTo(x + r, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - r);
    ctx.lineTo(x, y + r);
    ctx.quadraticCurveTo(x, y, x + r, y);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }
  return c;
}

/* ----------------------------------------------------------------------------
 * Geometry helpers
 * ------------------------------------------------------------------------- */

function traceRoundedRect(path, w, h, r) {
  const x = -w / 2;
  const y = -h / 2;
  const rr = Math.max(0.0005, Math.min(r, Math.min(w, h) / 2 - 0.0005));
  path.moveTo(x + rr, y);
  path.lineTo(x + w - rr, y);
  path.quadraticCurveTo(x + w, y, x + w, y + rr);
  path.lineTo(x + w, y + h - rr);
  path.quadraticCurveTo(x + w, y + h, x + w - rr, y + h);
  path.lineTo(x + rr, y + h);
  path.quadraticCurveTo(x, y + h, x, y + h - rr);
  path.lineTo(x, y + rr);
  path.quadraticCurveTo(x, y, x + rr, y);
  path.closePath();
  return path;
}

function roundedRectShape(w, h, r) {
  return traceRoundedRect(new THREE.Shape(), w, h, r);
}

/**
 * Rounded, micro-bevelled plate. Outer XY dimensions are exactly w x h, outer Z
 * dimension is exactly depth, centred on the origin, front face toward +Z.
 */
function roundedPlateGeometry(w, h, depth, r = 0.014, bevel = 0.002, curveSegments = 6) {
  const b = Math.max(0, Math.min(bevel, depth * 0.44, Math.min(w, h) * 0.18));
  const shape = roundedRectShape(w - 2 * b, h - 2 * b, Math.max(0.001, r - b));
  const extrudeDepth = Math.max(0.0006, depth - 2 * b);
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: extrudeDepth,
    bevelEnabled: b > 0.00001,
    bevelThickness: b,
    bevelSize: b,
    bevelSegments: 2,
    curveSegments,
    steps: 1,
  });
  geo.translate(0, 0, -(depth / 2 - b));
  return geo;
}

/** 4040-style aluminium extrusion cross-section with T-slot notches on all sides. */
function createTSlotShape(size = 0.04) {
  const h = size / 2;
  const ch = size * 0.07; // corner chamfer
  const open = size * 0.15; // 6 mm slot mouth
  const cavity = size * 0.32; // inner T-slot cavity
  const d1 = size * 0.085;
  const d2 = size * 0.155;
  const d3 = size * 0.035;
  const base = [
    [h - ch, h],
    [open / 2, h],
    [open / 2, h - d1],
    [cavity / 2, h - d2],
    [cavity / 2, h - d2 - d3],
    [-cavity / 2, h - d2 - d3],
    [-cavity / 2, h - d2],
    [-open / 2, h - d1],
    [-open / 2, h],
    [-h + ch, h],
    [-h, h - ch],
  ];
  const shape = new THREE.Shape();
  let first = true;
  for (let k = 0; k < 4; k++) {
    const a = (k * Math.PI) / 2;
    const ca = Math.round(Math.cos(a));
    const sa = Math.round(Math.sin(a));
    for (let i = k === 0 ? 0 : 1; i < base.length; i++) {
      const px = base[i][0] * ca - base[i][1] * sa;
      const py = base[i][0] * sa + base[i][1] * ca;
      if (first) {
        shape.moveTo(px, py);
        first = false;
      } else {
        shape.lineTo(px, py);
      }
    }
  }
  shape.closePath();
  return shape;
}

function tSlotGeometry(length, axis = 'y', size = 0.04) {
  const shape = createTSlotShape(size);
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: length,
    bevelEnabled: false,
    curveSegments: 1,
    steps: 1,
  });
  geo.translate(0, 0, -length / 2);
  if (axis === 'y') geo.rotateX(-Math.PI / 2);
  else if (axis === 'x') geo.rotateY(Math.PI / 2);
  return geo;
}

/* ----------------------------------------------------------------------------
 * Environment assembly
 * ------------------------------------------------------------------------- */

export function createEnvironment(options = {}) {
  const {
    anisotropy = 16,
    shadowMapSize = 2048,
    seed = 20261204,
    dressing = true,
  } = options;

  const group = new THREE.Group();
  group.name = 'EnvironmentSet';

  const ownedTextures = new Set();
  const registerTexture = (tex) => {
    if (tex) ownedTextures.add(tex);
    return tex;
  };

  const table = SCENE.table;
  const wallZ = SCENE.wallZ;
  const wallW = 7.2;
  const wallH = 2.6;
  const wallCenterX = 0;
  const back = wallZ;

  /* ------------------------------- Materials ------------------------------ */

  const tableMap = registerTexture(
    buildTabletopTexture({
      xMin: table.xMin,
      xMax: table.xMax,
      zMin: table.zMin,
      zMax: table.zMax,
      size: 4096,
      anisotropy,
      seed: seed + 10,
    })
  );

  const tabletopMat = new THREE.MeshPhysicalMaterial({
    name: 'TabletopGraphPaper',
    map: tableMap,
    color: 0xffffff,
    roughness: 0.57,
    metalness: 0.0,
    clearcoat: 0.09,
    clearcoatRoughness: 0.46,
    envMapIntensity: 0.55,
  });

  const tableEdgeMat = new THREE.MeshPhysicalMaterial({
    name: 'TableEdgeMelamine',
    color: 0xd8d5ce,
    roughness: 0.42,
    metalness: 0.0,
    clearcoat: 0.16,
    clearcoatRoughness: 0.36,
    envMapIntensity: 0.55,
  });
  const tableSlabMat = new THREE.MeshStandardMaterial({
    name: 'TableSlab',
    color: 0xc9c6bf,
    roughness: 0.62,
    metalness: 0.0,
    envMapIntensity: 0.4,
  });
  const underMat = new THREE.MeshStandardMaterial({
    name: 'TableUnderstructure',
    color: 0x2a2d31,
    roughness: 0.58,
    metalness: 0.45,
    envMapIntensity: 0.5,
  });

  const wallTextures = buildWallTextures({ W: 4096, H: 2048, worldW: wallW, worldH: wallH, anisotropy, seed: seed + 100 });
  registerTexture(wallTextures.map);
  registerTexture(wallTextures.detail);

  const wallMat = new THREE.MeshStandardMaterial({
    name: 'WallPlaster',
    map: wallTextures.map,
    bumpMap: wallTextures.detail,
    bumpScale: 0.55,
    roughnessMap: wallTextures.detail,
    roughness: 1.0,
    metalness: 0.0,
    envMapIntensity: 0.26,
  });
  const wallCrownMat = new THREE.MeshStandardMaterial({
    name: 'WallCrown',
    color: 0x7c7a75,
    roughness: 0.78,
    metalness: 0.0,
    envMapIntensity: 0.3,
  });

  const woodMap = registerTexture(buildWoodTexture({ anisotropy, seed: seed + 200, worldW: wallW }));
  const woodMat = new THREE.MeshPhysicalMaterial({
    name: 'OakBaseboard',
    map: woodMap,
    color: 0xffffff,
    roughness: 0.52,
    metalness: 0.0,
    clearcoat: 0.14,
    clearcoatRoughness: 0.4,
    envMapIntensity: 0.42,
  });
  const woodCapMat = new THREE.MeshPhysicalMaterial({
    name: 'OakBaseboardCap',
    color: 0xa6754f,
    roughness: 0.44,
    metalness: 0.0,
    clearcoat: 0.12,
    clearcoatRoughness: 0.4,
    envMapIntensity: 0.42,
  });
  const woodGapMat = new THREE.MeshStandardMaterial({
    name: 'BaseboardShadowReveal',
    color: 0x261911,
    roughness: 0.86,
    metalness: 0.0,
    envMapIntensity: 0.2,
  });
  const sillMat = new THREE.MeshPhysicalMaterial({
    name: 'RearSill',
    color: 0xcbc8c1,
    roughness: 0.4,
    metalness: 0.12,
    clearcoat: 0.2,
    clearcoatRoughness: 0.35,
    envMapIntensity: 0.5,
  });

  const aluminum = new THREE.MeshStandardMaterial({
    name: 'BrushedAluminum',
    color: 0xc3c9ce,
    roughness: 0.37,
    metalness: 0.88,
    envMapIntensity: 1.0,
    flatShading: true,
  });
  const aluminumSatin = new THREE.MeshStandardMaterial({
    name: 'SatinAluminum',
    color: 0xb0b6bb,
    roughness: 0.44,
    metalness: 0.86,
    envMapIntensity: 0.92,
  });
  const aluminumBright = new THREE.MeshStandardMaterial({
    name: 'MachinedAluminum',
    color: 0xd7dce0,
    roughness: 0.27,
    metalness: 0.94,
    envMapIntensity: 1.1,
  });
  const boltZinc = new THREE.MeshStandardMaterial({
    name: 'ZincBolt',
    color: 0xc8ccd0,
    roughness: 0.3,
    metalness: 0.93,
    envMapIntensity: 1.15,
  });
  const graphiteCast = new THREE.MeshStandardMaterial({
    name: 'GraphiteCast',
    color: 0x383d43,
    roughness: 0.56,
    metalness: 0.5,
    envMapIntensity: 0.7,
  });
  const flangeSteel = new THREE.MeshStandardMaterial({
    name: 'FlangeSteel',
    color: 0x30353b,
    roughness: 0.42,
    metalness: 0.76,
    envMapIntensity: 0.82,
  });
  const darkAnodized = new THREE.MeshStandardMaterial({
    name: 'DarkAnodized',
    color: 0x1f2328,
    roughness: 0.46,
    metalness: 0.62,
    envMapIntensity: 0.7,
  });
  const slotDarkMat = new THREE.MeshStandardMaterial({
    name: 'SlotRecess',
    color: 0x07090b,
    roughness: 0.9,
    metalness: 0.1,
    envMapIntensity: 0.15,
  });
  const rubberMatBase = new THREE.MeshStandardMaterial({
    name: 'BlackRubber',
    color: 0x15171a,
    roughness: 0.9,
    metalness: 0.0,
    envMapIntensity: 0.3,
  });
  const cableMat = new THREE.MeshStandardMaterial({
    name: 'CableRubber',
    color: 0x1a1c1e,
    roughness: 0.72,
    metalness: 0.05,
    envMapIntensity: 0.4,
  });
  const conduitMat = new THREE.MeshStandardMaterial({
    name: 'GalvanizedConduit',
    color: 0x8d9194,
    roughness: 0.42,
    metalness: 0.72,
    envMapIntensity: 0.8,
  });
  const boxPaintMat = new THREE.MeshStandardMaterial({
    name: 'PowerBoxPaint',
    color: 0x252a30,
    roughness: 0.52,
    metalness: 0.45,
    envMapIntensity: 0.65,
  });
  const boxCoverMat = new THREE.MeshStandardMaterial({
    name: 'PowerBoxCover',
    color: 0x343b44,
    roughness: 0.4,
    metalness: 0.68,
    envMapIntensity: 0.85,
  });
  const ledCyanMat = new THREE.MeshStandardMaterial({
    name: 'LedCyan',
    color: 0x0b1418,
    roughness: 0.25,
    metalness: 0.1,
    emissive: 0x59e3ff,
    emissiveIntensity: 2.2,
  });
  const ledAmberMat = new THREE.MeshStandardMaterial({
    name: 'LedAmber',
    color: 0x181008,
    roughness: 0.25,
    metalness: 0.1,
    emissive: 0xffab45,
    emissiveIntensity: 1.6,
  });
  const junctionBoxMat = new THREE.MeshStandardMaterial({
    name: 'JunctionBoxEnamel',
    color: 0x9fa19e,
    roughness: 0.46,
    metalness: 0.42,
    envMapIntensity: 0.65,
  });
  const matBorderMat = new THREE.MeshStandardMaterial({
    name: 'ServiceMatBorder',
    color: 0x2c3136,
    roughness: 0.7,
    metalness: 0.04,
    envMapIntensity: 0.42,
  });

  // Soft baked contact-occlusion cards (grounding under the mat and gantry foot).
  const contactEllipseTex = registerTexture(new THREE.CanvasTexture(buildContactShadowTexture('ellipse')));
  setTextureOptions(contactEllipseTex, { srgb: true, anisotropy });
  contactEllipseTex.name = 'ContactShadowEllipse';
  const contactRectTex = registerTexture(new THREE.CanvasTexture(buildContactShadowTexture('roundedRect')));
  setTextureOptions(contactRectTex, { srgb: true, anisotropy });
  contactRectTex.name = 'ContactShadowRoundedRect';

  const makeContactMaterial = (map, opacity = 0.55) =>
    new THREE.MeshBasicMaterial({
      name: 'ContactShadowCard',
      map,
      transparent: true,
      opacity,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
      toneMapped: false,
    });
  const footContactMat = makeContactMaterial(contactEllipseTex, 0.62);
  const matContactMat = makeContactMaterial(contactRectTex, 0.66);

  const addContactCard = (parent, { x, z, w, d, y = 0.0012, material, name = 'ContactOcclusion' }) => {
    const card = new THREE.Mesh(new THREE.PlaneGeometry(w, d), material);
    card.name = name;
    card.rotation.x = -Math.PI / 2;
    card.position.set(x, y, z);
    card.castShadow = false;
    card.receiveShadow = false;
    card.renderOrder = 1;
    parent.add(card);
    return card;
  };

  /* --------------------------------- Table -------------------------------- */

  const tableGroup = new THREE.Group();
  tableGroup.name = 'Table';
  group.add(tableGroup);

  const tableW = table.xMax - table.xMin;
  const tableD = table.zMax - table.zMin;
  const tableCx = (table.xMin + table.xMax) / 2;
  const tableCz = (table.zMin + table.zMax) / 2;

  const tabletop = new THREE.Mesh(new THREE.PlaneGeometry(tableW, tableD, 1, 1), tabletopMat);
  tabletop.name = 'TabletopSurface';
  tabletop.rotation.x = -Math.PI / 2;
  tabletop.position.set(tableCx, 0, tableCz);
  tabletop.receiveShadow = true;
  tabletop.castShadow = false;
  tableGroup.add(tabletop);

  // Edge banding humours the slight clearcoat edge reflection if the camera ever sees it.
  const bandH = 0.014;
  const bandT = 0.008;
  const frontBand = new THREE.Mesh(new THREE.BoxGeometry(tableW, bandH, bandT), tableEdgeMat);
  frontBand.position.set(tableCx, -bandH / 2 + 0.0002, table.zMax - bandT / 2);
  frontBand.castShadow = true;
  frontBand.receiveShadow = true;
  tableGroup.add(frontBand);
  const backBand = new THREE.Mesh(new THREE.BoxGeometry(tableW, bandH, bandT), tableEdgeMat);
  backBand.position.set(tableCx, -bandH / 2 + 0.0002, table.zMin + bandT / 2);
  backBand.receiveShadow = true;
  tableGroup.add(backBand);
  const leftBand = new THREE.Mesh(new THREE.BoxGeometry(bandT, bandH, tableD - bandT * 2), tableEdgeMat);
  leftBand.position.set(table.xMin + bandT / 2, -bandH / 2 + 0.0002, tableCz);
  leftBand.castShadow = true;
  leftBand.receiveShadow = true;
  tableGroup.add(leftBand);
  const rightBand = new THREE.Mesh(new THREE.BoxGeometry(bandT, bandH, tableD - bandT * 2), tableEdgeMat);
  rightBand.position.set(table.xMax - bandT / 2, -bandH / 2 + 0.0002, tableCz);
  rightBand.castShadow = true;
  rightBand.receiveShadow = true;
  tableGroup.add(rightBand);

  // Slab body below the edge band.
  const slabH = table.thickness - bandH;
  const slab = new THREE.Mesh(new THREE.BoxGeometry(tableW - 0.014, slabH, tableD - 0.014), tableSlabMat);
  slab.name = 'TableSlab';
  slab.position.set(tableCx, -bandH - slabH / 2, tableCz);
  slab.castShadow = true;
  slab.receiveShadow = true;
  tableGroup.add(slab);

  // Apron rails + legs (out of the hero frame, present for wider moves).
  const apronH = 0.085;
  const apronY = -table.thickness - apronH / 2 - 0.004;
  const frontApron = new THREE.Mesh(new THREE.BoxGeometry(tableW - 0.46, apronH, 0.036), underMat);
  frontApron.position.set(tableCx, apronY, table.zMax - 0.22);
  frontApron.castShadow = true;
  tableGroup.add(frontApron);
  const backApron = new THREE.Mesh(new THREE.BoxGeometry(tableW - 0.46, apronH, 0.036), underMat);
  backApron.position.set(tableCx, apronY, table.zMin + 0.22);
  backApron.castShadow = true;
  tableGroup.add(backApron);
  for (const sx of [-1, 1]) {
    const sideApron = new THREE.Mesh(new THREE.BoxGeometry(0.036, apronH, tableD - 0.52), underMat);
    sideApron.position.set(tableCx + sx * (tableW / 2 - 0.22), apronY, tableCz);
    sideApron.castShadow = true;
    tableGroup.add(sideApron);
  }
  const legH = 0.82;
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const leg = new THREE.Mesh(new THREE.BoxGeometry(0.07, legH, 0.07), underMat);
      leg.position.set(tableCx + sx * (tableW / 2 - 0.24), -table.thickness - 0.055 - legH / 2, tableCz + sz * (tableD / 2 - 0.25));
      leg.castShadow = true;
      tableGroup.add(leg);
      const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.036, 0.042, 0.022, 16), darkAnodized);
      foot.position.set(leg.position.x, leg.position.y - legH / 2 - 0.01, leg.position.z);
      tableGroup.add(foot);
    }
  }

  // Rear sill: closes the 3.6 cm gap between tabletop edge and skirting.
  const sillDepth = 0.05;
  const sill = new THREE.Mesh(new THREE.BoxGeometry(tableW + 0.02, 0.014, sillDepth), sillMat);
  sill.name = 'RearSill';
  sill.position.set(tableCx, -0.003, table.zMin - sillDepth / 2 + 0.004);
  sill.castShadow = true;
  sill.receiveShadow = true;
  tableGroup.add(sill);

  /* ---------------------------------- Wall -------------------------------- */

  const wallGroup = new THREE.Group();
  wallGroup.name = 'Wall';
  group.add(wallGroup);

  const wallPlane = new THREE.Mesh(new THREE.PlaneGeometry(wallW, wallH, 1, 1), wallMat);
  wallPlane.name = 'WallPlasterSurface';
  wallPlane.position.set(wallCenterX, wallH / 2, wallZ);
  wallPlane.receiveShadow = true;
  wallPlane.castShadow = false;
  wallGroup.add(wallPlane);

  const crown = new THREE.Mesh(new THREE.BoxGeometry(wallW, 0.06, 0.05), wallCrownMat);
  crown.name = 'WallCrown';
  crown.position.set(wallCenterX, wallH - 0.03, wallZ + 0.025);
  crown.receiveShadow = true;
  wallGroup.add(crown);

  /* ------------------------------- Baseboard ------------------------------ */

  const baseboardGroup = new THREE.Group();
  baseboardGroup.name = 'OakBaseboard';
  group.add(baseboardGroup);

  const boardThickness = 0.024;
  const boardBottom = 0.006;
  const boardTop = 0.158;
  const boardZ = wallZ + boardThickness / 2; // back face kisses the wall

  const board = new THREE.Mesh(new THREE.BoxGeometry(wallW, boardTop - boardBottom, boardThickness), woodMat);
  board.name = 'BaseboardBoard';
  board.position.set(wallCenterX, (boardTop + boardBottom) / 2, boardZ);
  board.castShadow = true;
  board.receiveShadow = true;
  baseboardGroup.add(board);

  // Rounded top cap/nosing, slightly proud of the board face.
  const capH = 0.011;
  const capD = 0.031;
  const capGeo = roundedPlateGeometry(capD, capH, wallW, 0.0042, 0.0008, 5);
  capGeo.rotateY(Math.PI / 2);
  const cap = new THREE.Mesh(capGeo, woodCapMat);
  cap.name = 'BaseboardTopCap';
  cap.position.set(wallCenterX, 0.1602, wallZ + capD / 2);
  cap.castShadow = true;
  cap.receiveShadow = true;
  baseboardGroup.add(cap);

  // Recessed dark reveal along the foot.
  const reveal = new THREE.Mesh(new THREE.BoxGeometry(wallW, 0.007, 0.012), woodGapMat);
  reveal.name = 'BaseboardShadowReveal';
  reveal.position.set(wallCenterX, 0.0032, boardZ - 0.002);
  reveal.receiveShadow = true;
  baseboardGroup.add(reveal);

  /* -------------------------------- Gantry -------------------------------- */

  const gantryGroup = new THREE.Group();
  gantryGroup.name = 'Gantry';
  group.add(gantryGroup);

  const addMesh = (parent, geometry, material, { cast = true, receive = true, name = '' } = {}) => {
    const mesh = new THREE.Mesh(geometry, material);
    if (name) mesh.name = name;
    mesh.castShadow = cast;
    mesh.receiveShadow = receive;
    parent.add(mesh);
    return mesh;
  };
  const addBox = (parent, size, position, material, opts = {}) => {
    const mesh = addMesh(parent, new THREE.BoxGeometry(size[0], size[1], size[2]), material, opts);
    mesh.position.set(position[0], position[1], position[2]);
    return mesh;
  };

  /**
   * Bolt group whose local +Z points out of the mounting surface, origin at that surface.
   * Options: radius, height, washerRadius, washerThickness, socketRadius.
   */
  const makeBolt = (parent, { x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0, radius = 0.0095, height = 0.0068, washerRadius = 0.0135, washerThickness = 0.0024, socketRadius = radius * 0.4 } = {}) => {
    const bolt = new THREE.Group();
    bolt.position.set(x, y, z);
    bolt.rotation.set(rx, ry, rz);

    let stack = 0;
    if (washerRadius > 0 && washerThickness > 0) {
      const washer = new THREE.Mesh(new THREE.CylinderGeometry(washerRadius, washerRadius, washerThickness, 18), aluminumBright);
      washer.rotation.x = Math.PI / 2;
      washer.position.z = washerThickness / 2;
      washer.castShadow = true;
      washer.receiveShadow = true;
      bolt.add(washer);
      stack += washerThickness;
    }

    const head = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.84, radius, height, 6, 1), boltZinc);
    head.rotation.x = Math.PI / 2;
    head.rotation.z = Math.PI / 6;
    head.position.z = stack + height / 2;
    head.castShadow = true;
    head.receiveShadow = true;
    bolt.add(head);

    const socket = new THREE.Mesh(new THREE.CylinderGeometry(socketRadius, socketRadius, 0.0007, 12), slotDarkMat);
    socket.rotation.x = Math.PI / 2;
    socket.position.z = stack + height + 0.00015;
    socket.castShadow = false;
    socket.receiveShadow = false;
    bolt.add(socket);

    parent.add(bolt);
    return bolt;
  };

  // Material metalness needs an env map to shine; even if the host scene has none,
  // a little diffuse floor keeps the aluminum from going black.
  aluminum.color.set(0xc3c9ce);

  const postSize = 0.04;
  const postX = 0;
  const postZ = -0.53;
  const postBottom = 0.018;
  const postTop = 1.85;
  const postLength = postTop - postBottom;
  const postY = (postTop + postBottom) / 2;

  // -- Foot: contact occlusion, rubber isolator, rounded aluminium base plate, six-sided bolts, cast shoe.
  addContactCard(gantryGroup, { x: 0, z: -0.478, w: 0.39, d: 0.29, material: footContactMat, name: 'FootContactOcclusion' });
  addBox(gantryGroup, [0.234, 0.004, 0.152], [0, 0.002, -0.4785], rubberMatBase, { name: 'FootRubberIsolator', cast: false });

  const basePlateGeo = roundedPlateGeometry(0.24, 0.16, 0.016, 0.018, 0.0025);
  basePlateGeo.rotateX(-Math.PI / 2); // now flat on XZ, thickness along Y
  const basePlate = addMesh(gantryGroup, basePlateGeo, aluminum, { name: 'FootBasePlate' });
  basePlate.position.set(0, 0.012, -0.48); // front edge = -0.40

  // Four base plate bolts (local +Z -> +Y with rx = -90deg)
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      makeBolt(gantryGroup, {
        x: sx * 0.097, y: 0.020, z: -0.48 + sz * 0.052,
        rx: -Math.PI / 2, radius: 0.011, height: 0.0075, washerRadius: 0.0155, socketRadius: 0.0045,
      });
    }
  }

  // Post
  const post = addMesh(gantryGroup, tSlotGeometry(postLength, 'y', postSize), aluminum, { name: 'GantryPost' });
  post.position.set(postX, postY, postZ);
  // Black cavity cores so the T-slots read as deep dark lines from the front.
  const slotInset = 0.0132;
  const coreW = 0.0108;
  const coreT = 0.001;
  addBox(gantryGroup, [coreW, postLength - 0.02, coreT], [postX, postY, postZ + slotInset], slotDarkMat, { cast: false, receive: false, name: 'PostSlotCoreFront' });
  addBox(gantryGroup, [coreW, postLength - 0.02, coreT], [postX, postY, postZ - slotInset], slotDarkMat, { cast: false, receive: false });
  addBox(gantryGroup, [coreT, postLength - 0.02, coreW], [postX + slotInset, postY, postZ], slotDarkMat, { cast: false, receive: false });
  addBox(gantryGroup, [coreT, postLength - 0.02, coreW], [postX - slotInset, postY, postZ], slotDarkMat, { cast: false, receive: false });

  // Top end cap
  const postCapGeo = roundedPlateGeometry(0.046, 0.046, 0.014, 0.008, 0.002);
  postCapGeo.rotateX(-Math.PI / 2);
  const postCap = addMesh(gantryGroup, postCapGeo, darkAnodized, { name: 'PostTopCap' });
  postCap.position.set(postX, postTop + 0.006, postZ);

  // Machined collar around post base.
  const collarGeo = roundedPlateGeometry(0.072, 0.072, 0.026, 0.011, 0.002);
  collarGeo.rotateX(-Math.PI / 2);
  const collar = addMesh(gantryGroup, collarGeo, aluminumSatin, { name: 'PostBaseCollar' });
  collar.position.set(postX, 0.033, postZ);
  for (const sx of [-1, 1]) {
    makeBolt(gantryGroup, {
      x: sx * 0.028, y: 0.033, z: -0.53 + 0.036,
      radius: 0.0042, height: 0.0035, washerRadius: 0.0058, washerThickness: 0.0012, socketRadius: 0.0018,
    });
  }

  // Shoe profile in XY: a small cast trapezoid wrapping the front-bottom of the post.
  {
    const trap = new THREE.Shape();
    trap.moveTo(-0.021, 0.088);
    trap.lineTo(0.021, 0.088);
    trap.lineTo(0.054, 0.016);
    trap.quadraticCurveTo(0.058, 0.002, 0.046, 0.0);
    trap.lineTo(-0.046, 0.0);
    trap.quadraticCurveTo(-0.058, 0.002, -0.054, 0.016);
    trap.closePath();
    const shoeGeo = new THREE.ExtrudeGeometry(trap, { depth: 0.016, bevelEnabled: true, bevelThickness: 0.0015, bevelSize: 0.0015, bevelSegments: 2, curveSegments: 4 });
    const shoe = addMesh(gantryGroup, shoeGeo, graphiteCast, { name: 'PostBaseShoe' });
    // Extrusion +Z: back at z = 0, front at z = 0.016 (+bevel). Sit it right on the plate.
    shoe.position.set(0, 0.0205, -0.514);
    // Small bright fasteners through the shoe, facing the camera.
    for (const sx of [-1, 1]) {
      makeBolt(gantryGroup, {
        x: sx * 0.034, y: 0.030, z: -0.514 + 0.016 + 0.0015,
        radius: 0.0052, height: 0.0042, washerRadius: 0.0072, washerThickness: 0.0014, socketRadius: 0.0022,
      });
    }
  }

  // -- Horizontal 4040 beam at mount height.
  const beamY = 0.68;
  const beamZ = -0.49;
  const beamLength = 1.12; // x from -0.56 .. +0.56
  const beam = addMesh(gantryGroup, tSlotGeometry(beamLength, 'x', postSize), aluminum, { name: 'GantryCrossBeam' });
  beam.position.set(0, beamY, beamZ);

  // Slot cores: front/back + top/bottom.
  addBox(gantryGroup, [beamLength - 0.01, coreW, coreT], [0, beamY, beamZ + slotInset], slotDarkMat, { cast: false, receive: false, name: 'BeamSlotCoreFront' });
  addBox(gantryGroup, [beamLength - 0.01, coreW, coreT], [0, beamY, beamZ - slotInset], slotDarkMat, { cast: false, receive: false });
  addBox(gantryGroup, [beamLength - 0.01, coreT, coreW], [0, beamY + slotInset, beamZ], slotDarkMat, { cast: false, receive: false });
  addBox(gantryGroup, [beamLength - 0.01, coreT, coreW], [0, beamY - slotInset, beamZ], slotDarkMat, { cast: false, receive: false });

  // Dark rounded end caps.
  for (const sx of [-1, 1]) {
    const capGeoEnd = roundedPlateGeometry(0.043, 0.043, 0.012, 0.008, 0.0018);
    const end = addMesh(gantryGroup, capGeoEnd, darkAnodized, { name: sx < 0 ? 'BeamEndCapL' : 'BeamEndCapR' });
    end.rotation.y = sx > 0 ? Math.PI / 2 : -Math.PI / 2;
    end.position.set(sx * (beamLength / 2 + 0.005), beamY, beamZ);
    // end-cap cover screw facing outward (+/-X)
    makeBolt(gantryGroup, {
      x: sx * (beamLength / 2 + 0.0115), y: beamY, z: beamZ,
      ry: sx > 0 ? Math.PI / 2 : -Math.PI / 2,
      radius: 0.0075, height: 0.0045, washerRadius: 0.0, washerThickness: 0.0, socketRadius: 0.003,
    });
  }

  // -- Centre carriage: tall satin plate bolted to the post, plus dark cast T-clamp over the beam.
  const carriageGeo = roundedPlateGeometry(0.105, 0.27, 0.016, 0.022, 0.002);
  const carriage = addMesh(gantryGroup, carriageGeo, aluminumSatin, { name: 'CentreCarriagePlate' });
  carriage.position.set(0, beamY, -0.503); // front face ~ -0.495, back kisses post front
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      makeBolt(gantryGroup, {
        x: sx * 0.032, y: beamY + sy * 0.097, z: -0.4949,
        radius: 0.0082, height: 0.0055, washerRadius: 0.0115, washerThickness: 0.002, socketRadius: 0.0034,
      });
    }
  }

  const clampGeo = roundedPlateGeometry(0.134, 0.112, 0.026, 0.018, 0.003);
  const clamp = addMesh(gantryGroup, clampGeo, graphiteCast, { name: 'BeamCentreClamp' });
  clamp.position.set(0, beamY, -0.457); // back touches beam front (-0.47), front at -0.444
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      makeBolt(gantryGroup, {
        x: sx * 0.043, y: beamY + sy * 0.034, z: -0.4439,
        radius: 0.0084, height: 0.0056, washerRadius: 0.0118, washerThickness: 0.002, socketRadius: 0.0035,
      });
    }
  }
  // A small raised centre boss on the clamp for a hint of cast geometry.
  {
    const bossGeo = roundedPlateGeometry(0.038, 0.038, 0.01, 0.01, 0.0018);
    const boss = addMesh(gantryGroup, bossGeo, graphiteCast, { name: 'ClampBoss' });
    boss.position.set(0, beamY, -0.4415); // front ~ -0.4365
    makeBolt(gantryGroup, {
      x: 0, y: beamY, z: -0.4364,
      radius: 0.0074, height: 0.005, washerRadius: 0.0102, washerThickness: 0.0018, socketRadius: 0.003,
    });
  }

  // -- Two arm mounting flanges at ARM.mounts, supported by satin spacers off the beam.
  const flangeW = 0.18;
  const flangeH = 0.16;
  const flangeD = 0.018;
  const flangeZ = -0.435; // front face -0.426, back face -0.444
  const flangeFrontZ = flangeZ + flangeD / 2;
  const mountPositions = [
    { side: 'L', x: ARM.mounts.L[0], y: ARM.mounts.L[1] },
    { side: 'R', x: ARM.mounts.R[0], y: ARM.mounts.R[1] },
  ];

  for (const mount of mountPositions) {
    const { x, y } = mount;

    // Spacer block bridging beam front (-0.470) and flange back (-0.444).
    const spacerGeo = roundedPlateGeometry(0.094, 0.094, 0.027, 0.015, 0.0022);
    const spacer = addMesh(gantryGroup, spacerGeo, aluminumSatin, { name: `ArmSpacer${mount.side}` });
    spacer.position.set(x, y, -0.4565); // z -0.470 .. -0.443

    // Dark steel flange plate.
    const flangeGeo = roundedPlateGeometry(flangeW, flangeH, flangeD, 0.022, 0.0024);
    const flange = addMesh(gantryGroup, flangeGeo, flangeSteel, { name: `ArmFlange${mount.side}` });
    flange.position.set(x, y, flangeZ);

    // Thin machined aluminium register ring on the flange face (flush with the mount plane).
    const ringGeo = new THREE.CylinderGeometry(0.04, 0.04, 0.006, 40, 1, false);
    ringGeo.rotateX(Math.PI / 2);
    const ring = addMesh(gantryGroup, ringGeo, aluminumBright, { name: `ArmRegisterRing${mount.side}` });
    ring.position.set(x, y, flangeFrontZ + 0.003); // front at flangeFrontZ + 0.006 = -0.420 = mount z
    // Dark bore in the ring centre so the collar reads as seated on a machined seat.
    const boreGeo = new THREE.CylinderGeometry(0.028, 0.028, 0.001, 32);
    boreGeo.rotateX(Math.PI / 2);
    const bore = addMesh(gantryGroup, boreGeo, slotDarkMat, { name: `ArmRegisterBore${mount.side}`, cast: false, receive: false });
    bore.position.set(x, y, flangeFrontZ + 0.0062);

    // Four corner hex bolts with washers.
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        makeBolt(gantryGroup, {
          x: x + sx * 0.0665, y: y + sy * 0.0565, z: flangeFrontZ,
          radius: 0.0096, height: 0.007, washerRadius: 0.0132, washerThickness: 0.0024, socketRadius: 0.004,
        });
      }
    }

    // Tiny dowel pins on the vertical centreline for mechanical credibility.
    for (const sy of [-1, 1]) {
      const pin = addMesh(gantryGroup, new THREE.CylinderGeometry(0.0042, 0.0042, 0.007, 12), aluminumBright, { name: `FlangeDowel${mount.side}` });
      pin.geometry.rotateX(Math.PI / 2);
      pin.position.set(x, y + sy * 0.0715, flangeFrontZ + 0.0025);
    }
  }

  // -- Power / control box low on the post with status LEDs.
  const boxY = 0.36;
  const boxFrontZ = -0.426;
  const powerBoxGeo = roundedPlateGeometry(0.116, 0.138, 0.086, 0.014, 0.0035);
  const powerBox = addMesh(gantryGroup, powerBoxGeo, boxPaintMat, { name: 'GantryPowerBox' });
  powerBox.position.set(0, boxY, boxFrontZ - 0.086 / 2); // back ~ -0.512 (bites into post front -0.51)

  const coverGeo = roundedPlateGeometry(0.102, 0.122, 0.008, 0.01, 0.0015);
  const cover = addMesh(gantryGroup, coverGeo, boxCoverMat, { name: 'PowerBoxCover' });
  cover.position.set(0, boxY - 0.002, boxFrontZ + 0.0025);
  const coverFrontZ = boxFrontZ + 0.0025 + 0.004; // -0.4195

  // Top brushed trim strip on the cover.
  addBox(gantryGroup, [0.088, 0.004, 0.0022], [0, boxY + 0.049, coverFrontZ + 0.0008], aluminumSatin, { name: 'PowerBoxTrim', cast: false });

  // Four cover screws.
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      makeBolt(gantryGroup, {
        x: sx * 0.041, y: boxY - 0.002 + sy * 0.047, z: coverFrontZ,
        radius: 0.004, height: 0.0032, washerRadius: 0.0056, washerThickness: 0.001, socketRadius: 0.0016,
      });
    }
  }

  // LEDs (cyan running, amber power-good).
  const makeLed = (x, y, lensMat, name, bezelR, lensR) => {
    const bezel = addMesh(gantryGroup, new THREE.CylinderGeometry(bezelR, bezelR, 0.004, 24), darkAnodized, { name: `${name}Bezel`, cast: false });
    bezel.geometry.rotateX(Math.PI / 2);
    bezel.position.set(x, y, coverFrontZ + 0.0008);
    const lens = addMesh(gantryGroup, new THREE.CylinderGeometry(lensR, lensR, 0.0046, 20), lensMat, { name, cast: false, receive: false });
    lens.geometry.rotateX(Math.PI / 2);
    lens.position.set(x, y, coverFrontZ + 0.003);
  };
  makeLed(0.033, boxY + 0.032, ledCyanMat, 'LedCyanStatus', 0.0074, 0.0048);
  makeLed(0.015, boxY + 0.032, ledAmberMat, 'LedAmberStatus', 0.0062, 0.0038);

  // Three recessed ventilation ticks lower-left on the cover.
  for (let i = 0; i < 3; i++) {
    addBox(gantryGroup, [0.026, 0.0024, 0.0012], [-0.027, boxY - 0.032 - i * 0.0065, coverFrontZ + 0.0004], slotDarkMat, { cast: false, receive: false });
  }

  // Cable gland below the box.
  const gland = addMesh(gantryGroup, new THREE.CylinderGeometry(0.0085, 0.0095, 0.016, 14), darkAnodized, { name: 'PowerBoxGland' });
  gland.position.set(0.013, boxY - 0.069 - 0.006, boxFrontZ - 0.043);

  /* ------------------------- Set dressing (optional) ---------------------- */

  let ledPilotLight = null;
  if (dressing) {
    const dressingGroup = new THREE.Group();
    dressingGroup.name = 'SetDressing';
    group.add(dressingGroup);

    // -- Cable from power box to a surface-mounted junction box on the wall.
    const cableCurve = new THREE.CatmullRomCurve3([
      new THREE.Vector3(0.013, boxY - 0.069 - 0.012, boxFrontZ - 0.043),
      new THREE.Vector3(0.018, 0.252, -0.492),
      new THREE.Vector3(0.040, 0.218, -0.535),
      new THREE.Vector3(0.086, 0.197, -0.574),
      new THREE.Vector3(0.142, 0.202, -0.585),
      new THREE.Vector3(0.185, 0.214, -0.588),
    ]);
    const cableGeo = new THREE.TubeGeometry(cableCurve, 44, 0.0052, 8, false);
    addMesh(dressingGroup, cableGeo, cableMat, { name: 'PowerBoxCable' });

    // Junction box sitting just above the oak skirting.
    const jbX = 0.222;
    const jbY = 0.218;
    const jbZ = back + 0.019; // 0.038 deep surface box, back on wall
    const jbGeo = roundedPlateGeometry(0.078, 0.066, 0.038, 0.009, 0.0025);
    const jb = addMesh(dressingGroup, jbGeo, junctionBoxMat, { name: 'WallJunctionBox' });
    jb.position.set(jbX, jbY, jbZ);
    const jbLidGeo = roundedPlateGeometry(0.068, 0.056, 0.008, 0.006, 0.0015);
    const jbLid = addMesh(dressingGroup, jbLidGeo, boxCoverMat, { name: 'WallJunctionBoxLid' });
    jbLid.position.set(jbX, jbY, jbZ + 0.02);
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        makeBolt(dressingGroup, {
          x: jbX + sx * 0.025, y: jbY + sy * 0.019, z: jbZ + 0.0241,
          radius: 0.0032, height: 0.0024, washerRadius: 0.0044, washerThickness: 0.0008, socketRadius: 0.0013,
        });
      }
    }

    // Rigid galvanised conduit continuing along the wall to the right.
    const conduitY = jbY;
    const conduitZ = back + 0.018;
    const conduitStart = jbX + 0.036;
    const conduitEnd = 3.6;
    const conduitLen = conduitEnd - conduitStart;
    const conduit = addMesh(dressingGroup, new THREE.CylinderGeometry(0.0088, 0.0088, conduitLen, 14), conduitMat, { name: 'WallConduit' });
    conduit.rotation.z = Math.PI / 2;
    conduit.position.set((conduitStart + conduitEnd) / 2, conduitY, conduitZ);
    // Conduit saddle clips.
    for (const cx of [0.62, 1.39, 2.16, 2.93, 3.48]) {
      addBox(dressingGroup, [0.02, 0.032, 0.018], [cx, conduitY, back + 0.011], boxCoverMat, { name: 'ConduitClip' });
    }
    // A short vertical drop tucked behind the skirting so the run feels connected.
    const drop = addMesh(dressingGroup, new THREE.CylinderGeometry(0.0075, 0.0075, 0.06, 10), conduitMat, { name: 'WallConduitDrop' });
    drop.position.set(0.62, 0.181, back + 0.012);

    // -- Ribbed rubber service tray at far back-left.
    const matCx = -1.47;
    const matCz = -0.2;
    const matW = 0.43;
    const matD = 0.3;
    addContactCard(dressingGroup, { x: matCx, z: matCz, w: 0.54, d: 0.41, y: 0.0011, material: matContactMat, name: 'MatContactOcclusion' });

    // Dark rubber base slab.
    const matBaseGeo = roundedPlateGeometry(matW, matD, 0.009, 0.028, 0.0024, 6);
    matBaseGeo.rotateX(-Math.PI / 2);
    const matBase = addMesh(dressingGroup, matBaseGeo, rubberMatBase, { name: 'ServiceMatBody' });
    matBase.position.set(matCx, 0.0053, matCz);

    // Raised rounded rim: a rounded-rectangle ring extruded just proud of the body.
    const ringBorderW = 0.028;
    const matRingShape = roundedRectShape(matW, matD, 0.03);
    matRingShape.holes.push(traceRoundedRect(new THREE.Path(), matW - ringBorderW * 2, matD - ringBorderW * 2, 0.016));
    const matRingGeo = new THREE.ExtrudeGeometry(matRingShape, {
      depth: 0.0075,
      bevelEnabled: true,
      bevelThickness: 0.0012,
      bevelSize: 0.0012,
      bevelSegments: 2,
      curveSegments: 6,
      steps: 1,
    });
    matRingGeo.rotateX(-Math.PI / 2);
    const matRing = addMesh(dressingGroup, matRingGeo, matBorderMat, { name: 'ServiceMatRim' });
    matRing.position.set(matCx, 0.0094, matCz);

    // Ribbed inner panel with hand-rolled 0..1 UVs.
    const matCanvasColor = createCanvas(512, 344);
    drawMatCanvas(matCanvasColor, seed, true);
    const matCanvasBump = createCanvas(512, 344);
    drawMatCanvas(matCanvasBump, seed, false);
    const matMap = registerTexture(new THREE.CanvasTexture(matCanvasColor));
    setTextureOptions(matMap, { srgb: true, anisotropy });
    matMap.name = 'ServiceMatAlbedo';
    const matBump = registerTexture(new THREE.CanvasTexture(matCanvasBump));
    setTextureOptions(matBump, { srgb: false, anisotropy });
    matBump.name = 'ServiceMatBump';

    const matTopW = matW - 0.064;
    const matTopD = matD - 0.064;
    const matTopShape = roundedRectShape(matTopW, matTopD, 0.016);
    const matTopGeo = new THREE.ShapeGeometry(matTopShape, 8);
    const pos = matTopGeo.attributes.position;
    const uv = matTopGeo.attributes.uv;
    for (let i = 0; i < pos.count; i++) {
      uv.setXY(i, pos.getX(i) / matTopW + 0.5, pos.getY(i) / matTopD + 0.5);
    }
    uv.needsUpdate = true;
    matTopGeo.rotateX(-Math.PI / 2);
    const matTopMat = new THREE.MeshStandardMaterial({
      name: 'ServiceMatRibbedTop',
      map: matMap,
      bumpMap: matBump,
      bumpScale: 0.85,
      roughness: 0.84,
      metalness: 0.0,
      envMapIntensity: 0.34,
    });
    const matTop = addMesh(dressingGroup, matTopGeo, matTopMat, { name: 'ServiceMatTop', cast: false });
    matTop.position.set(matCx, 0.0103, matCz);
    matTop.receiveShadow = true;

    // Two small spare parts resting in the tray: a machined locating puck and a loose cap screw.
    const puck = addMesh(dressingGroup, new THREE.CylinderGeometry(0.024, 0.024, 0.012, 32), aluminumSatin, { name: 'SpareLocatingPuck' });
    puck.position.set(matCx - 0.072, 0.0103 + 0.006, matCz - 0.018);
    const puckBore = addMesh(dressingGroup, new THREE.CylinderGeometry(0.0085, 0.0085, 0.0125, 20), slotDarkMat, { name: 'SparePuckBore', cast: false });
    puckBore.position.copy(puck.position);
    const looseBolt = new THREE.Group();
    looseBolt.name = 'SpareCapScrew';
    const lbHead = new THREE.Mesh(new THREE.CylinderGeometry(0.0105, 0.0115, 0.007, 6), boltZinc);
    lbHead.castShadow = true;
    lbHead.receiveShadow = true;
    looseBolt.add(lbHead);
    const lbShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0052, 0.0052, 0.034, 12), boltZinc);
    lbShaft.position.y = 0.0205;
    lbShaft.castShadow = true;
    looseBolt.add(lbShaft);
    looseBolt.position.set(matCx + 0.078, 0.0103 + 0.0035, matCz + 0.036);
    looseBolt.rotation.set(Math.PI / 2 - 0.12, 0.25, 0.85);
    dressingGroup.add(looseBolt);

    // Soft cyan pilot glow from the status LEDs.
    ledPilotLight = new THREE.PointLight(0x63e3ff, 0.06, 0.5, 2);
    ledPilotLight.name = 'PilotCyanGlow';
    ledPilotLight.position.set(0.03, boxY + 0.03, coverFrontZ + 0.035);
  }

  /* --------------------------------- Lights ------------------------------- */

  const lights = [];

  const hemi = new THREE.HemisphereLight(0xedf2fa, 0xcfc6ba, 0.27);
  hemi.name = 'SetHemi';
  lights.push(hemi);

  const ambient = new THREE.AmbientLight(0xfff4e6, 0.03);
  ambient.name = 'SetAmbientWarm';
  lights.push(ambient);

  // Helper: keep directional target attached as a child so adding only the light
  // to the scene gives the intended aim point without extra bookkeeping.
  const aimLightAt = (light, targetWorld) => {
    light.add(light.target);
    light.target.position.copy(targetWorld).sub(light.position);
    light.target.updateMatrixWorld();
    return light;
  };

  const keyPos = new THREE.Vector3(-1.8, 3.2, 2.6);
  const key = new THREE.DirectionalLight(0xfff4e6, 2.85);
  key.name = 'SetKey';
  key.position.copy(keyPos);
  aimLightAt(key, new THREE.Vector3(0.0, 0.62, -0.1));
  key.castShadow = true;
  key.shadow.mapSize.set(shadowMapSize, shadowMapSize);
  key.shadow.camera.left = -2.35;
  key.shadow.camera.right = 2.35;
  key.shadow.camera.top = 2.55;
  key.shadow.camera.bottom = -2.35;
  key.shadow.camera.near = 0.5;
  key.shadow.camera.far = 11.5;
  key.shadow.bias = -0.00025;
  key.shadow.normalBias = 0.018;
  key.shadow.radius = 2.4;
  key.shadow.camera.updateProjectionMatrix();
  lights.push(key);

  const fill = new THREE.DirectionalLight(0xd8e5ff, 0.46);
  fill.name = 'SetFill';
  fill.position.set(2.7, 2.0, 2.35);
  aimLightAt(fill, new THREE.Vector3(0.0, 0.52, 0.05));
  fill.castShadow = false;
  lights.push(fill);

  const rim = new THREE.DirectionalLight(0xe2ecff, 0.44);
  rim.name = 'SetRim';
  rim.position.set(2.55, 2.85, -0.2);
  aimLightAt(rim, new THREE.Vector3(-0.15, 0.72, 0.05));
  rim.castShadow = false;
  lights.push(rim);

  if (ledPilotLight) lights.push(ledPilotLight);

  /* ------------------------- Background, tick, dispose -------------------- */

  const background = new THREE.Color(SCENE.background ?? 0x9da1a6);
  background.name = 'EnvironmentBackground';

  const baseCyanEmissive = ledCyanMat.emissiveIntensity;
  const baseAmberEmissive = ledAmberMat.emissiveIntensity;
  const basePilot = ledPilotLight ? ledPilotLight.intensity : 0;

  function tick(time = 0) {
    // Understated instrument LEDs: a slow cyan breath and an amber heartbeat.
    const cyan = 0.5 + 0.5 * Math.sin(time * 1.9);
    const amber = 0.5 + 0.5 * Math.sin(time * 1.15 + 1.3);
    ledCyanMat.emissiveIntensity = baseCyanEmissive * (0.9 + 0.16 * cyan);
    ledAmberMat.emissiveIntensity = baseAmberEmissive * (0.86 + 0.2 * amber);
    if (ledPilotLight) ledPilotLight.intensity = basePilot * (0.88 + 0.14 * cyan);
  }

  let disposed = false;
  function dispose() {
    if (disposed) return;
    disposed = true;
    const geos = new Set();
    const mats = new Set();
    group.traverse((obj) => {
      if (obj.geometry) geos.add(obj.geometry);
      if (obj.material) {
        if (Array.isArray(obj.material)) obj.material.forEach((m) => mats.add(m));
        else mats.add(obj.material);
      }
    });
    geos.forEach((g) => g.dispose());
    mats.forEach((m) => m.dispose());
    ownedTextures.forEach((t) => t.dispose());
    group.clear();
  }

  return { group, lights, background, dispose, tick };
}
