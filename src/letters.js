// Flat, photoreal painted-metal letter tiles lying on the workbench.
// Glyph "up" points toward -Z; top face is +Y. Origin is the tile's centre.
import * as THREE from 'three';
import { FontLoader } from 'three/addons/loaders/FontLoader.js';
import { TextGeometry } from 'three/addons/geometries/TextGeometry.js';
import { LETTER, COLORS } from './config.js';

const FONT_URL = '/assets/fonts/Poppins-ExtraBold.typeface.json';

function seeded(seed) {
  let a = seed >>> 0;
  return () => {
    a |= 0; a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// Fine orange-peel / brushed-enamel variation for roughness + bump. Subtle at
// video distance; stops paint from shading like flat vector colour.
function buildPaintMaps() {
  const S = 256;
  const c = document.createElement('canvas'); c.width = S; c.height = S;
  const g = c.getContext('2d');
  const img = g.createImageData(S, S);
  const rnd = seeded(1234567);
  for (let y = 0; y < S; y++) {
    for (let x = 0; x < S; x++) {
      const i = (y * S + x) * 4;
      // Slow orange-peel + fine directional brushing streaks along glyph x.
      const peel = Math.sin(x * 0.11 + Math.sin(y * 0.07) * 2.0) * 0.5 + Math.sin(y * 0.17 + x * 0.03) * 0.5;
      const streak = (rnd() - 0.5) * 0.45 + Math.sin(y * 0.9 + rnd() * 0.1) * 0.08;
      const v = Math.min(255, Math.max(0, 226 + peel * 8 + streak * 22));
      img.data[i] = v; img.data[i + 1] = v; img.data[i + 2] = v; img.data[i + 3] = 255;
    }
  }
  g.putImageData(img, 0, 0);
  // A few hairline scuffs with wear cause (dusty bench handling).
  g.globalAlpha = 0.10; g.strokeStyle = '#ffffff'; g.lineWidth = 0.7;
  for (let k = 0; k < 8; k++) {
    const x0 = rnd() * S, y0 = rnd() * S, len = 14 + rnd() * 60, ang = (rnd() - 0.5) * 0.8 + (rnd() > 0.5 ? 0 : Math.PI / 2);
    g.beginPath(); g.moveTo(x0, y0); g.lineTo(x0 + Math.cos(ang) * len, y0 + Math.sin(ang) * len); g.stroke();
  }
  g.globalAlpha = 1;
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.colorSpace = THREE.NoColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function makeMaterials(roughMap) {
  const mk = (hex, sideMul) => {
    const c = new THREE.Color(hex);
    const main = new THREE.MeshPhysicalMaterial({
      color: c,
      roughness: 0.38,
      metalness: 0.05,          // enamel over steel: mostly dielectric paint
      clearcoat: 0.28,
      clearcoatRoughness: 0.22,
      reflectivity: 0.4,
      envMapIntensity: 0.85,
      roughnessMap: roughMap,
      clearcoatRoughnessMap: roughMap,
    });
    const side = new THREE.MeshPhysicalMaterial({
      color: c.clone().multiplyScalar(sideMul),
      roughness: 0.46,
      metalness: 0.15,
      clearcoat: 0.12,
      clearcoatRoughness: 0.35,
      envMapIntensity: 0.7,
    });
    return { main, side };
  };
  return {
    blue: mk(COLORS.blue, 0.62),
    yellow: mk(COLORS.yellow, 0.68),
  };
}

// Rounded flat disc for the period, axis +Y, centre at origin.
function makeDotGeometry() {
  const rx = LETTER.dotWidth / 2;
  const rz = LETTER.dotDepth / 2;
  const half = LETTER.thickness / 2;
  const e = Math.min(0.0024, LETTER.thickness * 0.3);
  const pts = [];
  pts.push(new THREE.Vector2(0, -half));
  pts.push(new THREE.Vector2(rx - e, -half));
  for (let i = 1; i <= 6; i++) {
    const a = -Math.PI / 2 + (i / 6) * (Math.PI / 2);
    pts.push(new THREE.Vector2(rx - e + e * Math.cos(a), -half + e + e * Math.sin(a)));
  }
  for (let i = 1; i <= 6; i++) {
    const a = (i / 6) * (Math.PI / 2);
    pts.push(new THREE.Vector2(rx - e + e * Math.cos(a), half - e + e * Math.sin(a)));
  }
  pts.push(new THREE.Vector2(0, half));
  const geo = new THREE.LatheGeometry(pts, 96);
  geo.scale(1, 1, rz / rx);
  geo.computeVertexNormals();
  return geo;
}

export async function createLetterFactory(options = {}) {
  const loader = new FontLoader();
  const font = await loader.loadAsync(options.fontUrl || FONT_URL);
  const roughMap = buildPaintMaps();
  const materials = makeMaterials(roughMap);
  const geometryCache = new Map();

  function makeTextGeometry(ch, scale = 1) {
    const capUnits = 0.979; // Poppins A/H/N/F cap height at size 1
    const capH = LETTER.capHeight * scale;
    const size = (capH - 2 * LETTER.bevel) / capUnits;
    const geo = new TextGeometry(ch, {
      font,
      size,
      depth: LETTER.depth,
      curveSegments: 16,
      bevelEnabled: true,
      bevelThickness: LETTER.bevel,
      bevelSize: LETTER.bevel,
      bevelOffset: 0,
      bevelSegments: 4,
    });
    geo.computeBoundingBox();
    const bb = geo.boundingBox;
    // Centre horizontally, put the baseline at -capH/2, centre thickness.
    const cx = (bb.min.x + bb.max.x) / 2;
    const cz = (bb.min.z + bb.max.z) / 2;
    geo.translate(-cx, -capH / 2, -cz);
    // Lay flat: glyph X -> X, glyph up (+Y) -> -Z, thickness (+Z) -> +Y.
    geo.rotateX(-Math.PI / 2);
    geo.computeBoundingBox();
    geo.computeVertexNormals();
    return geo;
  }

  function getGeometry(ch, scale = 1, disc = true) {
    const key = `${ch}|${scale.toFixed(4)}|${disc ? 'disc' : 'text'}`;
    if (geometryCache.has(key)) return geometryCache.get(key);
    const geo = (ch === '.' && disc) ? makeDotGeometry() : makeTextGeometry(ch, scale);
    geometryCache.set(key, geo);
    return geo;
  }

  function createTile(letter) {
    const geo = getGeometry(letter.ch, letter.scale || 1, letter.disc !== false);
    const mats = materials[letter.color] || materials.blue;
    let material;
    if (letter.ch === '.') material = mats.main;       // Lathe has one group
    else material = [mats.main, mats.side];            // caps / sides
    const mesh = new THREE.Mesh(geo, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = `letter-${letter.id}`;
    mesh.userData.letterId = letter.id;
    return mesh;
  }

  return { font, materials, createTile, getGeometry };
}
