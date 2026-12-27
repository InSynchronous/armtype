// Extruded Poppins ExtraBold letter tiles for AHSAN.FOO.
import * as THREE from 'three';
import { FontLoader } from 'three/addons/loaders/FontLoader.js';
import { TextGeometry } from 'three/addons/geometries/TextGeometry.js';
import { LETTER, COLORS, GLYPH_METRICS } from './config.js';

const FONT_URL = '/assets/fonts/Poppins-ExtraBold.typeface.json';

function makeMaterials() {
  const mk = (color, sideMul) => {
    const c = new THREE.Color(color);
    const main = new THREE.MeshPhysicalMaterial({
      color: c,
      roughness: 0.33,
      metalness: 0.0,
      clearcoat: 0.22,
      clearcoatRoughness: 0.3,
      reflectivity: 0.35,
      envMapIntensity: 0.52,
    });
    const sideColor = c.clone().multiplyScalar(sideMul);
    const side = new THREE.MeshPhysicalMaterial({
      color: sideColor,
      roughness: 0.36,
      metalness: 0.0,
      clearcoat: 0.15,
      clearcoatRoughness: 0.35,
      envMapIntensity: 0.55,
    });
    return { main, side, cap: main };
  };
  return {
    blue: mk(COLORS.blue, 0.62),
    yellow: mk(COLORS.yellow, 0.68),
  };
}

// Rounded, slightly flattened disc for the period (matches the Poppins dot's aspect).
function makeDotGeometry() {
  const r = LETTER.dotDiameter / 2;         // 0.0318
  const ry = LETTER.dotHeight / 2;          // 0.0282
  const t = LETTER.depth + 2 * LETTER.bevel; // total thickness 0.052
  const e = 0.007;                          // edge round-over
  const half = t / 2;
  // Lathe profile around +Y, then rotate so the disc axis is +Z.
  const pts = [];
  pts.push(new THREE.Vector2(0, -half));
  pts.push(new THREE.Vector2(r - e, -half));
  for (let i = 1; i <= 6; i++) {
    const a = -Math.PI / 2 + (i / 6) * (Math.PI / 2);
    pts.push(new THREE.Vector2(r - e + e * Math.cos(a), -half + e + e * Math.sin(a)));
  }
  for (let i = 1; i <= 6; i++) {
    const a = (i / 6) * (Math.PI / 2);
    pts.push(new THREE.Vector2(r - e + e * Math.cos(a), half - e + e * Math.sin(a)));
  }
  pts.push(new THREE.Vector2(0, half));
  let geo = new THREE.LatheGeometry(pts, 72);
  // Lathe axis = Y. Rotate so axis = Z, then squash Y to the glyph's dot height.
  geo.rotateX(Math.PI / 2);
  geo.scale(1, ry / r, 1);
  geo.computeBoundingBox();
  const c = new THREE.Vector3();
  geo.boundingBox.getCenter(c);
  geo.translate(-c.x, -c.y, -c.z);
  geo.computeVertexNormals();
  return geo;
}

export async function createLetterFactory() {
  const loader = new FontLoader();
  const font = await loader.loadAsync(FONT_URL);
  const materials = makeMaterials();
  const geometryCache = new Map();

  function makeTextGeometry(ch) {
    // Poppins ExtraBold cap height (A, H, N, F) is 0.979 em at size 1.
    // Compensate for the XY bevel expansion so the beveled tile is ~0.20 m tall.
    const capUnits = GLYPH_METRICS[ch].h;
    const size = (LETTER.capHeight - 2 * LETTER.bevel) / capUnits;
    const geo = new TextGeometry(ch, {
      font,
      size,
      depth: LETTER.depth,
      curveSegments: 14,
      bevelEnabled: true,
      bevelThickness: LETTER.bevel,
      bevelSize: LETTER.bevel,
      bevelOffset: 0,
      bevelSegments: 5,
    });
    geo.computeBoundingBox();
    const bb = geo.boundingBox;
    const cx = (bb.min.x + bb.max.x) / 2;
    const cz = (bb.min.z + bb.max.z) / 2;
    // Align the lowest point to the tile's local bottom.
    geo.translate(-cx, -bb.min.y, -cz);
    // Expose local geometry whose origin is bottom-centre; caller offsets by -height/2.
    geo.userData.bottomOrigin = true;
    // Center vertically about the tile centre instead, so mesh transforms use the centre.
    geo.translate(0, -LETTER.capHeight / 2, 0);
    geo.userData.bottomOrigin = false;
    geo.computeVertexNormals();
    return geo;
  }

  function makeDot() {
    const geo = makeDotGeometry();
    geo.userData.bottomOrigin = false;
    return geo;
  }

  function getGeometry(ch) {
    if (geometryCache.has(ch)) return geometryCache.get(ch);
    const geo = ch === '.' ? makeDot() : makeTextGeometry(ch);
    geometryCache.set(ch, geo);
    return geo;
  }

  function createTile(letter) {
    const geo = getGeometry(letter.ch);
    const mats = materials[letter.color] || materials.blue;
    // ExtrudeGeometry has two groups: 0 = caps/bevel, 1 = sides.
    let material;
    if (letter.ch === '.') {
      // LatheGeometry has a single material group.
      material = mats.main;
    } else {
      // ExtrudeGeometry has two groups: 0 = caps/bevel, 1 = sides.
      material = [mats.main, mats.side];
    }
    const mesh = new THREE.Mesh(geo, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = `letter-${letter.id}`;
    mesh.userData.letterId = letter.id;
    return mesh;
  }

  return { font, materials, createTile, getGeometry };
}
