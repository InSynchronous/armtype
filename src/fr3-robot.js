// src/fr3-robot.js
// Franka FR3 arm built from the official franka_description COLLADA visual
// meshes (assets/franka/fr3/link0..7.dae, Apache-2.0) plus a vacuum gripper
// and dress pack. Browser ESM for three@0.187.
//
// Frames:
//   - Each DAE is Z-up (URDF). ColladaLoader rotates Z_UP scenes by -90 deg
//     about X, so the loaded scene root is neutralised and wrapped; geometry
//     stays in URDF frames.
//   - `group` sits at ROBOT.mounts[side] with rotation ROBOT.baseRot (rows),
//     i.e. the URDF base frame in world. Inside it a Z-up chain:
//       link0 -> j1 -> ... -> j7 -> flange -> tool -> tip
//   - Everything on the tool lives in flange-local coordinates (+Z points out
//     of the flange toward the suction target). The cup contact plane is at
//     flange-local z = ROBOT.toolLength (0.095) and nothing on the tool
//     passes beyond it.
//
// API:
//   loadFr3Assets(baseUrl?) -> cached Promise<{ templates, mats, tool, forearm, base }>
//   createFr3Arm(side, options?) -> {
//     group, joints, flange, tip, tool,
//     setPose(q, vacuum), dispose(),
//     triangles, drawCalls, materials, stats,
//     // extensions used by the preview/tests:
//     side, ledRingMaterial, switchLedMaterial, displayMaterial, cupMesh, vacuum
//   }

import * as THREE from 'three';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { FR3_KIN, FR3_FLANGE_Z, ROBOT } from './config.js';

const DEFAULT_BASE_URL = new URL('../assets/franka/fr3/', import.meta.url).href;
const ONE = new THREE.Vector3(1, 1, 1);
const tl = ROBOT.toolLength;
const cupR = (ROBOT.cupDiameter ?? 0.036) / 2;

// ------------------------------------------------------------ materials ----

// DAE material names carry the CAD colour as suffix (…_color_202_209_238).
const DAE_MAT_MAP = {
  color_202_209_238: 'paint',
  color_64_64_64: 'graphite',
  color_0_0_0: 'rubber',
  color_192_192_192: 'aluminum',
  color_255_255_255: 'whiteLabel',
  color_255_66_6: 'orangeLatch',
  color_210_210_239: 'badge',
  color_0_174_255: 'ledBaseBlue',
  color_8_159_255: 'ledWristBlue',
  color_255_0_0: 'ledWristRed',
  color_128_255_128: 'ledWristGreen',
};

function daeMatKey(name = '') {
  for (const suffix of Object.keys(DAE_MAT_MAP)) {
    if (name.endsWith(suffix)) return DAE_MAT_MAP[suffix];
  }
  return null;
}

let sharedMats = null;
function getSharedMaterials() {
  if (sharedMats) return sharedMats;
  const P = (o) => new THREE.MeshPhysicalMaterial(o);
  const S = (o) => new THREE.MeshStandardMaterial(o);
  sharedMats = {
    // --- FR3 link materials --------------------------------------------
    // Warm off-white painted cast links. Clearcoat gives the thin powder-coat sheen.
    paint: P({ name: 'fr3_paint', color: 0xdededa, metalness: 0.05, roughness: 0.42, clearcoat: 0.20, clearcoatRoughness: 0.34, envMapIntensity: 0.9 }),
    // Dark graphite joints: metallic enough to catch rim light, not crushed black.
    graphite: P({ name: 'fr3_graphite', color: 0x2b2f34, metalness: 0.55, roughness: 0.38, clearcoat: 0.12, clearcoatRoughness: 0.4, envMapIntensity: 1.0 }),
    rubber: P({ name: 'fr3_rubber', color: 0x0d0e10, metalness: 0.0, roughness: 0.72, envMapIntensity: 0.6 }),
    aluminum: P({ name: 'fr3_aluminum', color: 0xb9bec5, metalness: 0.95, roughness: 0.30, envMapIntensity: 1.0 }),
    whiteLabel: P({ name: 'fr3_white_logo', color: 0xe7e7e3, metalness: 0.0, roughness: 0.5, envMapIntensity: 0.7 }),
    orangeLatch: P({ name: 'fr3_orange_latch', color: 0xb04a30, metalness: 0.0, roughness: 0.5, clearcoat: 0.15, clearcoatRoughness: 0.5, envMapIntensity: 0.8 }),
    badge: P({ name: 'fr3_badge', color: 0xd5d8db, metalness: 0.6, roughness: 0.34, clearcoat: 0.2, clearcoatRoughness: 0.3, envMapIntensity: 0.9 }),
    ledBaseBlue: P({ name: 'fr3_led_base', color: 0x060f16, emissive: 0x1e8fe0, emissiveIntensity: 0.6, metalness: 0.0, roughness: 0.3, side: THREE.DoubleSide }),
    ledWristBlue: P({ name: 'fr3_led_wrist_blue', color: 0x061018, emissive: 0x2b8fe8, emissiveIntensity: 0.55, metalness: 0.0, roughness: 0.3, side: THREE.DoubleSide }),
    ledWristRed: P({ name: 'fr3_led_wrist_red', color: 0x180605, emissive: 0xff2b1e, emissiveIntensity: 0.5, metalness: 0.0, roughness: 0.3, side: THREE.DoubleSide }),
    ledWristGreen: P({ name: 'fr3_led_wrist_green', color: 0x061408, emissive: 0x3fe06a, emissiveIntensity: 0.5, metalness: 0.0, roughness: 0.3, side: THREE.DoubleSide }),

    // --- tool + dress hardware ----------------------------------------
    blackAnod: P({ name: 'tool_black_anod', color: 0x121416, metalness: 0.55, roughness: 0.42, clearcoat: 0.08, clearcoatRoughness: 0.4, envMapIntensity: 0.8 }),
    bodyAlu: P({ name: 'tool_bead_blast_alu', color: 0xc0c4c9, metalness: 0.92, roughness: 0.36, envMapIntensity: 0.9 }),
    brightAlu: P({ name: 'tool_machined_alu', color: 0xcfd2d6, metalness: 1.0, roughness: 0.24, envMapIntensity: 0.95 }),
    steel: P({ name: 'tool_stainless', color: 0xa9aeb4, metalness: 0.95, roughness: 0.32, envMapIntensity: 0.9 }),
    brass: P({ name: 'tool_nickel_brass', color: 0x9c9079, metalness: 1.0, roughness: 0.36, envMapIntensity: 0.9 }),
    plastic: P({ name: 'tool_black_pom', color: 0x131416, metalness: 0.0, roughness: 0.58, envMapIntensity: 0.45 }),
    releaseBlue: P({ name: 'tool_release_blue', color: 0x37628e, metalness: 0.0, roughness: 0.42, envMapIntensity: 0.6 }),
    darkGlass: P({ name: 'tool_display_glass', color: 0x030405, metalness: 0.0, roughness: 0.16, clearcoat: 0.6, clearcoatRoughness: 0.12, envMapIntensity: 0.35 }),
    buttonGray: P({ name: 'tool_button_gray', color: 0x4a4f55, metalness: 0.0, roughness: 0.5, envMapIntensity: 0.5 }),
    dark: S({ name: 'tool_recess', color: 0x050506, metalness: 0.2, roughness: 0.6, envMapIntensity: 0.4 }),
    cupRubber: P({ name: 'cup_bellows_rubber', color: 0x0c0d0e, metalness: 0.0, roughness: 0.62, clearcoat: 0.06, clearcoatRoughness: 0.65, envMapIntensity: 0.5 }),
    tubeBlack: P({ name: 'tube_pu_black', color: 0x0b0c0d, metalness: 0.0, roughness: 0.52, clearcoat: 0.06, clearcoatRoughness: 0.55, envMapIntensity: 0.55 }),
    tubeBlue: P({ name: 'tube_pu_blue', color: 0x365a80, metalness: 0.0, roughness: 0.55, clearcoat: 0.06, clearcoatRoughness: 0.55, envMapIntensity: 0.55 }),
    copper: P({ name: 'earth_copper', color: 0xb26b40, metalness: 1.0, roughness: 0.42, envMapIntensity: 1.0 }),
    sleeve: P({ name: 'earth_sleeve', color: 0x8b9426, metalness: 0.0, roughness: 0.55, envMapIntensity: 0.6 }),
  };
  return sharedMats;
}

// ------------------------------------------------------ geometry helpers ----

/** Transform a geometry in place: optional uniform/xyz scale, Euler XYZ, dir (+Z -> dir) or explicit origin. */
function xf(geom, { p = [0, 0, 0], r = null, dir = null, s = null } = {}) {
  if (s !== null) {
    if (Array.isArray(s)) geom.scale(s[0], s[1], s[2]); else geom.scale(s, s, s);
  }
  if (dir) {
    const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(dir[0], dir[1], dir[2]).normalize());
    geom.applyMatrix4(new THREE.Matrix4().compose(new THREE.Vector3(p[0], p[1], p[2]), q, ONE));
  } else {
    if (r) { if (r[0]) geom.rotateX(r[0]); if (r[1]) geom.rotateY(r[1]); if (r[2]) geom.rotateZ(r[2]); }
    geom.translate(p[0], p[1], p[2]);
  }
  return geom;
}

/** Surface of revolution about +Z from a closed [r, z] profile (outer side going +z => outward normals). */
function latheZ(profile, seg = 48) {
  const pts = profile.map(([r, z]) => new THREE.Vector2(r, z));
  return new THREE.LatheGeometry(pts, seg).rotateX(Math.PI / 2);
}

/** Rounded box centred at (x, y, z). */
function rbox(w, h, d, x, y, z, radius = 0.0015, seg = 3) {
  const r = Math.min(radius, w * 0.49, h * 0.49, d * 0.49);
  return new RoundedBoxGeometry(w, h, d, seg, r).translate(x, y, z);
}

/** Non-indexed faceted copy (crisp hex flats, etc.). */
function faceted(geom) {
  const g = geom.index ? geom.toNonIndexed() : geom;
  g.computeVertexNormals();
  return g;
}

/** Keep a base-dress geometry on or above the mounting plane (z_urdf = 0). */
function liftAbovePlane(geom, minZ = 0.0003) {
  geom.computeBoundingBox();
  const dz = geom.boundingBox.min.z;
  if (dz < minZ) { geom.translate(0, 0, minZ - dz); geom.computeBoundingBox(); geom.computeBoundingSphere(); }
  return geom;
}

/** Smooth tube through control points (Catmull-Rom). */
function tubeGeom(points, radius, tubularSeg = 64, radialSeg = 10) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(p[0], p[1], p[2])), false, 'centripetal');
  return new THREE.TubeGeometry(curve, tubularSeg, radius, radialSeg, false);
}

/** Collects geometry buckets keyed by material key and merges each into one BufferGeometry. */
class Kit {
  constructor() { this.buckets = new Map(); }
  add(key, geom) {
    let list = this.buckets.get(key);
    if (!list) this.buckets.set(key, (list = []));
    list.push(geom);
    return this;
  }
  build() {
    const out = {};
    for (const [key, list] of this.buckets) out[key] = mergeNormalized(list, key);
    return out;
  }
}

function mergeNormalized(list, key = '') {
  const clean = list.map((src) => {
    const g = src.index ? src.toNonIndexed() : src;
    for (const attr of Object.keys(g.attributes)) {
      if (attr !== 'position' && attr !== 'normal' && attr !== 'uv') g.deleteAttribute(attr);
    }
    if (!g.attributes.normal) g.computeVertexNormals();
    if (!g.attributes.uv) g.setAttribute('uv', new THREE.BufferAttribute(new Float32Array(g.attributes.position.count * 2), 2));
    g.morphAttributes = {};
    return g;
  });
  const merged = clean.length === 1 ? clean[0] : mergeGeometries(clean, false);
  if (!merged) throw new Error(`fr3-robot: geometry merge failed (${key})`);
  merged.computeBoundingBox();
  merged.computeBoundingSphere();
  return merged;
}

// ------------------------------------------------------ reusable hardware ----

/** Hex-socket cap screw: head on `origin` facing `dir`, dark hex socket on top. */
function addSocketScrew(kit, origin, dir, r, headH, { headMat = 'steel', socketMat = 'dark' } = {}) {
  const head = latheZ([[0, 0], [r, 0], [r, headH - r * 0.2], [r - r * 0.2, headH], [r * 0.5, headH], [0, headH]], 20);
  xf(head, { p: origin, dir });
  kit.add(headMat, head);
  const sock = new THREE.CylinderGeometry(r * 0.52, r * 0.52, 0.0003, 6).rotateX(Math.PI / 2).translate(0, 0, headH + 0.00004);
  xf(sock, { p: origin, dir });
  kit.add(socketMat, sock);
}

/** Hex bolt + washer along +Z, resting on z. Faceted hex flats. */
function addHexBolt(kit, x, y, z, { r = 0.0074, h = 0.0064, washerR = 0.0096, mat = 'steel' } = {}) {
  // CylinderGeometry is Y-axis: rotate onto +Z before placing.
  kit.add(mat, new THREE.CylinderGeometry(washerR, washerR, 0.0018, 32).rotateX(Math.PI / 2).translate(x, y, z + 0.0009));
  const headH = h - 0.0018;
  const head = faceted(new THREE.CylinderGeometry(r, r, headH, 6).rotateX(Math.PI / 2).translate(0, 0, headH / 2)).translate(x, y, z + 0.0018);
  kit.add(mat, head);
  // small chamfer disc on top so the forged head catches light
  kit.add(mat, faceted(new THREE.CylinderGeometry(r * 0.8, r * 0.93, 0.0008, 6).rotateX(Math.PI / 2).translate(x, y, z + h + 0.0002)));
}

/**
 * Pneumatic push-in fitting along `dir`, base on `base`.
 * Returns total length from base to collet tip.
 */
function addPushInFitting(kit, base, dir, tubeDiameter) {
  const big = tubeDiameter > 0.005;
  const hexR = big ? 0.0053 : 0.0044;
  const neckR = big ? 0.0042 : 0.0035;
  const ringR = big ? 0.0039 : 0.0032;
  const colR = big ? 0.0032 : 0.0026;
  const segs = [
    [hexR, hexR, 0.0030, 'brass', 6, true],
    [neckR, neckR, 0.0032, 'brass', 20, false],
    [ringR, ringR * 0.95, 0.0028, 'releaseBlue', 20, false],
    [colR, colR * 0.88, 0.0012, 'plastic', 20, false],
  ];
  let z = 0;
  for (const [r0, r1, len, key, n, flat] of segs) {
    let g = new THREE.CylinderGeometry(r1, r0, len, n).rotateX(Math.PI / 2).translate(0, 0, z + len / 2);
    if (flat) g = faceted(g);
    xf(g, { p: base, dir });
    kit.add(key, g);
    z += len;
  }
  return z;
}

// --------------------------------------------------------- vacuum cup -------

function buildCupGeometry() {
  const N = 22;
  const nConv = 2.5;
  const z0 = 0.0708;
  const z1 = 0.0930;
  const bumpAt = (t) => { const s = Math.sin(Math.PI * nConv * t); return s * s; };
  const rOut = (t) => 0.0114 + 0.0027 * Math.pow(t, 0.9) + (0.0022 + 0.0012 * t) * bumpAt(t);
  const rIn = (t) => rOut(t) - (0.0023 - 0.0008 * bumpAt(t));
  const d = cupR - 0.018; // lip radius delta from the 36 mm nominal cup
  const pts = [];
  pts.push([0.0090, 0.0668], [0.0090, 0.0694], [0.0106, 0.0708]);
  // outer bellows: stem -> lip (+z travel, outward normals)
  for (let i = 0; i <= N; i++) {
    const t = i / N;
    pts.push([rOut(t), z0 + (z1 - z0) * t]);
  }
  // lip bead: outside -> bottom -> inside
  pts.push(
    [0.0176 + d, 0.0936], [0.0179 + d, 0.0942], [0.0180 + d, 0.0946], [0.0179 + d, 0.0949],
    [0.0172 + d, tl], [0.0149 + d * 0.5, tl], [0.0143 + d * 0.3, 0.0944], [0.0150 + d * 0.3, 0.0936],
  );
  // inner bellows: lip -> stem (going -z)
  for (let i = N; i >= 0; i--) {
    const t = i / N;
    pts.push([rIn(t), z0 + (z1 - z0) * t]);
  }
  // inner collar and closing ring (hidden inside the stem boss)
  pts.push([0.0066, 0.0702], [0.0066, 0.0668], [0.0090, 0.0668]);
  const g = latheZ(pts, 64);
  g.computeBoundingBox();
  return g;
}

// ---------------------------------------------------------- tool geometry ----

function buildToolKit() {
  const kit = new Kit();
  const zFace = 0.0570;

  // 1. Black anodized quick-change adapter plate on the flange face (Ø70 mm).
  kit.add('blackAnod', latheZ([
    [0, 0], [0.0348, 0], [0.0348, 0.0056], [0.0336, 0.0080], [0.0262, 0.0080], [0.0256, 0.0086], [0, 0.0086],
  ], 72));
  for (let i = 0; i < 6; i++) {
    const a = THREE.MathUtils.degToRad(30 + i * 60);
    addSocketScrew(kit, [Math.cos(a) * 0.0292, Math.sin(a) * 0.0292, 0.0080], [0, 0, 1], 0.0029, 0.0028, { headMat: 'steel' });
  }

  // 2. Machined silver coupling ring with two V-grooves and a radial lock screw.
  kit.add('brightAlu', latheZ([
    [0, 0.0086], [0.0245, 0.0086], [0.0245, 0.0096], [0.0228, 0.0108], [0.0228, 0.0118],
    [0.0245, 0.0130], [0.0245, 0.0164], [0.0228, 0.0176], [0.0228, 0.0186],
    [0.0245, 0.0198], [0.0245, 0.0212], [0.0234, 0.0224], [0, 0.0224],
  ], 72));
  kit.add('steel', faceted(new THREE.CylinderGeometry(0.0022, 0.0022, 0.004, 12).translate(0, -0.0242, 0.0152)));

  // 3. Bead-blasted main body.
  kit.add('bodyAlu', rbox(0.048, 0.036, 0.034, 0, 0, 0.0400, 0.0032, 4));

  // Front face: 4 screws on the flat face, and a stem collar whose groove carries
  // the slim LED ring (per-arm material) so it stays visible from the side.
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    addSocketScrew(kit, [sx * 0.0195, sy * 0.0138, zFace], [0, 0, 1], 0.0019, 0.0014, { headMat: 'steel' });
  }
  kit.add('blackAnod', latheZ([
    [0, 0.0562], [0.0138, 0.0562], [0.0138, 0.0602], [0.0132, 0.0608], [0.0118, 0.0612], [0.0118, 0.0636],
    [0.0132, 0.0640], [0.0134, 0.0652], [0.0112, 0.0664], [0.0088, 0.0670], [0.0088, 0.0680], [0, 0.0680],
  ], 48));
  kit.add('ledRing', new THREE.TorusGeometry(0.0128, 0.00135, 12, 64).translate(0, 0, 0.0624));

  // 4. Ejector block on +X with machined end cap, silencer and two push-in fittings.
  const ex = 0.0335;
  kit.add('blackAnod', rbox(0.021, 0.030, 0.030, ex, 0.001, 0.0410, 0.0022, 3)); // x 0.023..0.044, y -0.014..0.016, z 0.026..0.056
  kit.add('brightAlu', rbox(0.0186, 0.0276, 0.0040, ex, 0.001, 0.0562, 0.0012, 2)); // front cap
  for (const sy of [-1, 1]) addSocketScrew(kit, [ex, 0.001 + sy * 0.0095, 0.0582], [0, 0, 1], 0.0016, 0.0012, { headMat: 'steel' });
  // sintered silencer on -Y
  kit.add('brass', new THREE.CylinderGeometry(0.0048, 0.0048, 0.0088, 24).translate(ex, -0.0182, 0.0445));
  kit.add('dark', new THREE.CircleGeometry(0.0040, 20).rotateX(Math.PI / 2).translate(ex, -0.02265, 0.0445));
  // push-in fittings on +Y
  addPushInFitting(kit, [ex, 0.0155, 0.0350], [0, 1, 0], 6);
  addPushInFitting(kit, [ex, 0.0155, 0.0485], [0, 1, 0], 4);

  // 5. Digital vacuum switch module on +Y (OLED face, 2 buttons, status LED).
  kit.add('plastic', rbox(0.036, 0.0080, 0.024, 0.0, 0.0208, 0.0415, 0.0014, 2)); // y 0.0168..0.0248
  kit.add('darkGlass', rbox(0.028, 0.0012, 0.0125, -0.0015, 0.0249, 0.0445, 0.0005, 2));
  kit.add('display', new THREE.PlaneGeometry(0.024, 0.0088).rotateX(-Math.PI / 2).translate(-0.0015, 0.02562, 0.0445));
  for (const bz of [0.0397, 0.0445]) {
    kit.add('buttonGray', new THREE.CylinderGeometry(0.0017, 0.0017, 0.0016, 16).translate(0.0138, 0.0250, bz));
  }
  kit.add('switchLed', new THREE.CylinderGeometry(0.0013, 0.0013, 0.0012, 16).translate(0.0138, 0.0249, 0.0492));

  // 6. Service loop from the ejector fittings back to a clamp on link7 (rigid with the flange).
  //    Black PU 6 mm tube.
  kit.add('tubeBlack', tubeGeom([
    [ex, 0.0250, 0.0350], [ex, 0.0420, 0.0350], [0.0400, 0.0540, 0.0300], [0.0600, 0.0580, 0.0140],
    [0.0790, 0.0530, -0.0040], [0.0890, 0.0470, -0.0180], [0.0875, 0.0448, -0.0300],
  ], 0.0030, 72, 12));
  //    Muted blue PU 4 mm tube.
  kit.add('tubeBlue', tubeGeom([
    [ex, 0.0245, 0.0485], [ex, 0.0390, 0.0485], [0.0400, 0.0500, 0.0440], [0.0560, 0.0530, 0.0310],
    [0.0740, 0.0480, 0.0130], [0.0850, 0.0410, -0.0040], [0.0895, 0.0345, -0.0190], [0.0885, 0.0325, -0.0300],
  ], 0.0020, 72, 12));
  //    POM clamp block on link7, centred on the +X/+Y quadrant of the housing, radial 24 deg.
  {
    const a = THREE.MathUtils.degToRad(24);
    const clamp = rbox(0.030, 0.026, 0.026, 0, 0, 0, 0.0022, 3).rotateZ(a).translate(Math.cos(a) * 0.0822, Math.sin(a) * 0.0822, -0.028);
    kit.add('plastic', clamp);
    addSocketScrew(kit, [Math.cos(a) * 0.0985, Math.sin(a) * 0.0985, -0.0150], [0, 0, 1], 0.0020, 0.0016, { headMat: 'steel' });
  }

  return kit.build();
}

// --------------------------------------------------- forearm + base dress ----

function buildForearmKit() {
  const kit = new Kit();

  // Manifold block at the elbow end of the flank (link5 frame; z- is toward the elbow).
  kit.add('plastic', rbox(0.022, 0.028, 0.014, 0.0350, 0.0760, -0.1890, 0.0020, 3)); // x 0.024..0.046, y 0.062..0.090, z -0.196..-0.182
  addPushInFitting(kit, [0.0350, 0.0835, -0.1820], [0, 0, 1], 6);
  addPushInFitting(kit, [0.0385, 0.0685, -0.1820], [0, 0, 1], 4);
  addSocketScrew(kit, [0.0350, 0.0760, -0.1960], [0, 0, -1], 0.0022, 0.0016, { headMat: 'steel' });

  // Manifold block at the wrist end.
  kit.add('plastic', rbox(0.023, 0.030, 0.015, 0.0385, 0.0855, -0.0420, 0.0020, 3)); // x 0.027..0.050, y 0.0705..0.1005, z -0.0495..-0.0345
  addPushInFitting(kit, [0.0385, 0.0915, -0.0495], [0, 0, -1], 6);
  addPushInFitting(kit, [0.0385, 0.0800, -0.0495], [0, 0, -1], 4);
  addSocketScrew(kit, [0.0385, 0.0855, -0.0345], [0, 0, 1], 0.0022, 0.0016, { headMat: 'steel' });

  // Two POM saddle clamps hugging the +X flank of the forearm shell.
  for (const cz of [-0.1460, -0.0720]) {
    kit.add('plastic', rbox(0.016, 0.026, 0.012, 0.0360, 0.0860, cz, 0.0025, 3)); // x 0.028..0.044, y 0.073..0.099
    kit.add('steel', faceted(new THREE.CylinderGeometry(0.0020, 0.0020, 0.0014, 12).rotateX(Math.PI / 2).translate(0.0436, 0.0860, cz + 0.0002)));
  }

  // Tubes: elbow fitting -> along flank -> wrist fitting. Fitting tips at z = -0.172 / -0.0593.
  kit.add('tubeBlack', tubeGeom([
    [0.0350, 0.0835, -0.1760], [0.0350, 0.0835, -0.1680], [0.0364, 0.0872, -0.1580], [0.0370, 0.0910, -0.1400],
    [0.0370, 0.0920, -0.1100], [0.0368, 0.0920, -0.0720], [0.0374, 0.0918, -0.0540], [0.0385, 0.0915, -0.0440],
  ], 0.0030, 72, 12));
  kit.add('tubeBlue', tubeGeom([
    [0.0385, 0.0685, -0.1760], [0.0385, 0.0685, -0.1680], [0.0390, 0.0740, -0.1600], [0.0368, 0.0790, -0.1440],
    [0.0355, 0.0805, -0.1220], [0.0355, 0.0805, -0.0720], [0.0366, 0.0802, -0.0540], [0.0385, 0.0800, -0.0440],
  ], 0.0020, 72, 12));

  return kit.build();
}

function buildBaseKit() {
  const kit = new Kit();

  // 4 hex mounting bolts with washers on the base flange pads (base-local z >= 0).
  const boltOpts = { r: 0.0062, h: 0.0056, washerR: 0.0086 };
  addHexBolt(kit, -0.132, 0.070, 0.0086, boltOpts);
  addHexBolt(kit, -0.132, -0.070, 0.0086, boltOpts);
  addHexBolt(kit, 0.004, 0.0795, 0.0094, boltOpts);
  addHexBolt(kit, 0.004, -0.0795, 0.0094, boltOpts);

  // Earth braid from the rear-left bolt to a ring lug on the mounting plate.
  kit.add('copper', liftAbovePlane(tubeGeom([
    [-0.136, 0.075, 0.0112], [-0.145, 0.085, 0.0104], [-0.158, 0.087, 0.0088], [-0.176, 0.077, 0.0068],
    [-0.193, 0.062, 0.0058], [-0.203, 0.052, 0.0056], [-0.2065, 0.0485, 0.0056],
  ], 0.0034, 40, 10), 0.0008));
  // lug + fixing screw
  kit.add('copper', new THREE.CylinderGeometry(0.0068, 0.0068, 0.0020, 24).rotateX(Math.PI / 2).translate(-0.2048, 0.0495, 0.0048));
  kit.add('steel', faceted(new THREE.CylinderGeometry(0.0030, 0.0030, 0.0034, 6).rotateX(Math.PI / 2).translate(-0.2048, 0.0495, 0.0065)));
  // yellow-green marker sleeve on the braid
  kit.add('sleeve', tubeGeom([
    [-0.1855, 0.0686, 0.0063], [-0.1895, 0.0651, 0.0061], [-0.1940, 0.0611, 0.0060], [-0.1975, 0.0579, 0.0060],
  ], 0.0044, 12, 12));

  // Rear connector block plugged into the base, below the FR3 orange latch.
  kit.add('plastic', rbox(0.030, 0.036, 0.030, -0.078, 0.0, 0.098, 0.004, 3)); // x -0.093..-0.063, y ±0.018, z 0.083..0.113
  kit.add('blackAnod', rbox(0.006, 0.030, 0.024, -0.0935, 0.0, 0.098, 0.0015, 2)); // mating collar on the gland side

  // Cable gland (power cable) exiting -X.
  const gland = (x0, y0, z0, dir, scale = 1) => {
    const g1 = faceted(new THREE.CylinderGeometry(0.0115 * scale, 0.0115 * scale, 0.0055 * scale, 6).rotateX(Math.PI / 2).translate(0, 0, 0.00275 * scale));
    xf(g1, { p: [x0, y0, z0], dir });
    kit.add('plastic', g1);
    const g2 = new THREE.CylinderGeometry(0.0092 * scale, 0.0102 * scale, 0.0095 * scale, 24).rotateX(Math.PI / 2).translate(0, 0, 0.0095 * scale);
    xf(g2, { p: [x0, y0, z0], dir });
    kit.add('plastic', g2);
    const g3 = new THREE.CylinderGeometry(0.0058 * scale, 0.0080 * scale, 0.0095 * scale, 24).rotateX(Math.PI / 2).translate(0, 0, 0.0180 * scale);
    xf(g3, { p: [x0, y0, z0], dir });
    kit.add('plastic', g3);
  };
  gland(-0.096, 0.0, 0.098, [-1, 0, 0], 1.0);

  // Power cable: gland -> plate -> floor entry block.
  kit.add('tubeBlack', liftAbovePlane(tubeGeom([
    [-0.105, 0.000, 0.098], [-0.126, 0.000, 0.094], [-0.144, 0.003, 0.079], [-0.153, 0.009, 0.056],
    [-0.157, 0.014, 0.032], [-0.163, 0.018, 0.017], [-0.176, 0.019, 0.0072], [-0.194, 0.019, 0.0062], [-0.212, 0.019, 0.0074],
  ], 0.0056, 80, 14), 0.0003));
  // Control cable: second, thinner line exiting under the connector block.
  kit.add('tubeBlack', liftAbovePlane(tubeGeom([
    [-0.098, -0.012, 0.088], [-0.124, -0.013, 0.084], [-0.143, -0.011, 0.070], [-0.152, -0.008, 0.048],
    [-0.155, -0.005, 0.026], [-0.161, -0.002, 0.011], [-0.174, -0.001, 0.0048], [-0.192, -0.001, 0.0044], [-0.212, 0.000, 0.0060],
  ], 0.0036, 80, 12), 0.0003));

  // Floor cable-entry / junction block near the rear of the mounting plate.
  kit.add('plastic', rbox(0.046, 0.062, 0.018, -0.238, 0.010, 0.009, 0.003, 3)); // z 0..0.018, x -0.261..-0.215, y -0.021..0.041
  gland(-0.2155, 0.019, 0.0088, [1, 0, 0], 0.72);
  gland(-0.2155, 0.000, 0.0062, [1, 0, 0], 0.48);
  addSocketScrew(kit, [-0.252, 0.032, 0.018], [0, 0, 1], 0.0028, 0.0020, { headMat: 'steel' });
  addSocketScrew(kit, [-0.252, -0.012, 0.018], [0, 0, 1], 0.0028, 0.0020, { headMat: 'steel' });
  addSocketScrew(kit, [-0.224, 0.032, 0.018], [0, 0, 1], 0.0028, 0.0020, { headMat: 'steel' });
  addSocketScrew(kit, [-0.224, -0.012, 0.018], [0, 0, 1], 0.0028, 0.0020, { headMat: 'steel' });
  kit.add('brightAlu', rbox(0.020, 0.010, 0.0008, -0.238, 0.013, 0.0186, 0.0003, 1));

  return kit.build();
}

// ------------------------------------------------------------- asset cache ----

const assetCache = new Map();

/**
 * Load and cache the FR3 link templates + merged tool/dress geometry.
 * The returned templates are Z-up URDF frames (ColladaLoader's Z_UP rotation neutralised).
 */
export async function loadFr3Assets(baseUrl = DEFAULT_BASE_URL) {
  const key = String(baseUrl);
  let pending = assetCache.get(key);
  if (!pending) {
    pending = (async () => {
      const loader = new ColladaLoader();
      const scenes = await Promise.all(
        Array.from({ length: 8 }, (_, i) => loader.loadAsync(new URL(`link${i}.dae`, key).href)),
      );
      const templates = scenes.map((collada, i) => {
        const raw = collada.scene;
        // ColladaLoader adds rotation.x = -PI/2 for Z_UP assets; undo it so the
        // geometry stays in URDF coordinates and wrap it in a clean group.
        raw.rotation.set(0, 0, 0);
        raw.quaternion.identity();
        raw.position.set(0, 0, 0);
        raw.scale.set(1, 1, 1);
        raw.updateMatrix(true);
        raw.name = `fr3_link${i}_raw`;
        const tpl = new THREE.Group();
        tpl.name = `fr3_link${i}_urdf`;
        tpl.add(raw);
        return tpl;
      });
      return {
        templates,
        mats: getSharedMaterials(),
        tool: buildToolKit(),
        forearm: buildForearmKit(),
        base: buildBaseKit(),
      };
    })();
    assetCache.set(key, pending);
  }
  return pending;
}

// ----------------------------------------------------------- vacuum display ----

function makeVacuumDisplay() {
  const hasDom = typeof document !== 'undefined';
  const canvas = hasDom ? document.createElement('canvas') : null;
  if (canvas) { canvas.width = 192; canvas.height = 72; }
  const ctx = canvas ? canvas.getContext('2d') : null;
  const tex = new THREE.CanvasTexture(canvas || undefined);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  const mat = new THREE.MeshStandardMaterial({
    name: 'tool_vacuum_display', color: 0x000000, emissive: 0xffffff, emissiveMap: tex,
    emissiveIntensity: 1.0, roughness: 0.25, metalness: 0.0, envMapIntensity: 0.3,
  });
  let lastKey = null;
  function draw(vacuum) {
    const q = Math.round(vacuum * 100);
    if (q === lastKey) return;
    lastKey = q;
    if (!ctx) return;
    const on = vacuum >= 0.05;
    const ink = on ? '#7cf2d2' : '#ffb04a';
    const dim = on ? 'rgba(124,242,210,0.55)' : 'rgba(255,176,74,0.6)';
    ctx.fillStyle = '#04080a';
    ctx.fillRect(0, 0, 192, 72);
    ctx.textBaseline = 'alphabetic';
    ctx.font = '600 40px Menlo, Monaco, "DejaVu Sans Mono", monospace';
    ctx.fillStyle = ink;
    const val = (vacuum < 0.05 ? 0 : -vacuum * 0.62).toFixed(2);
    ctx.fillText(val.replace('-', '\u2212'), 10, 52);
    ctx.font = '600 17px Menlo, Monaco, monospace';
    ctx.fillStyle = dim;
    ctx.fillText('bar', 150, 52);
    ctx.font = '600 13px Menlo, Monaco, monospace';
    ctx.fillStyle = dim;
    ctx.fillText(on ? 'HOLD' : 'VENT', 150, 24);
    // thin bar graph along the bottom
    ctx.fillStyle = 'rgba(255,255,255,0.10)';
    ctx.fillRect(10, 61, 172, 4);
    ctx.fillStyle = ink;
    ctx.fillRect(10, 61, Math.max(2, 172 * Math.min(1, vacuum)), 4);
    tex.needsUpdate = true;
  }
  return { tex, mat, draw };
}

// ------------------------------------------------------------ arm assembly ----

function addKitMeshes(kitGeoms, parent, materialFor, prefix, { castShadow = true } = {}) {
  const meshes = [];
  for (const [key, geom] of Object.entries(kitGeoms)) {
    const mat = materialFor(key);
    if (!mat) throw new Error(`fr3-robot: no material for kit key "${key}"`);
    const mesh = new THREE.Mesh(geom, mat);
    mesh.name = `${prefix}_${key}`;
    mesh.castShadow = castShadow;
    mesh.receiveShadow = true;
    parent.add(mesh);
    meshes.push(mesh);
  }
  return meshes;
}

function collectStats(root) {
  let triangles = 0, meshes = 0, drawCalls = 0;
  const mats = new Set();
  const perLink = {};
  root.traverse((o) => {
    if (!o.isMesh) return;
    const g = o.geometry;
    const tri = (g.index ? g.index.count : g.attributes.position.count) / 3;
    triangles += tri; meshes += 1; drawCalls += 1;
    if (o.material) mats.add(o.material);
    // attribute to nearest named ancestor
    let n = o, bucket = 'other';
    while (n) {
      if (n.name && n.name.startsWith('FR3_')) { bucket = n.name; break; }
      n = n.parent;
    }
    perLink[bucket] = (perLink[bucket] || 0) + tri;
  });
  return { triangles, meshes, drawCalls, materials: [...mats], perLink };
}

const AMBER = new THREE.Color(1.0, 0.44, 0.08);
const CYAN = new THREE.Color(0.10, 0.86, 0.64);

/**
 * Create one FR3 arm with vacuum gripper + dress pack.
 * @param {'L'|'R'} side
 * @param {{ baseUrl?: string }} [options]
 */
export async function createFr3Arm(side, options = {}) {
  const mount = ROBOT.mounts[side];
  if (!mount) throw new Error(`createFr3Arm: unknown side "${side}"`);
  const assets = await loadFr3Assets(options.baseUrl);
  const { templates, mats, tool, forearm, base } = assets;

  // ---- root: world mount transform (translation + baseRot) ----
  const group = new THREE.Group();
  group.name = `FR3_${side}`;
  group.position.fromArray(mount);
  const br = ROBOT.baseRot;
  const rot = new THREE.Matrix4().set(
    br[0][0], br[0][1], br[0][2], 0,
    br[1][0], br[1][1], br[1][2], 0,
    br[2][0], br[2][1], br[2][2], 0,
    0, 0, 0, 1,
  );
  group.quaternion.setFromRotationMatrix(rot);

  // Z-up URDF arm space inside `group` (link0 frame).
  const urdf = new THREE.Group();
  urdf.name = `FR3_${side}_urdf`;
  group.add(urdf);

  // ---- DAE link clones with PBR material remap ----
  const linkRoots = templates.map((tpl, i) => {
    const clone = tpl.clone(true);
    clone.name = `FR3_${side}_link${i}_urdf`;
    clone.traverse((o) => {
      if (!o.isMesh) return;
      const srcName = (Array.isArray(o.material) ? o.material[0]?.name : o.material?.name) || '';
      const key = daeMatKey(srcName);
      if (!key) console.warn(`fr3-robot: unmapped DAE material "${srcName}" on link${i}`);
      o.material = mats[key || 'paint'];
      o.castShadow = true;
      o.receiveShadow = true;
    });
    return clone;
  });

  // ---- URDF kinematic chain (Z-up): T(xyz) * Rx(roll) * Rz(q) ----
  urdf.add(linkRoots[0]);
  const joints = [];
  const origins = [];
  let parent = urdf;
  for (let i = 0; i < FR3_KIN.length; i++) {
    const k = FR3_KIN[i];
    const origin = new THREE.Group();
    origin.name = `FR3_${side}_joint${i + 1}_origin`;
    origin.position.set(k.xyz[0], k.xyz[1], k.xyz[2]);
    origin.rotation.x = k.roll;
    const pivot = new THREE.Group();
    pivot.name = `FR3_${side}_joint${i + 1}`;
    origin.add(pivot);
    pivot.add(linkRoots[i + 1]);
    parent.add(origin);
    parent = pivot;
    origins.push(origin);
    joints.push(pivot);
  }

  const flange = new THREE.Group();
  flange.name = `FR3_${side}_flange`;
  flange.position.set(0, 0, FR3_FLANGE_Z);
  parent.add(flange);

  const toolGroup = new THREE.Group();
  toolGroup.name = `FR3_${side}_tool`;
  flange.add(toolGroup);

  const tip = new THREE.Object3D();
  tip.name = `FR3_${side}_tip`;
  tip.position.set(0, 0, tl); // flange-local suction contact-plane centre
  toolGroup.add(tip);

  // ---- per-arm materials (only state that differs between arms) ----
  const ledRingMaterial = new THREE.MeshPhysicalMaterial({
    name: 'tool_led_ring', color: 0x17120a, emissive: AMBER.clone(), emissiveIntensity: 0.55,
    metalness: 0.0, roughness: 0.3, clearcoat: 0.5, clearcoatRoughness: 0.15, envMapIntensity: 0.5,
  });
  const switchLedMaterial = ledRingMaterial.clone();
  switchLedMaterial.name = 'tool_switch_led';
  const display = makeVacuumDisplay();
  const materialFor = (key) => {
    if (key === 'ledRing') return ledRingMaterial;
    if (key === 'switchLed') return switchLedMaterial;
    if (key === 'display') return display.mat;
    return mats[key];
  };

  // ---- tool + service loop (flange frame) ----
  addKitMeshes(tool, toolGroup, materialFor, `FR3_${side}_tool`);

  // Bellows cup: separate mesh so vacuum can bulge it radially (z is untouched).
  const cupMesh = new THREE.Mesh(buildCupGeometry(), mats.cupRubber);
  cupMesh.name = `FR3_${side}_cup`;
  cupMesh.castShadow = true;
  cupMesh.receiveShadow = true;
  toolGroup.add(cupMesh);

  // ---- dress pack: forearm (rigid with link5) ----
  const forearmGroup = new THREE.Group();
  forearmGroup.name = `FR3_${side}_dress_forearm`;
  joints[4].add(forearmGroup);
  addKitMeshes(forearm, forearmGroup, materialFor, `FR3_${side}_forearm`);

  // ---- dress pack: base (link0 frame), nothing below z = 0 ----
  const baseGroup = new THREE.Group();
  baseGroup.name = `FR3_${side}_dress_base`;
  urdf.add(baseGroup);
  addKitMeshes(base, baseGroup, materialFor, `FR3_${side}_base`);

  // ---- vacuum state ----
  const state = { vacuum: -1, init: false };
  const ledColor = new THREE.Color();
  function applyVacuum(vIn) {
    const v = Math.min(1, Math.max(0, Number.isFinite(+vIn) ? +vIn : 0));
    if (state.init && v === state.vacuum) return;
    state.init = true; state.vacuum = v;
    const t = THREE.MathUtils.smoothstep(v, 0.15, 0.75);
    ledColor.copy(AMBER).lerp(CYAN, t);
    ledRingMaterial.emissive.copy(ledColor);
    ledRingMaterial.emissiveIntensity = THREE.MathUtils.lerp(0.42, 1.25, t);
    switchLedMaterial.emissive.copy(ledColor);
    switchLedMaterial.emissiveIntensity = THREE.MathUtils.lerp(0.4, 1.6, t);
    // tiny radial bulge of the bellows when sealed; lip plane (z = toolLength) stays fixed
    const s = 1 + 0.016 * v;
    cupMesh.scale.set(s, s, 1);
    display.draw(v);
  }

  function setPose(q, vacuum = 0) {
    if (q) {
      for (let i = 0; i < 7; i++) {
        const v = q[i];
        joints[i].rotation.z = Number.isFinite(v) ? v : 0;
      }
    }
    applyVacuum(vacuum);
    // keep matrices coherent for callers that read world positions right away
    group.updateMatrixWorld(true);
    return arm;
  }

  function dispose() {
    if (group.parent) group.parent.remove(group);
    // Shared link/tool materials & geometries live in the assets cache; only
    // per-arm resources are released here.
    display.tex.dispose(); display.mat.dispose();
    ledRingMaterial.dispose(); switchLedMaterial.dispose();
    cupMesh.geometry.dispose();
  }

  const arm = {
    side, group, joints, flange, tip, tool: toolGroup,
    setPose, dispose,
    // filled below
    triangles: 0, drawCalls: 0, materials: [], stats: null,
    // extensions (useful for previews/tests)
    ledRingMaterial, switchLedMaterial, displayMaterial: display.mat, cupMesh,
    dress: { forearm: forearmGroup, base: baseGroup },
    get vacuum() { return Math.max(0, state.vacuum); },
  };

  // Initial pose
  applyVacuum(0);
  const stats = collectStats(group);
  arm.triangles = stats.triangles;
  arm.drawCalls = stats.drawCalls;
  arm.materials = stats.materials;
  arm.stats = stats;

  return arm;
}

export default createFr3Arm;
