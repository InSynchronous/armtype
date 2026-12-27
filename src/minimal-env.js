// src/minimal-env.js — all-white infinity-cove set for the minimal cut.
//
// No textures, no grid, no trim, no gantry tower. One continuous white
// tabletop/cove/wall surface plus a low white plinth with two satin mounting
// pads. Coordinates match the studio set: tabletop plane y = 0, mounts at
// (+/-0.42, 0.06, -0.24).

import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

export const MINIMAL = Object.freeze({
  table: { topY: 0, xMin: -4.6, xMax: 4.6, zFront: 3.3, coveStartZ: -0.62, coveRadius: 0.58, wallTopY: 3.2 },
  wallZ: -0.62 - 0.58,
  mounts: { L: [-0.42, 0.06, -0.24], R: [0.42, 0.06, -0.24] },
  plinth: { xMin: -0.70, xMax: 0.70, zMin: -0.45, zMax: -0.03, topY: 0.058, padR: 0.145, mountTopY: 0.06 },
});

function tag(mesh, name, cast = true, receive = true) {
  mesh.name = name;
  mesh.castShadow = cast;
  mesh.receiveShadow = receive;
  return mesh;
}

// One continuous swept surface: flat tabletop -> quarter-circle cove -> wall.
function buildCoveGeometry() {
  const T = MINIMAL.table;
  const R = T.coveRadius;
  const zc = T.coveStartZ - R;
  const yc = R;
  const SEG = 32;
  const profile = [];
  profile.push([T.zFront, 0]);
  profile.push([T.coveStartZ, 0]);
  for (let i = 1; i <= SEG; i++) {
    const th = (i / SEG) * (Math.PI / 2);
    profile.push([zc + R * Math.cos(th), yc - R * Math.sin(th)]);
  }
  profile.push([zc, T.wallTopY]);

  const xs = [T.xMin, T.xMax];
  const positions = [];
  const indices = [];
  for (let i = 0; i < profile.length; i++) {
    const [z, y] = profile[i];
    for (const x of xs) positions.push(x, y, z);
  }
  for (let i = 0; i < profile.length - 1; i++) {
    const a = i * 2, b = i * 2 + 1, c = (i + 1) * 2, d = (i + 1) * 2 + 1;
    // Winding gives +Y on the table and +Z on the wall.
    indices.push(a, b, c, b, d, c);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  geo.computeBoundingBox();
  geo.computeBoundingSphere();
  return geo;
}

// Low, softly bevelled circular pad whose top is exactly at y = 0.06.
function buildPadGeometry(radius, height, bevel) {
  const pts = [];
  const r = radius, h = height, b = bevel;
  pts.push(new THREE.Vector2(0, 0));
  pts.push(new THREE.Vector2(r - b, 0));
  for (let i = 1; i <= 4; i++) {
    const a = -Math.PI / 2 + (i / 4) * (Math.PI / 2);
    pts.push(new THREE.Vector2(r - b + b * Math.cos(a), b + b * Math.sin(a)));
  }
  for (let i = 1; i <= 4; i++) {
    const a = (i / 4) * (Math.PI / 2);
    pts.push(new THREE.Vector2(r - b + b * Math.cos(a), h - b + b * Math.sin(a)));
  }
  pts.push(new THREE.Vector2(0, h));
  const geo = new THREE.LatheGeometry(pts, 112);
  geo.computeVertexNormals();
  return geo;
}

export async function createMinimalEnvironment(options = {}) {
  const renderer = options.renderer || null;
  const _aniso = renderer && renderer.capabilities ? renderer.capabilities.getMaxAnisotropy() : 16;

  const M = MINIMAL;
  const PL = M.plinth;
  const group = new THREE.Group();
  group.name = 'MinimalSet';

  const mats = {
    cove: new THREE.MeshStandardMaterial({
      name: 'minimal-cove-white',
      color: 0xf4f4f3,
      roughness: 0.9,
      metalness: 0.0,
      envMapIntensity: 0.55,
    }),
    plinth: new THREE.MeshStandardMaterial({
      name: 'minimal-plinth-white',
      color: 0xededec,
      roughness: 0.62,
      metalness: 0.0,
      envMapIntensity: 0.7,
    }),
    pad: new THREE.MeshStandardMaterial({
      name: 'minimal-pad-satin',
      color: 0xf7f7f6,
      roughness: 0.48,
      metalness: 0.0,
      envMapIntensity: 0.8,
    }),
  };

  // ---- continuous white tabletop + cove + wall ----
  const cove = tag(new THREE.Mesh(buildCoveGeometry(), mats.cove), 'WhiteCove', false, true);
  group.add(cove);

  // ---- low plinth ----
  const plinthW = PL.xMax - PL.xMin;
  const plinthD = PL.zMax - PL.zMin;
  const plinth = tag(
    new THREE.Mesh(new RoundedBoxGeometry(plinthW, PL.topY, plinthD, 6, 0.018), mats.plinth),
    'MountPlinth',
  );
  plinth.position.set((PL.xMin + PL.xMax) / 2, PL.topY / 2, (PL.zMin + PL.zMax) / 2);
  group.add(plinth);

  // ---- two flush satin pads, top at exactly 0.06 ----
  const padH = M.mounts.L[1] - PL.topY; // 0.002
  const padGeo = buildPadGeometry(PL.padR, padH, 0.0005);
  for (const side of ['L', 'R']) {
    const [mx, my, mz] = M.mounts[side];
    const pad = tag(new THREE.Mesh(padGeo, mats.pad), `MountPad_${side}`);
    pad.position.set(mx, PL.topY, mz); // pad top = PL.topY + padH = 0.06
    group.add(pad);
  }

  group.updateMatrixWorld(true);

  let triangles = 0, meshes = 0;
  const geometries = new Set(), materialSet = new Set();
  group.traverse((o) => {
    if (!o.isMesh) return;
    meshes++;
    geometries.add(o.geometry);
    materialSet.add(o.material);
    const g = o.geometry;
    const count = g.index ? g.index.count : g.attributes.position.count;
    triangles += count / 3;
  });
  const coveBox = new THREE.Box3().setFromObject(cove);
  const plinthBox = new THREE.Box3().setFromObject(plinth);
  const cpos = cove.geometry.attributes.position;
  let tableTopY = -Infinity;
  for (let i = 0; i < cpos.count; i++) {
    if (cpos.getZ(i) >= M.table.coveStartZ - 1e-9) tableTopY = Math.max(tableTopY, cpos.getY(i));
  }
  const stats = {
    triangles: Math.round(triangles),
    meshes,
    textures: 0,
    materials: materialSet.size,
    bounds: {
      tabletop: { min: coveBox.min.toArray().map((v) => +v.toFixed(4)), max: coveBox.max.toArray().map((v) => +v.toFixed(4)) },
      plinth: { min: plinthBox.min.toArray().map((v) => +v.toFixed(4)), max: plinthBox.max.toArray().map((v) => +v.toFixed(4)) },
    },
    checks: {
      tableTopY: +tableTopY.toFixed(6),
      tableTopAtZero: Math.abs(tableTopY) < 1e-9,
      plinthTopY: +PL.topY.toFixed(6),
      mountTopY: +(PL.topY + padH).toFixed(6),
      mountTopYOK: Math.abs(PL.topY + padH - 0.06) < 1e-9,
      noTextures: true,
      workZoneClear: plinthBox.max.z <= -0.02,
    },
  };

  function dispose() {
    if (group.parent) group.parent.remove(group);
    for (const m of materialSet) m.dispose();
    for (const g of geometries) g.dispose();
  }

  return { group, stats, dispose };
}

export default createMinimalEnvironment;
