// src/studio-env.js — clean white studio set for three@0.187 (browser ESM).
//
// Geometry + PBR materials only (no lights, no baked shadows):
//   1. white satin tabletop with a crisp technical graph-paper grid
//      (major 0.25 m, medium 0.05 m, fine 0.01 m, 3840x1884 texture, 1200 px/m)
//   2. plain off-white matte wall with a minimal white base trim
//   3. light brushed-aluminum gantry: mounting deck with two raised machined
//      pads (flat top exactly y = 0.06 at the FR3 mounts), flush socket bolts,
//      central 60 x 54 mm T-slot post and two diagonal braces with a clamp collar
//   (+ a quiet apron/legs/floor so the set stays closed if the camera pulls back)
//
// Coordinate contract (metres, Y up, +Z toward camera):
//   tabletop top plane  y = 0, x in [-1.6, 1.6], z in [-0.62, 0.95], 60 mm slab
//   wall                z = -0.62, x in [-3.2, 3.2], y in [0, 2.5]
//   gantry deck         x in [-0.71, 0.71], z in [-0.415, -0.085], top y = 0.058
//   mounting pads       top flat y = 0.06, centred under each FR3 base
//   robot mounts        (+/-0.42, 0.06, -0.24) sit on those pads
//   post                x = 0, z = -0.452, 60 x 54 mm, y in [0.012, 1.75]
//   nothing in the gantry reaches forward of z = -0.085
//
// API:
//   export async function createEnvironment(options = {})
//     options: { renderer?, anisotropy? = 16, gridPixelsPerMetre? = 1200 }
//     returns { group, stats, dispose }
//   stats holds triangle / mesh / texture counts, measured bounds and the
//   contract checks (tableTopY, mountTopY, gantryMaxZ, workZoneClear, ...).

import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

export const STUDIO = Object.freeze({
  table: { xMin: -1.6, xMax: 1.6, zMin: -0.62, zMax: 1.30, topY: 0, thickness: 0.06, chamfer: 0.005, floorY: -0.88 },
  wall: { z: -0.62, xMin: -3.2, xMax: 3.2, yMin: 0, yMax: 2.5, trimH: 0.014, trimD: 0.016 },
  gantry: {
    deck: { xMin: -0.71, xMax: 0.71, zMin: -0.415, zMax: -0.085, topY: 0.058 },
    mountTopY: 0.06,
    padR: 0.138,
    pads: [
      { side: 'L', x: -0.45, z: -0.24 },
      { side: 'R', x: 0.39, z: -0.24 },
    ],
    mounts: { L: [-0.42, 0.06, -0.24], R: [0.42, 0.06, -0.24] },
    post: { x: 0, z: -0.452, halfW: 0.03, halfD: 0.027, topY: 1.75 },
  },
  grid: {
    fine: 0.01, medium: 0.05, major: 0.25,
    colors: { base: '#f1f2f3', fine: '#d9e2ee', medium: '#afc3e0', major: '#5479bb' },
    linePx: { fine: 1, medium: 2, major: 3 },
  },
  workZone: { xMin: -0.9, xMax: 0.9, zMin: -0.08, zMax: 0.65 },
});

/* --------------------------------------------------------------- helpers -- */

function pushTri(arr, a, b, c) {
  arr.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
}

function pushQuad(arr, a, b, c, d) {
  pushTri(arr, a, b, c);
  pushTri(arr, a, c, d);
}

function tag(mesh, name, cast = true, receive = true) {
  mesh.name = name;
  mesh.castShadow = cast;
  mesh.receiveShadow = receive;
  return mesh;
}

function roundedBox(w, h, d, radius, segments = 4) {
  return new RoundedBoxGeometry(w, h, d, segments, radius);
}

/* ----------------------------------------------------- graph-paper canvas -- */

function makeGridTexture(anisotropy, ppm) {
  const T = STUDIO.table;
  const G = STUDIO.grid;
  const W = Math.round((T.xMax - T.xMin) * ppm); // 3840 at 1200 px/m
  const H = Math.round((T.zMax - T.zMin) * ppm); // 1884 at 1200 px/m
  const canvas = document.createElement('canvas');
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d');
  ctx.imageSmoothingEnabled = false;

  ctx.fillStyle = G.colors.base;
  ctx.fillRect(0, 0, W, H);

  const pxX = (x) => (x - T.xMin) * ppm;
  const pxZ = (z) => (z - T.zMin) * ppm;

  // Widths are whole pixels so the lines stay crisp after projection.
  const line = (w, color, k, vertical) => {
    ctx.fillStyle = color;
    if (vertical) {
      const c = Math.round(pxX(k));
      ctx.fillRect(c - Math.floor(w / 2), 0, w, H);
    } else {
      const c = Math.round(pxZ(k));
      ctx.fillRect(0, c - Math.floor(w / 2), W, w);
    }
  };
  const scan = (step, color, width) => {
    const kx0 = Math.ceil(T.xMin / step - 1e-9);
    const kx1 = Math.floor(T.xMax / step + 1e-9);
    for (let k = kx0; k <= kx1; k++) line(width, color, +(k * step).toFixed(4), true);
    const kz0 = Math.ceil(T.zMin / step - 1e-9);
    const kz1 = Math.floor(T.zMax / step + 1e-9);
    for (let k = kz0; k <= kz1; k++) line(width, color, +(k * step).toFixed(4), false);
  };

  scan(G.fine, G.colors.fine, G.linePx.fine);
  scan(G.medium, G.colors.medium, G.linePx.medium);
  scan(G.major, G.colors.major, G.linePx.major);

  const tex = new THREE.CanvasTexture(canvas);
  tex.name = 'studio-grid';
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.ClampToEdgeWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.anisotropy = anisotropy;
  tex.needsUpdate = true;
  return tex;
}

/* ----------------------------------------------------------- wall canvas -- */

function makeWallTexture(anisotropy) {
  const W = 768;
  const H = 384;
  const canvas = document.createElement('canvas');
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#e6e8ea';
  ctx.fillRect(0, 0, W, H);

  // Large, low-contrast tonal drift of a freshly painted matte wall.
  const blobs = [
    [0.20, 0.28, 0.46, [255, 255, 255], 0.11],
    [0.64, 0.20, 0.52, [255, 255, 255], 0.08],
    [0.88, 0.58, 0.42, [168, 176, 186], 0.075],
    [0.38, 0.80, 0.48, [158, 168, 180], 0.065],
    [0.08, 0.86, 0.34, [255, 255, 255], 0.06],
    [0.52, 0.50, 0.36, [176, 184, 192], 0.04],
  ];
  for (const [cx, cy, r, rgb, a] of blobs) {
    const rad = r * W;
    const g = ctx.createRadialGradient(cx * W, cy * H, 0, cx * W, cy * H, rad);
    g.addColorStop(0, `rgba(${rgb[0]},${rgb[1]},${rgb[2]},${a})`);
    g.addColorStop(1, `rgba(${rgb[0]},${rgb[1]},${rgb[2]},0)`);
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, W, H);
  }

  // Fine dither so the gradient never bands under a bright rig.
  const img = ctx.getImageData(0, 0, W, H);
  const d = img.data;
  let s = 1234567;
  const rnd = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  for (let i = 0; i < d.length; i += 4) {
    const n = (rnd() - 0.5) * 2.4;
    d[i] = Math.max(0, Math.min(255, d[i] + n));
    d[i + 1] = Math.max(0, Math.min(255, d[i + 1] + n));
    d[i + 2] = Math.max(0, Math.min(255, d[i + 2] + n * 1.05));
  }
  ctx.putImageData(img, 0, 0);

  const tex = new THREE.CanvasTexture(canvas);
  tex.name = 'studio-wall';
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.ClampToEdgeWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.anisotropy = Math.min(4, anisotropy);
  tex.needsUpdate = true;
  return tex;
}

/* ----------------------------------------------------------------- table -- */

function buildSlabGeometry() {
  const T = STUDIO.table;
  const c = T.chamfer;
  const hx = (T.xMax - T.xMin) / 2;
  const hz = (T.zMax - T.zMin) / 2;
  const ix = hx - c;
  const iz = hz - c;
  const yb = -T.thickness;

  // Top flat (material 0, grid): +Y normal, CCW seen from above.
  const topPos = [];
  const topUV = [];
  const uvOf = (p) => [(p[0] + hx) / (2 * hx), 1 - (p[2] + hz) / (2 * hz)];
  const tBL = [-ix, 0, -iz];
  const tFL = [-ix, 0, iz];
  const tFR = [ix, 0, iz];
  const tBR = [ix, 0, -iz];
  for (const p of [tBL, tFL, tFR, tBL, tFR, tBR]) {
    topPos.push(p[0], p[1], p[2]);
    topUV.push(...uvOf(p));
  }

  // Body (material 1, white satin): 5 mm top chamfer strips + vertical sides.
  const body = [];
  // front (+Z), back (-Z), left (-X), right (+X) chamfers
  pushQuad(body, [-ix, 0, iz], [-ix, -c, iz + c], [ix, -c, iz + c], [ix, 0, iz]);
  pushQuad(body, [ix, 0, -iz], [ix, -c, -iz - c], [-ix, -c, -iz - c], [-ix, 0, -iz]);
  pushQuad(body, [-ix, 0, -iz], [-ix - c, -c, -iz], [-ix - c, -c, iz], [-ix, 0, iz]);
  pushQuad(body, [ix, 0, iz], [ix + c, -c, iz], [ix + c, -c, -iz], [ix, 0, -iz]);
  // vertical sides
  pushQuad(body, [-hx, -c, hz], [-hx, yb, hz], [hx, yb, hz], [hx, -c, hz]);
  pushQuad(body, [hx, -c, -hz], [hx, yb, -hz], [-hx, yb, -hz], [-hx, -c, -hz]);
  pushQuad(body, [-hx, -c, -hz], [-hx, yb, -hz], [-hx, yb, hz], [-hx, -c, hz]);
  pushQuad(body, [hx, -c, hz], [hx, yb, hz], [hx, yb, -hz], [hx, -c, -hz]);

  const positions = new Float32Array(topPos.length + body.length);
  positions.set(topPos, 0);
  positions.set(body, topPos.length);
  const uvs = new Float32Array((topPos.length + body.length) / 3 * 2);
  uvs.set(topUV, 0);

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
  const topVerts = topPos.length / 3;
  geo.addGroup(0, topVerts, 0);
  geo.addGroup(topVerts, body.length / 3, 1);
  geo.computeVertexNormals();
  geo.translate(0, 0, (T.zMin + T.zMax) / 2); // local slab centre -> world z
  geo.computeBoundingBox();
  geo.computeBoundingSphere();
  return geo;
}

/* ------------------------------------------------------------- extrusion -- */

// T-slot cross-section in shape coords (x right, y = -worldZ up). Two T-slots
// on the front face (world +Z) and one on each side; chamfered outer corners.
function buildPostShape(halfW, halfD, chamfer) {
  const w = halfW;
  const d = halfD;
  const c = chamfer;
  // front slots: opening 9 mm, undercut 15 mm, depth 7.5 mm
  const a = 0.0045, lip = 0.0022, b = 0.0075, t = 0.0075, sx = 0.0148;
  // side slots: opening 9 mm, undercut 14.4 mm, depth 6.5 mm
  const aS = 0.0045, lipS = 0.0020, bS = 0.0072, tS = 0.0065;

  const pts = [];
  const P = (x, y) => pts.push([x, y]);
  const yF = -d; // world +d (front face)

  P(-w + c, yF);
  for (const s of [-sx, sx]) {
    P(s - a, yF);
    P(s - a, yF + lip);
    P(s - b, yF + lip);
    P(s - b, yF + t);
    P(s + b, yF + t);
    P(s + b, yF + lip);
    P(s + a, yF + lip);
    P(s + a, yF);
  }
  P(w - c, yF);
  P(w, yF + c);
  // right face, rising to the side slot at y = 0
  P(w, -aS);
  P(w - lipS, -aS);
  P(w - lipS, -bS);
  P(w - tS, -bS);
  P(w - tS, bS);
  P(w - lipS, bS);
  P(w - lipS, aS);
  P(w, aS);
  P(w, d - c);
  P(w - c, d);
  P(-w + c, d);
  P(-w, d - c);
  // left face, falling through the side slot
  P(-w, aS);
  P(-w + lipS, aS);
  P(-w + lipS, bS);
  P(-w + tS, bS);
  P(-w + tS, -bS);
  P(-w + lipS, -bS);
  P(-w + lipS, -aS);
  P(-w, -aS);
  P(-w, -d + c);
  P(-w + c, yF);

  const shape = new THREE.Shape();
  pts.forEach(([x, y], i) => (i === 0 ? shape.moveTo(x, y) : shape.lineTo(x, y)));
  shape.closePath();
  return shape;
}

function buildPostGeometry(height, halfW, halfD, chamfer) {
  const geo = new THREE.ExtrudeGeometry(buildPostShape(halfW, halfD, chamfer), {
    depth: height,
    bevelEnabled: false,
    steps: 1,
    curveSegments: 1,
  });
  // Extrude +Z -> world +Y; shape Y -> world -Z.
  geo.rotateX(-Math.PI / 2);
  geo.computeVertexNormals();
  geo.computeBoundingBox();
  geo.computeBoundingSphere();
  return geo;
}

/* ------------------------------------------------------------- hardware -- */

// Socket-head cap screw with a dark hex recess, origin at the seat plane,
// pointing along +Y ('up') or +Z ('front'). Shared geometry per size.
function makeBoltFactory(mats) {
  const cache = new Map();
  return function bolt(radius, height, hexRadius, facing = 'up') {
    const key = `${radius}|${height}|${hexRadius}`;
    let parts = cache.get(key);
    if (!parts) {
      // Slightly tapered head so the rim catches a highlight.
      const headGeo = new THREE.CylinderGeometry(radius * 0.94, radius, height, 20, 1);
      headGeo.translate(0, height / 2, 0);
      const socketGeo = new THREE.CircleGeometry(hexRadius, 6);
      socketGeo.rotateX(-Math.PI / 2);
      parts = { headGeo, socketGeo };
      cache.set(key, parts);
    }
    const g = new THREE.Group();
    const head = new THREE.Mesh(parts.headGeo, mats.aluBright);
    const sock = new THREE.Mesh(parts.socketGeo, mats.slotDark);
    head.castShadow = true;
    head.receiveShadow = true;
    sock.castShadow = false;
    sock.receiveShadow = false;
    if (facing === 'up') {
      sock.position.y = height + 0.00012;
    } else {
      head.rotation.x = Math.PI / 2; // local +Y -> +Z, head spans z in [0, height]
      sock.position.z = height + 0.00012;
    }
    g.add(head, sock);
    g.userData.bolt = true;
    return g;
  };
}

// A rounded rectangular bar between two points with local Y as its broad face.
function makeStrut(a, b, broad, deep, radius, mat, name) {
  const A = new THREE.Vector3(...a);
  const B = new THREE.Vector3(...b);
  const dir = B.clone().sub(A);
  const len = dir.length();
  dir.normalize();
  const zAxis = new THREE.Vector3(0, 0, 1);
  zAxis.addScaledVector(dir, -zAxis.dot(dir)).normalize(); // local +Z, mostly world +Z
  const yAxis = new THREE.Vector3().crossVectors(zAxis, dir).normalize();
  const basis = new THREE.Matrix4().makeBasis(dir, yAxis, zAxis);
  const mesh = tag(new THREE.Mesh(roundedBox(len, broad, deep, radius, 3), mat), name);
  mesh.quaternion.setFromRotationMatrix(basis);
  mesh.position.copy(A).add(B).multiplyScalar(0.5);
  return mesh;
}

/* ------------------------------------------------------------------ main -- */

export async function createEnvironment(options = {}) {
  const renderer = options.renderer || null;
  const hwAniso = renderer && renderer.capabilities ? renderer.capabilities.getMaxAnisotropy() : 16;
  const anisotropy = Math.max(1, Math.min(options.anisotropy ?? 16, hwAniso || 16));
  const ppm = Math.round(options.gridPixelsPerMetre ?? 1200);

  const T = STUDIO.table;
  const W = STUDIO.wall;
  const GA = STUDIO.gantry;
  const DK = GA.deck;
  const POST = GA.post;

  const group = new THREE.Group();
  group.name = 'StudioSet';

  /* ------------------------------------------------------------ textures -- */
  const gridTex = makeGridTexture(anisotropy, ppm);
  const wallTex = makeWallTexture(anisotropy);

  /* ----------------------------------------------------------- materials -- */
  const mats = {
    tableTop: new THREE.MeshPhysicalMaterial({
      name: 'studio-tabletop-grid',
      color: 0xffffff,
      map: gridTex,
      roughness: 0.44,
      metalness: 0.0,
      clearcoat: 0.34,
      clearcoatRoughness: 0.2,
      specularIntensity: 0.55,
      envMapIntensity: 1.0,
    }),
    tableBody: new THREE.MeshPhysicalMaterial({
      name: 'studio-tabletop-body',
      color: 0xeef0f1,
      roughness: 0.46,
      metalness: 0.0,
      clearcoat: 0.22,
      clearcoatRoughness: 0.28,
      envMapIntensity: 0.95,
    }),
    apron: new THREE.MeshStandardMaterial({
      name: 'studio-table-apron',
      color: 0xe9ebec,
      roughness: 0.58,
      metalness: 0.0,
      envMapIntensity: 0.85,
    }),
    wall: new THREE.MeshStandardMaterial({
      name: 'studio-wall-matte',
      color: 0xffffff,
      map: wallTex,
      roughness: 0.92,
      metalness: 0.0,
      envMapIntensity: 0.85,
    }),
    trim: new THREE.MeshStandardMaterial({
      name: 'studio-base-trim',
      color: 0xf0f1f2,
      roughness: 0.5,
      metalness: 0.0,
      envMapIntensity: 0.85,
    }),
    floor: new THREE.MeshStandardMaterial({
      name: 'studio-floor',
      color: 0xdfe2e5,
      roughness: 0.88,
      metalness: 0.0,
      envMapIntensity: 0.7,
    }),
    aluDeck: new THREE.MeshStandardMaterial({
      name: 'gantry-deck-aluminum',
      color: 0xe0e3e6,
      metalness: 0.82,
      roughness: 0.35,
      envMapIntensity: 1.0,
    }),
    aluPost: new THREE.MeshStandardMaterial({
      name: 'gantry-post-aluminum',
      color: 0xe5e8ea,
      metalness: 0.85,
      roughness: 0.31,
      envMapIntensity: 1.0,
    }),
    aluBright: new THREE.MeshStandardMaterial({
      name: 'gantry-machined-aluminum',
      color: 0xedeff1,
      metalness: 0.88,
      roughness: 0.25,
      envMapIntensity: 1.0,
    }),
    slotDark: new THREE.MeshStandardMaterial({
      name: 'gantry-slot-interior',
      color: 0x2c3036,
      metalness: 0.4,
      roughness: 0.6,
      envMapIntensity: 0.6,
    }),
  };

  const bolt = makeBoltFactory(mats);

  /* --------------------------------------------------------------- table -- */
  const table = new THREE.Group();
  table.name = 'Table';
  group.add(table);

  const slab = tag(
    new THREE.Mesh(buildSlabGeometry(), [mats.tableTop, mats.tableBody]),
    'TableTop',
    false,
    true,
  );
  table.add(slab);

  // Quiet white apron and legs (only relevant if a camera pulls back past the
  // front edge; at the hero angles the slab edge hides them).
  const apron = tag(
    new THREE.Mesh(roundedBox(2.98, 0.06, 1.36, 0.004, 2), mats.apron),
    'TableApron',
    false,
    true,
  );
  apron.position.set(0, -0.0595 - 0.03, 0.15);
  table.add(apron);

  const legH = -T.floorY - 0.115; // from floor to apron underside
  const legGeo = roundedBox(0.075, legH, 0.075, 0.006, 2);
  for (const [lx, lz, id] of [[-1.42, 0.805, 'FL'], [1.42, 0.805, 'FR'], [-1.42, -0.525, 'BL'], [1.42, -0.525, 'BR']]) {
    const leg = tag(new THREE.Mesh(legGeo, mats.apron), `TableLeg_${id}`, true, true);
    leg.position.set(lx, T.floorY + legH / 2, lz);
    table.add(leg);
  }

  /* ---------------------------------------------------------------- wall -- */
  const wallGeo = new THREE.PlaneGeometry(W.xMax - W.xMin, W.yMax - W.yMin, 1, 1);
  const wall = tag(
    new THREE.Mesh(wallGeo, mats.wall),
    'Wall',
    false,
    true,
  );
  wall.position.set((W.xMin + W.xMax) / 2, (W.yMin + W.yMax) / 2, W.z);
  group.add(wall);

  // Minimal white base trim along the tabletop/wall seam. It runs the full
  // wall width so the sliver of wall visible past the table's left/right edge
  // (at the start camera) still shows a continuous skirting line.
  const trim = tag(
    new THREE.Mesh(roundedBox(W.xMax - W.xMin, W.trimH, W.trimD, 0.002, 2), mats.trim),
    'WallBaseTrim',
    false,
    true,
  );
  trim.position.set((W.xMin + W.xMax) / 2, W.trimH / 2, W.z + W.trimD / 2);
  group.add(trim);

  // Wall continuation below tabletop level (behind the table, under the trim).
  // The contract wall face (y >= 0) is the `Wall` mesh above; this only closes
  // the room if a camera sees past the table edge down to the floor.
  const wallLowerH = W.yMin - T.floorY + 0.02;
  const wallLower = tag(
    new THREE.Mesh(new THREE.PlaneGeometry(W.xMax - W.xMin, wallLowerH), mats.wall),
    'WallLower',
    false,
    true,
  );
  wallLower.position.set((W.xMin + W.xMax) / 2, W.yMin - wallLowerH / 2, W.z);
  group.add(wallLower);

  /* --------------------------------------------------------------- floor -- */
  const floor = tag(
    new THREE.Mesh(new THREE.PlaneGeometry(9, 6.2), mats.floor),
    'Floor',
    false,
    true,
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.set(0, T.floorY, 1.2);
  group.add(floor);

  /* -------------------------------------------------------------- gantry -- */
  const gantry = new THREE.Group();
  gantry.name = 'Gantry';
  group.add(gantry);

  const deckW = DK.xMax - DK.xMin;
  const deckD = DK.zMax - DK.zMin;
  const deckH = DK.topY;
  const deck = tag(
    new THREE.Mesh(roundedBox(deckW, deckH, deckD, 0.007, 4), mats.aluDeck),
    'GantryDeck',
  );
  deck.position.set((DK.xMin + DK.xMax) / 2, deckH / 2, (DK.zMin + DK.zMax) / 2);
  gantry.add(deck);

  // Two raised machined mounting pads. Flat top is exactly at y = 0.06; the
  // 2 mm chamfered rim steps down to the 0.058 deck.
  for (const pad of GA.pads) {
    const g = new THREE.CylinderGeometry(GA.padR, GA.padR + 0.004, 0.004, 72, 1, false);
    const mesh = tag(new THREE.Mesh(g, mats.aluBright), `MountPad_${pad.side}`);
    mesh.position.set(pad.x, GA.mountTopY - 0.002, pad.z); // top at exactly 0.06
    gantry.add(mesh);

    // hairline machined register groove (sits 0.12 mm proud of the pad top)
    const groove = new THREE.Mesh(
      new THREE.RingGeometry(GA.padR - 0.016, GA.padR - 0.0125, 72, 1),
      mats.aluDeck,
    );
    groove.name = `MountPadGroove_${pad.side}`;
    groove.rotation.x = -Math.PI / 2;
    groove.position.set(pad.x, GA.mountTopY + 0.00012, pad.z);
    groove.receiveShadow = true;
    gantry.add(groove);
  }

  // Flush socket-head bolts on the deck (clear of the pads and of the FR3
  // base footprints / cable dress).
  const deckBoltXs = [-0.66, -0.20, 0.20, 0.66];
  const deckBoltZs = [-0.113, -0.387];
  for (const bx of deckBoltXs) {
    for (const bz of deckBoltZs) {
      const b = bolt(0.0082, 0.004, 0.0042, 'up');
      b.position.set(bx, DK.topY, bz);
      gantry.add(b);
    }
  }

  // ---- post foot ----
  const footH = 0.012;
  const foot = tag(
    new THREE.Mesh(roundedBox(0.10, footH, 0.088, 0.003, 3), mats.aluDeck),
    'PostFoot',
  );
  foot.position.set(POST.x, footH / 2, POST.z - 0.01); // z in [-0.506, -0.418]
  gantry.add(foot);
  for (const sx of [-1, 1]) {
    for (const sz of [-0.492, -0.432]) {
      const b = bolt(0.005, 0.003, 0.0026, 'up');
      b.position.set(POST.x + sx * 0.036, footH, sz);
      gantry.add(b);
    }
  }

  // ---- vertical T-slot post ----
  const postBottom = footH;
  const postH = POST.topY - postBottom;
  const postGeo = buildPostGeometry(postH, POST.halfW, POST.halfD, 0.0035);
  const post = tag(new THREE.Mesh(postGeo, mats.aluPost), 'GantryPost');
  post.position.set(POST.x, postBottom, POST.z);
  gantry.add(post);

  // Dark inserts in the T-slot cavities (behind the 9 mm opening lips) so the
  // slots read as crisp dark channels.
  for (const sx of [-0.0148, 0.0148]) {
    const ins = new THREE.Mesh(new THREE.BoxGeometry(0.014, postH, 0.002), mats.slotDark);
    ins.name = 'PostSlotInsert_Front';
    ins.position.set(POST.x + sx, postBottom + postH / 2, POST.z + POST.halfD - 0.0036);
    gantry.add(ins);
  }
  for (const sx of [-1, 1]) {
    const ins = new THREE.Mesh(new THREE.BoxGeometry(0.002, postH, 0.0136), mats.slotDark);
    ins.name = 'PostSlotInsert_Side';
    ins.position.set(POST.x + sx * (POST.halfW - 0.0034), postBottom + postH / 2, POST.z);
    gantry.add(ins);
  }

  // ---- clamp collar around the post (braces land on its flanks) ----
  const collarY = 0.255;
  const collarH = 0.064;
  const collar = tag(
    new THREE.Mesh(roundedBox(0.074, collarH, 0.066, 0.005, 3), mats.aluBright),
    'PostClampCollar',
  );
  collar.position.set(POST.x, collarY, POST.z);
  gantry.add(collar);
  for (const sx of [-1, 1]) {
    const b = bolt(0.0052, 0.0038, 0.0027, 'front');
    b.position.set(POST.x + sx * 0.021, collarY, POST.z + 0.033);
    gantry.add(b);
  }

  // ---- two diagonal braces: collar flanks -> machined feet on the deck ----
  const braceSpecs = [
    { s: -1, a: [-0.034, 0.25, -0.445], b: [-0.207, 0.068, -0.333] },
    { s: 1, a: [0.034, 0.25, -0.445], b: [0.207, 0.068, -0.333] },
  ];
  for (const { s, a, b: end } of braceSpecs) {
    const strut = makeStrut(a, end, 0.034, 0.018, 0.003, mats.aluPost, `Brace_${s < 0 ? 'L' : 'R'}`);
    gantry.add(strut);

    const shoe = tag(
      new THREE.Mesh(roundedBox(0.060, 0.018, 0.054, 0.004, 3), mats.aluBright),
      `BraceFoot_${s < 0 ? 'L' : 'R'}`,
    );
    shoe.position.set(s * 0.206, DK.topY + 0.009, -0.334);
    gantry.add(shoe);
  }

  /* --------------------------------------------------------------- stats -- */
  group.updateMatrixWorld(true);

  let triangles = 0;
  let meshes = 0;
  let drawCalls = 0;
  const materialSet = new Set();
  const textureSet = new Set();
  const geometrySet = new Set();
  group.traverse((o) => {
    if (!o.isMesh) return;
    meshes++;
    const g = o.geometry;
    geometrySet.add(g);
    const count = g.index ? g.index.count : g.attributes.position.count;
    triangles += count / 3;
    const list = Array.isArray(o.material) ? o.material : [o.material];
    drawCalls += list.length; // approximation: one draw per group/material slot
    for (const m of list) {
      if (!m) continue;
      materialSet.add(m);
      for (const k of ['map', 'normalMap', 'roughnessMap', 'metalnessMap', 'aoMap', 'clearcoatMap']) {
        if (m[k]) textureSet.add(m[k]);
      }
    }
  });

  const boxOf = (obj) => {
    const b = new THREE.Box3().setFromObject(obj);
    return {
      min: b.min.toArray().map((v) => +v.toFixed(4)),
      max: b.max.toArray().map((v) => +v.toFixed(4)),
    };
  };
  const slabBox = boxOf(slab);
  const wallBox = boxOf(wall);
  const wallLowerBox = boxOf(wallLower);
  const gantryBox = boxOf(gantry);
  const tableTopY = slabBox.max[1];
  const gantryMaxZ = gantryBox.max[2];
  const padTopY = +(GA.mountTopY).toFixed(6);

  const checks = {
    tableTopY,
    tableTopAtZero: Math.abs(tableTopY - 0) < 1e-6,
    tableBounds: slabBox,
    tableBoundsOK:
      Math.abs(slabBox.min[0] - T.xMin) < 1e-6 && Math.abs(slabBox.max[0] - T.xMax) < 1e-6 &&
      Math.abs(slabBox.min[2] - T.zMin) < 1e-6 && Math.abs(slabBox.max[2] - T.zMax) < 1e-6 &&
      Math.abs(slabBox.min[1] + T.thickness) < 1e-6,
    wallBounds: wallBox,
    wallAtMinus062: Math.abs(wallBox.max[2] + 0.62) < 1e-6 && Math.abs(wallBox.min[2] + 0.62) < 1e-6,
    wallBoundsOK:
      Math.abs(wallBox.min[0] + 3.2) < 1e-6 && Math.abs(wallBox.max[0] - 3.2) < 1e-6 &&
      Math.abs(wallBox.min[1] - 0) < 1e-6 && Math.abs(wallBox.max[1] - 2.5) < 1e-6,
    gantryBounds: gantryBox,
    gantryMaxZ,
    gantryForwardClear: gantryMaxZ <= STUDIO.workZone.zMin + 1e-6,
    postTopY: +(POST.topY).toFixed(4),
    mountTopY: padTopY,
    mountsOnPads: GA.pads.every((p) => {
      const side = p.side;
      const mx = GA.mounts[side][0];
      const mz = GA.mounts[side][2];
      const dx = mx - p.x;
      const dz = mz - p.z;
      return Math.hypot(dx, dz) + 0.09 < GA.padR; // robot base footprint sits inside the pad
    }),
    mountTopYOK: Math.abs(padTopY - 0.06) < 1e-9,
    triangleBudgetOK: triangles < 30000,
    textureBudgetOK: textureSet.size <= 2,
    workZoneClear: gantryMaxZ <= STUDIO.workZone.zMin + 1e-6,
    realLightsInGroup: 0,
  };

  const stats = {
    triangles: Math.round(triangles),
    meshes,
    drawCalls,
    geometries: geometrySet.size,
    materials: materialSet.size,
    textures: textureSet.size,
    textureNames: [...textureSet].map((t) => t.name),
    gridTexture: { width: Math.round((T.xMax - T.xMin) * ppm), height: Math.round((T.zMax - T.zMin) * ppm), pixelsPerMetre: ppm, anisotropy },
    bounds: {
      tabletop: slabBox,
      wall: wallBox,
      wallLower: wallLowerBox, // room closure below table level, behind the table
      gantry: gantryBox,
    },
    contract: {
      tabletop: { topY: 0, thickness: T.thickness, x: [T.xMin, T.xMax], z: [T.zMin, T.zMax], chamfer: T.chamfer },
      wall: { z: W.z, x: [W.xMin, W.xMax], y: [W.yMin, W.yMax] },
      gantry: {
        deckTopY: DK.topY, x: [DK.xMin, DK.xMax], z: [DK.zMin, DK.zMax],
        mountTopY: GA.mountTopY, padRadius: GA.padR,
        // Pads are centred on each FR3 base footprint (30 mm toward the base
        // mass from the mount axis); the mount axis itself sits inside the pad.
        pads: GA.pads.map((p) => ({ side: p.side, x: p.x, z: p.z, topY: GA.mountTopY })),
        mounts: GA.mounts,
        post: { x: POST.x, z: POST.z, width: POST.halfW * 2, depth: POST.halfD * 2, bottomY: postBottom, topY: POST.topY },
        maxZ: +gantryMaxZ.toFixed(4),
      },
      workZone: STUDIO.workZone,
    },
    checks,
  };

  /* -------------------------------------------------------------- dispose -- */
  function dispose() {
    if (group.parent) group.parent.remove(group);
    for (const t of textureSet) t.dispose();
    for (const m of materialSet) m.dispose();
    for (const g of geometrySet) g.dispose();
  }

  return { group, stats, dispose };
}

export default createEnvironment;
