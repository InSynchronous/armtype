// Procedural white-and-cyan collaborative robot arm for the letter-sorting scene.
//
// Public API:
//   createRobotArm(side, options?) -> {
//     group,                       // THREE.Group positioned at ARM.mounts[side]; add to scene
//     setPose(q, jaw),             // q = [q0..q4] radians, jaw = 0 closed .. 1 open
//     staticGroup, root, yawGroup, shoulderPivot, elbowPivot, wristPivot, toolRot, fingers
//   }
//   createArmMaterials()           // shared PBR material set (cached)
//
// Kinematics (mirrors src/config.js ARM exactly):
//   group @ mount
//     staticGroup                  fixed flange / bolts / bearing collar
//     yawGroup                     rot.y = q0, turntable
//       shoulderPivot @ ARM.shoulderOffset, rot.x = -q1  (barrel axis X, upper arm along +Z)
//         elbowPivot @ (0,0,L1), rot.x = -q2             (barrel axis X, forearm along +Z)
//           wristPivot @ (0,0,L2), rot.x = -q3           (barrel axis X, tool along +Z)
//             toolRot, rot.z = q4  (gripper body + fingers along +Z, EE at [0,0,Lg])
//
// Design language: clean continuous white links, moderately sized graphite joint
// barrels (lighter graphite so highlights read), big glossy cyan dome caps with
// machined silver rims, thin black cable loops diving into the joint housings,
// one slim cyan status ring near the wrist end of the forearm, and a dark
// two-finger parallel gripper with light rubber pads.
//
// Geometry is built once (merged per rigid body + material) and shared by both arms.

import * as THREE from 'three';
import { ARM, LETTER } from './config.js';

const PI = Math.PI;
const DEG = PI / 180;

/* ============================================================================
 * Materials
 * ========================================================================== */

let _materials = null;

/** Shared material set for the robot arms. Tuned for ACES tone mapping + IBL. */
export function createArmMaterials() {
  if (_materials) return _materials;
  const std = (o) => new THREE.MeshStandardMaterial(o);
  const phys = (o) => new THREE.MeshPhysicalMaterial(o);
  _materials = {
    white: phys({
      name: 'arm-white',
      color: 0xf3f5f7,
      roughness: 0.27,
      metalness: 0.0,
      clearcoat: 0.42,
      clearcoatRoughness: 0.2,
      envMapIntensity: 1.0,
    }),
    graphite: phys({
      name: 'arm-graphite',
      color: 0x3a4048,
      roughness: 0.37,
      metalness: 0.55,
      clearcoat: 0.28,
      clearcoatRoughness: 0.32,
      envMapIntensity: 1.2,
    }),
    graphiteLight: std({
      name: 'arm-graphite-light',
      color: 0x47505a,
      roughness: 0.35,
      metalness: 0.52,
      envMapIntensity: 1.15,
    }),
    graphiteDark: std({
      name: 'arm-graphite-dark',
      color: 0x20242a,
      roughness: 0.46,
      metalness: 0.4,
      envMapIntensity: 0.9,
    }),
    cyan: phys({
      name: 'arm-cyan',
      color: 0x54cfee,
      roughness: 0.17,
      metalness: 0.0,
      clearcoat: 0.65,
      clearcoatRoughness: 0.09,
      emissive: 0x1b7f98,
      emissiveIntensity: 0.14,
      envMapIntensity: 1.15,
    }),
    silver: std({
      name: 'arm-silver',
      color: 0xd8dce1,
      roughness: 0.25,
      metalness: 1.0,
      envMapIntensity: 1.3,
    }),
    aluminum: std({
      name: 'arm-aluminum',
      color: 0xb9bfc7,
      roughness: 0.38,
      metalness: 0.92,
      envMapIntensity: 1.2,
    }),
    rubber: std({
      name: 'arm-pad-rubber',
      color: 0xcdd2d7,
      roughness: 0.6,
      metalness: 0.06,
      envMapIntensity: 0.9,
    }),
    cable: std({
      name: 'arm-cable',
      color: 0x15181c,
      roughness: 0.55,
      metalness: 0.15,
      envMapIntensity: 0.7,
    }),
    led: std({
      name: 'arm-led',
      color: 0x2fbbe0,
      roughness: 0.32,
      metalness: 0.0,
      emissive: 0x109fca,
      emissiveIntensity: 0.85,
      envMapIntensity: 0.5,
    }),
  };
  return _materials;
}

/* ============================================================================
 * Geometry utilities
 * ========================================================================== */

function applyXform(geo, xf) {
  if (!xf) return geo;
  if (xf.p || xf.r || xf.s !== undefined) {
    const m = new THREE.Matrix4();
    if (xf.r) m.makeRotationFromEuler(new THREE.Euler(xf.r[0], xf.r[1], xf.r[2], 'XYZ'));
    if (xf.s !== undefined) {
      const v = Array.isArray(xf.s) ? new THREE.Vector3(xf.s[0], xf.s[1], xf.s[2]) : new THREE.Vector3(xf.s, xf.s, xf.s);
      m.scale(v);
    }
    if (xf.p) m.setPosition(xf.p[0], xf.p[1], xf.p[2]);
    geo.applyMatrix4(m);
  }
  return geo;
}

/**
 * Analytic solid of revolution around +Y from a profile [[t, r], ...] with t
 * increasing. Normals come from the 2D profile tangent, so shading is smooth
 * and free of lathe seam artifacts.
 */
function revolveY(profile, segments = 48) {
  const n = profile.length;
  const rows = segments + 1;
  const count = rows * n;
  const pos = new Float32Array(count * 3);
  const nor = new Float32Array(count * 3);
  const uv = new Float32Array(count * 2);
  const tn = new Array(n);
  for (let j = 0; j < n; j++) {
    let a = profile[Math.max(0, j - 1)];
    let b = profile[Math.min(n - 1, j + 1)];
    let dt = b[0] - a[0];
    let dr = b[1] - a[1];
    if (Math.abs(dt) + Math.abs(dr) < 1e-12) {
      a = profile[Math.max(0, j - 2)];
      b = profile[Math.min(n - 1, j + 2)];
      dt = b[0] - a[0];
      dr = b[1] - a[1];
    }
    const len = Math.hypot(dt, dr) || 1;
    tn[j] = [-dr / len, dt / len];
  }
  let k = 0;
  for (let i = 0; i < rows; i++) {
    const phi = (i / segments) * PI * 2;
    const sp = Math.sin(phi);
    const cp = Math.cos(phi);
    for (let j = 0; j < n; j++) {
      const t = profile[j][0];
      const r = profile[j][1];
      pos[k * 3] = r * sp;
      pos[k * 3 + 1] = t;
      pos[k * 3 + 2] = r * cp;
      const nt = tn[j][0];
      const nr = tn[j][1];
      nor[k * 3] = nr * sp;
      nor[k * 3 + 1] = nt;
      nor[k * 3 + 2] = nr * cp;
      uv[k * 2] = i / segments;
      uv[k * 2 + 1] = j / (n - 1);
      k++;
    }
  }
  const idx = [];
  for (let i = 0; i < segments; i++) {
    for (let j = 0; j < n - 1; j++) {
      const a = i * n + j;
      const b = (i + 1) * n + j;
      const c = i * n + j + 1;
      const d = (i + 1) * n + j + 1;
      idx.push(a, b, d, a, d, c);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
  g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  g.setIndex(idx);
  return g;
}

const revolveX = (profile, segments = 48) => revolveY(profile, segments).rotateZ(-PI / 2);
const revolveZ = (profile, segments = 48) => revolveY(profile, segments).rotateX(PI / 2);

/** Ring band around +Z from zc-hw to zc+hw, outer radius rOut, bore rIn. */
function ringZ(zc, hw, rIn, rOut, chamfer = 0.0012, segments = 52) {
  const c = Math.min(chamfer, hw * 0.8, (rOut - rIn) * 0.4);
  return revolveZ(
    [
      [zc - hw, rIn],
      [zc - hw, rOut - c],
      [zc - hw + c, rOut],
      [zc + hw - c, rOut],
      [zc + hw, rOut - c],
      [zc + hw, rIn],
    ],
    segments
  );
}

function smoothFlare(z0, z1, r0, r1, n = 10) {
  const pts = [];
  for (let i = 0; i <= n; i++) {
    const s = i / n;
    const k = s * s * s * (s * (s * 6 - 15) + 10); // smootherstep
    pts.push([z0 + (z1 - z0) * s, r0 + (r1 - r0) * k]);
  }
  return pts;
}

function roundedRectShape(w, h, r) {
  const s = new THREE.Shape();
  const x = -w / 2;
  const y = -h / 2;
  r = Math.max(1e-4, Math.min(r, w / 2 - 1e-4, h / 2 - 1e-4));
  s.moveTo(x + r, y);
  s.lineTo(x + w - r, y);
  s.absarc(x + w - r, y + r, r, -PI / 2, 0, false);
  s.lineTo(x + w, y + h - r);
  s.absarc(x + w - r, y + h - r, r, 0, PI / 2, false);
  s.lineTo(x + r, y + h);
  s.absarc(x + r, y + h - r, r, PI / 2, PI, false);
  s.lineTo(x, y + r);
  s.absarc(x + r, y + r, r, PI, PI * 1.5, false);
  return s;
}

/**
 * Smooth normals with crease angle for hard-surface extruded geometry: bevel
 * facets blend, flat faces and 90-degree walls stay crisp.
 */
function creasedNormals(geo, creaseAngle = 0.92) {
  const pos = geo.attributes.position;
  const count = pos.count;
  const face = new Float32Array(count * 3);
  const a = new THREE.Vector3();
  const b = new THREE.Vector3();
  const c = new THREE.Vector3();
  for (let i = 0; i < count; i += 3) {
    a.fromBufferAttribute(pos, i);
    b.fromBufferAttribute(pos, i + 1).sub(a);
    c.fromBufferAttribute(pos, i + 2).sub(a);
    b.cross(c);
    const l = b.length() || 1;
    b.multiplyScalar(1 / l);
    for (let k = 0; k < 3; k++) {
      face[(i + k) * 3] = b.x;
      face[(i + k) * 3 + 1] = b.y;
      face[(i + k) * 3 + 2] = b.z;
    }
  }
  const map = new Map();
  const Q = 1e5;
  for (let i = 0; i < count; i++) {
    const key = Math.round(pos.getX(i) * Q) + ',' + Math.round(pos.getY(i) * Q) + ',' + Math.round(pos.getZ(i) * Q);
    let arr = map.get(key);
    if (!arr) map.set(key, (arr = []));
    arr.push(i);
  }
  const out = new Float32Array(count * 3);
  const cosT = Math.cos(creaseAngle);
  for (const arr of map.values()) {
    for (const i of arr) {
      const fx = face[i * 3];
      const fy = face[i * 3 + 1];
      const fz = face[i * 3 + 2];
      let nx = 0;
      let ny = 0;
      let nz = 0;
      for (const j of arr) {
        const gx = face[j * 3];
        const gy = face[j * 3 + 1];
        const gz = face[j * 3 + 2];
        if (fx * gx + fy * gy + fz * gz >= cosT) {
          nx += gx;
          ny += gy;
          nz += gz;
        }
      }
      const l = Math.hypot(nx, ny, nz) || 1;
      out[i * 3] = nx / l;
      out[i * 3 + 1] = ny / l;
      out[i * 3 + 2] = nz / l;
    }
  }
  geo.setAttribute('normal', new THREE.BufferAttribute(out, 3));
  return geo;
}

/** Rounded, beveled box: X = w, Y = h, Z = d, centered on origin. */
function roundedBoxZ(w, h, d, r = 0.01, bevel = 0.004, bevelSegments = 3) {
  const b = Math.min(bevel, d / 2 - 1e-4, w / 4, h / 4);
  const shape = roundedRectShape(w - 2 * b, h - 2 * b, Math.max(1e-4, r - b));
  const depth = Math.max(1e-4, d - 2 * b);
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth,
    bevelEnabled: b > 1e-5,
    bevelThickness: b,
    bevelSize: b,
    bevelSegments,
    curveSegments: 8,
    steps: 1,
  });
  geo.translate(0, 0, -depth / 2);
  return creasedNormals(geo);
}

/** Rounded slab lying flat in XZ: X = w, Z = d, thickness Y = h, centered. */
function roundedPlate(w, d, h, r = 0.01, bevel = 0.004, bevelSegments = 3) {
  return roundedBoxZ(w, d, h, r, bevel, bevelSegments).rotateX(PI / 2);
}

/**
 * Extrude a 2D profile given in the YZ plane (points [y, z]) along X to a
 * total width, with beveled edges and optional through-holes in the profile.
 */
function extrudeYZ(points, width, bevel = 0.002, holes = []) {
  const shape = new THREE.Shape();
  points.forEach(([u, v], i) => (i === 0 ? shape.moveTo(u, v) : shape.lineTo(u, v)));
  shape.closePath();
  for (const h of holes) {
    const path = new THREE.Path();
    h.forEach(([u, v], i) => (i === 0 ? path.moveTo(u, v) : path.lineTo(u, v)));
    path.closePath();
    shape.holes.push(path);
  }
  const b = Math.min(bevel, width / 2 - 1e-4);
  const depth = width - 2 * b;
  const geo = new THREE.ExtrudeGeometry(shape, {
    depth,
    bevelEnabled: b > 1e-5,
    bevelThickness: b,
    bevelSize: b,
    bevelSegments: 3,
    curveSegments: 6,
    steps: 1,
  });
  // (x=u, y=v, z=w) -> (X=w, Y=u, Z=v)
  geo.applyMatrix4(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0)));
  geo.translate(-(width / 2), 0, 0);
  return creasedNormals(geo);
}

/** Hex bolt head along +Y with base at y = 0. Flat shaded for crisp hex faces. */
function hexBoltGeo(r, h) {
  let g = new THREE.CylinderGeometry(r, r, h, 6, 1, false);
  g.translate(0, h / 2, 0);
  g = g.toNonIndexed();
  g.computeVertexNormals();
  return g;
}

/** Orient a +Y-built part along `dir` and translate it to `pos`. */
function placeOnAxis(geo, pos, dir) {
  const d = new THREE.Vector3(dir[0], dir[1], dir[2]).normalize();
  geo.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), d));
  geo.translate(pos[0], pos[1], pos[2]);
  return geo;
}

/** Torus with axis along X / Y / Z. */
function torusGeo(axis, R, tube, tubular = 60, radial = 12) {
  const g = new THREE.TorusGeometry(R, tube, radial, tubular);
  if (axis === 'x') g.rotateY(PI / 2);
  else if (axis === 'y') g.rotateX(PI / 2);
  return g;
}

/** Merge geometries into one non-indexed BufferGeometry (position/normal/uv). */
function mergeGeos(geos) {
  const list = geos.map((g) => (g.index ? g.toNonIndexed() : g));
  let total = 0;
  for (const g of list) total += g.attributes.position.count;
  const pos = new Float32Array(total * 3);
  const nor = new Float32Array(total * 3);
  const uv = new Float32Array(total * 2);
  let o = 0;
  for (const g of list) {
    const p = g.attributes.position;
    const n = g.attributes.normal;
    const u = g.attributes.uv;
    pos.set(p.array, o * 3);
    if (n) nor.set(n.array, o * 3);
    if (u) uv.set(u.array.subarray(0, p.count * 2), o * 2);
    o += p.count;
  }
  const out = new THREE.BufferGeometry();
  out.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  out.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
  out.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  out.computeBoundingSphere();
  out.computeBoundingBox();
  return out;
}

/* ============================================================================
 * Part builder
 * ========================================================================== */

class Part {
  constructor(name) {
    this.name = name;
    this.lists = new Map();
  }
  add(mat, geo, xf) {
    applyXform(geo, xf);
    let arr = this.lists.get(mat);
    if (!arr) this.lists.set(mat, (arr = []));
    arr.push(geo);
    return geo;
  }
  /** @returns {{name:string, meshes:Array<{mat:string, geometry:THREE.BufferGeometry}>}} */
  compile() {
    const meshes = [];
    for (const [mat, list] of this.lists) {
      meshes.push({ mat, geometry: mergeGeos(list) });
    }
    return { name: this.name, meshes };
  }
}

/* ============================================================================
 * Robot geometry
 * ========================================================================== */

// Joint barrel dimensions (radius, half-length)
const JOINT = {
  shoulder: { R: 0.081, hl: 0.088 },
  elbow: { R: 0.079, hl: 0.086 },
  wrist: { R: 0.067, hl: 0.074 },
};

// Link dimensions (L, tube radius, radius at flare ends, flare start/end along Z)
const LINK = {
  upper: { L: ARM.L1, R: 0.053, Re: 0.0445, zA: 0.05, zB: 0.13 },
  forearm: { L: ARM.L2, R: 0.05, Re: 0.042, zA: 0.05, zB: 0.13 },
};

const _smoother = (s) => s * s * s * (s * (s * 6 - 15) + 10);

/** Outer radius of a flared link tube at axial position z. */
function linkRadiusAt(link, z) {
  const { L, R, Re, zA, zB } = link;
  if (z <= zA || z >= L - zA) return Re;
  if (z < zB) return Re + (R - Re) * _smoother((z - zA) / (zB - zA));
  if (z > L - zB) return Re + (R - Re) * _smoother((L - z - zA) / (zB - zA));
  return R;
}

/**
 * Joint barrel along X centered at the origin, with a glossy cyan dome cap
 * (silver rim ring, raised hub, index tick, two hub bolts) on both ends.
 */
function addJoint(part, R, hl, segs = 64) {
  // --- graphite housing: chamfered end collars, waisted core, raised centre belt
  const prof = [
    [-hl, R - 0.014],
    [-hl + 0.002, R - 0.008],
    [-hl + 0.007, R - 0.0025],
    [-hl + 0.013, R],
    [-hl + 0.036, R],
    [-hl + 0.041, R - 0.005],
    [-0.02, R - 0.005],
    [-0.015, R - 0.0008],
    [0.015, R - 0.0008],
    [0.02, R - 0.005],
    [hl - 0.041, R - 0.005],
    [hl - 0.036, R],
    [hl - 0.013, R],
    [hl - 0.007, R - 0.0025],
    [hl - 0.002, R - 0.008],
    [hl, R - 0.014],
  ];
  part.add('graphite', revolveX(prof, segs));

  // --- caps (built at +X, mirrored to -X)
  const Rc = R - 0.014;
  const sc = Rc / 0.067; // relative to shoulder cap radius
  const H = 0.3 * Rc; // dome height
  const nCap = 44;
  const caps = [];

  // dome
  const dome = [
    [-0.013, Rc - 0.003],
    [-0.004, Rc - 0.0004],
    [0.0005, Rc],
  ];
  const steps = 10;
  for (let k = 1; k <= steps; k++) {
    const a = (k / steps) * (PI / 2);
    dome.push([0.0005 + H * Math.sin(a), k === steps ? 0 : Rc * Math.cos(a)]);
  }
  caps.push({ mat: 'cyan', geo: revolveX(dome, nCap) });

  // machined silver rim (high tessellation so it reads as a smooth turned ring)
  const rim = torusGeo('x', Rc + 0.0021 * sc + 0.0004, 0.0046 * sc + 0.0006, 92, 16);
  rim.translate(hl - 0.0008, 0, 0);
  caps.push({ mat: 'silver', geo: rim });

  // raised centre hub (same cyan, sculpted)
  const Rb = Rc * 0.42;
  const tDome = 0.0005 + H * Math.sqrt(1 - (Rb / Rc) ** 2);
  const hubRise = 0.0036 * sc + 0.0006;
  const top = tDome + hubRise;
  const hub = [
    [hl + top - 0.012, Rb],
    [hl + top - 0.0032 * sc, Rb],
    [hl + top - 0.001 * sc, Rb - 0.001 * sc],
    [hl + top + 0.0001, Rb - 0.0032 * sc],
    [hl + top + 0.0007, Rb - 0.0075 * sc],
    [hl + top + 0.0007, 0],
  ];
  caps.push({ mat: 'cyan', geo: revolveX(hub, nCap) });

  // dark index tick pointing radially along +Y
  const r0 = Rb * 0.28;
  const r1 = Rb * 0.82;
  const tick = new THREE.BoxGeometry(0.0018 * sc, r1 - r0, 0.0046 * sc);
  tick.translate(hl + top + 0.0011, (r0 + r1) / 2, 0);
  caps.push({ mat: 'graphiteDark', geo: tick });

  // four small silver bolts on the dome skirt (bolt-circle pattern around the hub)
  const rb = Rc * 0.56;
  const tb = 0.0005 + H * Math.sqrt(1 - (rb / Rc) ** 2);
  for (const deg of [45, 135, 225, 315]) {
    const a = deg * DEG;
    const g = hexBoltGeo(0.003 * sc + 0.0003, 0.002 * sc + 0.0004);
    placeOnAxis(g, [hl + tb - 0.0007, rb * Math.cos(a), rb * Math.sin(a)], [1, 0, 0]);
    caps.push({ mat: 'silver', geo: g });
  }

  for (const { mat, geo } of caps) {
    part.add(mat, geo);
    part.add(mat, geo.clone().rotateY(PI));
  }
}

/**
 * One continuous glossy white link along +Z: smoothly flared ends and a single
 * very subtle pale groove at the middle. No rings, bands or clamps.
 */
function addLink(part, link, { segs = 64 } = {}) {
  const { L, R, Re, zA, zB } = link;
  const mid = L / 2;
  const prof = [
    [zA, 0],
    ...smoothFlare(zA, zB, Re, R, 10),
    [mid - 0.0045, R],
    [mid - 0.0026, R - 0.0013],
    [mid + 0.0026, R - 0.0013],
    [mid + 0.0045, R],
    ...smoothFlare(L - zB, L - zA, R, Re, 10),
    [L - zA, 0],
  ];
  part.add('white', revolveZ(prof, segs));
}

/**
 * Thin black cable loop(s) running from one joint barrel to the next along +Z.
 * The cable hugs the white tube with a small lift mid-span and dives straight
 * into the joint housings at both ends (no clamp bands).
 */
function addCableLoop(part, link, { angles, cableR, gap = 0.0008, bow = 0.0012, zs, segs = 104 }) {
  const { L, zA, Re } = link;
  for (const aDeg of angles) {
    const a = aDeg * DEG;
    const sx = Math.sin(a);
    const cy = Math.cos(a);
    const pts = zs.map((z) => {
      let rho;
      if (z >= zA && z <= L - zA) {
        const t = (z - zA) / (L - 2 * zA);
        const s = Math.sin(PI * t);
        rho = linkRadiusAt(link, z) + cableR + gap + bow * s * s;
      } else {
        const d = z < zA ? zA - z : z - (L - zA);
        rho = Re + cableR + gap - Math.min(0.006, d * 0.4);
      }
      return new THREE.Vector3(rho * sx, rho * cy, z);
    });
    const curve = new THREE.CatmullRomCurve3(pts, false, 'centripetal');
    part.add('cable', new THREE.TubeGeometry(curve, segs, cableR, 8, false));
  }
}

/* ------------------------------- rigid parts ------------------------------- */

function buildStaticPart() {
  const p = new Part('static');
  // Aluminum mounting flange
  p.add('aluminum', roundedPlate(0.216, 0.216, 0.018, 0.024, 0.004, 3), { p: [0, 0.009, 0] });
  // Dark isolating plinth
  p.add('graphiteDark', roundedPlate(0.150, 0.150, 0.016, 0.034, 0.0035, 3), { p: [0, 0.022, 0] });
  // Fixed bearing collar (slimmer)
  p.add(
    'graphite',
    revolveY(
      [
        [0.026, 0],
        [0.026, 0.049],
        [0.028, 0.0522],
        [0.03, 0.053],
        [0.036, 0.053],
        [0.0375, 0.0515],
        [0.038, 0.048],
        [0.038, 0],
      ],
      64
    )
  );
  // Machined trim ring on the collar
  const trim = torusGeo('y', 0.0534, 0.003, 64, 12);
  trim.translate(0, 0.033, 0);
  p.add('silver', trim);
  // Bearing race (silver) between collar and turntable
  p.add(
    'silver',
    revolveY(
      [
        [0.034, 0],
        [0.034, 0.043],
        [0.036, 0.046],
        [0.044, 0.046],
        [0.047, 0.044],
        [0.047, 0],
      ],
      56
    )
  );
  // Front status LED with bezel on the plinth
  p.add('graphiteDark', roundedBoxZ(0.024, 0.0085, 0.005, 0.003, 0.0012, 2), { p: [0, 0.022, 0.0742] });
  p.add('led', roundedBoxZ(0.015, 0.0044, 0.004, 0.002, 0.0008, 2), { p: [0, 0.022, 0.0752] });
  // Four flange bolts with washers and hex sockets
  for (const sx of [1, -1]) {
    for (const sz of [1, -1]) {
      const bx = sx * 0.086;
      const bz = sz * 0.086;
      const washer = new THREE.CylinderGeometry(0.013, 0.013, 0.0022, 28);
      washer.translate(bx, 0.018 + 0.0011, bz);
      p.add('silver', washer);
      p.add('silver', placeOnAxis(hexBoltGeo(0.0086, 0.0062), [bx, 0.0201, bz], [0, 1, 0]));
      const dot = new THREE.CylinderGeometry(0.0038, 0.0038, 0.0008, 16);
      dot.translate(bx, 0.0265, bz);
      p.add('graphiteDark', dot);
    }
  }
  return p;
}

function buildYawPart() {
  const p = new Part('yaw');
  // Sleek rotary turntable disc
  p.add(
    'graphite',
    revolveY(
      [
        [0.047, 0],
        [0.047, 0.0605],
        [0.0485, 0.064],
        [0.056, 0.064],
        [0.0602, 0.0612],
        [0.062, 0.0565],
        [0.062, 0],
      ],
      72
    )
  );
  // Three socket bolts on the exposed rear of the turntable top
  for (const deg of [150, 180, 210]) {
    const a = deg * DEG;
    const rr = 0.047;
    const g = hexBoltGeo(0.004, 0.0022);
    placeOnAxis(g, [rr * Math.sin(a), 0.0618, rr * Math.cos(a)], [0, 1, 0]);
    p.add('silver', g);
  }
  return p;
}

function buildUpperPart() {
  const p = new Part('upper');
  addJoint(p, JOINT.shoulder.R, JOINT.shoulder.hl, 64);
  // Machined collar where the link leaves the shoulder barrel
  p.add(
    'graphite',
    revolveZ(
      [
        [0.046, 0.046],
        [0.05, 0.053],
        [0.054, 0.057],
        [0.057, 0.0585],
        [0.076, 0.0585],
        [0.081, 0.0565],
        [0.086, 0.0515],
        [0.09, 0.0455],
      ],
      56
    )
  );
  addLink(p, LINK.upper);
  addCableLoop(p, LINK.upper, {
    angles: [-20, 20],
    cableR: 0.005,
    zs: [0.022, 0.04, 0.055, 0.072, 0.092, 0.118, 0.15, 0.205, 0.285, 0.365, 0.42, 0.452, 0.478, 0.498, 0.515, 0.53, 0.548],
  });
  return p;
}

function buildForearmPart() {
  const p = new Part('forearm');
  addJoint(p, JOINT.elbow.R, JOINT.elbow.hl, 64);
  // Exit collar
  p.add(
    'graphite',
    revolveZ(
      [
        [0.046, 0.043],
        [0.05, 0.05],
        [0.054, 0.0535],
        [0.057, 0.0552],
        [0.076, 0.0552],
        [0.081, 0.053],
        [0.086, 0.048],
        [0.089, 0.0425],
      ],
      56
    )
  );
  addLink(p, LINK.forearm);
  // One slim cyan status ring near the wrist end of the forearm only
  p.add('led', ringZ(ARM.L2 - 0.138, 0.0026, 0.0485, 0.0511, 0.0006, 56));
  addCableLoop(p, LINK.forearm, {
    angles: [26],
    cableR: 0.0046,
    zs: [0.022, 0.04, 0.055, 0.07, 0.09, 0.118, 0.155, 0.22, 0.3, 0.38, 0.43, 0.455, 0.48, 0.5, 0.518, 0.526, 0.534, 0.548],
  });
  return p;
}

function buildWristPart() {
  const p = new Part('wrist');
  addJoint(p, JOINT.wrist.R, JOINT.wrist.hl, 60);
  // Tool snout around +Z with an emissive status ring in a groove
  p.add(
    'graphite',
    revolveZ(
      [
        [0.036, 0],
        [0.036, 0.038],
        [0.04, 0.045],
        [0.044, 0.05],
        [0.048, 0.052],
        [0.062, 0.052],
        [0.064, 0.051],
        [0.064, 0.048],
        [0.07, 0.048],
        [0.072, 0.047],
        [0.072, 0],
      ],
      56
    )
  );
  p.add('led', revolveZ([[0.0642, 0.047], [0.0642, 0.0504], [0.0698, 0.0504], [0.0698, 0.047]], 56));
  return p;
}

function buildToolPart() {
  const p = new Part('tool');
  // Machined quick-change coupling
  p.add(
    'silver',
    revolveZ(
      [
        [0.064, 0],
        [0.064, 0.035],
        [0.07, 0.0375],
        [0.075, 0.041],
        [0.078, 0.041],
        [0.0785, 0.0385],
        [0.082, 0.0385],
        [0.0825, 0.041],
        [0.089, 0.041],
        [0.092, 0.038],
        [0.092, 0],
      ],
      48
    )
  );
  // Slim palm body (z 0.089 .. 0.135)
  p.add('graphite', roundedBoxZ(0.124, 0.096, 0.046, 0.02, 0.007, 4), { p: [0, 0, 0.112] });
  // Rail block (z 0.133 .. 0.145)
  p.add('graphiteDark', roundedBoxZ(0.078, 0.184, 0.012, 0.008, 0.003, 3), { p: [0, 0, 0.139] });
  // Silver linear guide plate (z 0.143 .. 0.149; nothing solid below z = 0.150)
  p.add('silver', roundedBoxZ(0.05, 0.174, 0.006, 0.006, 0.0016, 2), { p: [0, 0, 0.146] });
  // Slim cyan status slot on both jaw-axis faces, each in a dark bezel
  for (const s of [1, -1]) {
    p.add('graphiteDark', roundedPlate(0.08, 0.015, 0.007, 0.0045, 0.0015, 2), { p: [0, s * 0.0468, 0.112] });
    p.add('led', roundedPlate(0.07, 0.007, 0.004, 0.003, 0.001, 2), { p: [0, s * 0.0488, 0.112] });
  }
  // Fasteners
  for (const sx of [1, -1]) {
    for (const sy of [1, -1]) {
      p.add('silver', placeOnAxis(hexBoltGeo(0.0042, 0.0024), [sx * 0.0617, sy * 0.023, 0.1015], [sx, 0, 0]));
      p.add('silver', placeOnAxis(hexBoltGeo(0.0042, 0.0024), [sx * 0.0617, sy * 0.023, 0.1215], [sx, 0, 0]));
      p.add('silver', placeOnAxis(hexBoltGeo(0.004, 0.0022), [sx * 0.049, sy * 0.021, 0.1346], [0, 0, 1]));
    }
  }
  return p;
}

/**
 * Long two-jaw parallel finger. Local origin: pad inner face plane (y = 0) at
 * the tool centreline; +u grows away from the grasp axis. Slimmer bar profile.
 */
function buildFingerPart(sign) {
  const p = new Part(sign > 0 ? 'fingerPos' : 'fingerNeg');
  const s = sign;
  // Short finger blade: ends at nominal z = 0.290 (0.292 with bevel), i.e. just
  // below the lowest rubber pad (z = 0.291) and 0.042 m past the EE point.
  const mx = (u) => u * s;
  const blade = [
    [mx(0.011), 0.143],
    [mx(0.032), 0.143],
    [mx(0.032), 0.258],
    [mx(0.029), 0.278],
    [mx(0.022), 0.29],
    [mx(0.014), 0.29],
    [mx(0.011), 0.285],
  ];
  p.add('graphiteLight', extrudeYZ(blade, 0.04, 0.002));
  // Dark backing shim behind the grip pads (spans exactly the pad stack 0.207..0.291)
  p.add('graphiteDark', new THREE.BoxGeometry(0.036, 0.004, 0.084), { p: [0, s * 0.0105, 0.249] });
  // Three rubber grip pads; inner faces lie exactly on y = 0, spanning z 0.207..0.291
  for (const zc of [0.22, 0.249, 0.278]) {
    p.add('rubber', roundedPlate(0.042, 0.026, 0.0085, 0.003, 0.0018, 2), { p: [0, s * 0.00425, zc] });
  }
  // Carriage riding on the rail (z 0.148 .. 0.184, inner face at u = +0.002)
  p.add('graphiteLight', roundedBoxZ(0.054, 0.034, 0.036, 0.008, 0.003, 3), { p: [0, s * 0.019, 0.166] });
  p.add('silver', placeOnAxis(hexBoltGeo(0.0046, 0.0024), [0, s * 0.0357, 0.166], [0, s, 0]));
  return p;
}

/* ============================================================================
 * Template cache
 * ========================================================================== */

let _template = null;

function getTemplate() {
  if (_template) return _template;
  const defs = {
    static: buildStaticPart(),
    yaw: buildYawPart(),
    upper: buildUpperPart(),
    forearm: buildForearmPart(),
    wrist: buildWristPart(),
    tool: buildToolPart(),
    fingerPos: buildFingerPart(1),
    fingerNeg: buildFingerPart(-1),
  };
  const parts = {};
  const stats = { triangles: 0, drawCalls: 0, byPart: {} };
  for (const key of Object.keys(defs)) {
    const compiled = defs[key].compile();
    parts[key] = compiled.meshes;
    let tris = 0;
    for (const m of compiled.meshes) tris += m.geometry.attributes.position.count / 3;
    stats.byPart[key] = { triangles: Math.round(tris), drawCalls: compiled.meshes.length };
    stats.triangles += tris;
    stats.drawCalls += compiled.meshes.length;
  }
  stats.triangles = Math.round(stats.triangles);
  _template = { parts, stats };
  return _template;
}

/** Geometry statistics for a single arm (one set of rigid parts). */
export function getArmModelStats() {
  return getTemplate().stats;
}

/* ============================================================================
 * createRobotArm
 * ========================================================================== */

/**
 * @param {'L'|'R'} side
 * @param {{ materials?: ReturnType<typeof createArmMaterials>, castShadow?: boolean, receiveShadow?: boolean }} [options]
 */
export function createRobotArm(side, options = {}) {
  const mount = ARM.mounts[side];
  if (!mount) throw new Error(`createRobotArm: unknown side "${side}"`);
  const mats = options.materials || createArmMaterials();
  const castShadow = options.castShadow !== false;
  const receiveShadow = options.receiveShadow !== false;
  const tpl = getTemplate();

  const makeRigid = (key, name) => {
    const g = new THREE.Group();
    g.name = name;
    for (const { mat, geometry } of tpl.parts[key]) {
      const mesh = new THREE.Mesh(geometry, mats[mat]);
      mesh.name = `${name}:${mat}`;
      mesh.castShadow = castShadow;
      mesh.receiveShadow = receiveShadow;
      g.add(mesh);
    }
    return g;
  };

  // ---- hierarchy
  const group = new THREE.Group();
  group.name = `robotArm-${side}`;
  group.position.set(mount[0], mount[1], mount[2]);

  const staticGroup = makeRigid('static', 'static');
  group.add(staticGroup);

  const yawGroup = makeRigid('yaw', 'yaw');
  group.add(yawGroup);

  const shoulderPivot = makeRigid('upper', 'shoulderPivot');
  shoulderPivot.position.set(ARM.shoulderOffset[0], ARM.shoulderOffset[1], ARM.shoulderOffset[2]);
  yawGroup.add(shoulderPivot);

  const elbowPivot = makeRigid('forearm', 'elbowPivot');
  elbowPivot.position.set(0, 0, ARM.L1);
  shoulderPivot.add(elbowPivot);

  const wristPivot = makeRigid('wrist', 'wristPivot');
  wristPivot.position.set(0, 0, ARM.L2);
  elbowPivot.add(wristPivot);

  const toolRot = makeRigid('tool', 'toolRot');
  wristPivot.add(toolRot);

  const fingerPos = makeRigid('fingerPos', 'fingerPos');
  const fingerNeg = makeRigid('fingerNeg', 'fingerNeg');
  toolRot.add(fingerPos, fingerNeg);

  const fingers = { pos: fingerPos, neg: fingerNeg };

  /**
   * Update joint rotations and symmetric finger travel.
   * @param {ArrayLike<number>} q [q0, q1, q2, q3, q4] radians
   * @param {number} [jaw] 0 = closed, 1 = fully open
   */
  function setPose(q, jaw = 0) {
    yawGroup.rotation.y = q[0];
    shoulderPivot.rotation.x = -q[1];
    elbowPivot.rotation.x = -q[2];
    wristPivot.rotation.x = -q[3];
    toolRot.rotation.z = q[4];
    const t = jaw < 0 ? 0 : jaw > 1 ? 1 : jaw;
    const halfGap = 0.5 * (LETTER.jawClosedGap + LETTER.jawTravel * t);
    fingerPos.position.y = halfGap;
    fingerNeg.position.y = -halfGap;
  }

  setPose([0, 0, 0, 0, 0], 0);

  return {
    side,
    group,
    setPose,
    staticGroup,
    root: group,
    yawGroup,
    shoulderPivot,
    elbowPivot,
    wristPivot,
    toolRot,
    fingers,
    materials: mats,
    stats: tpl.stats,
  };
}
