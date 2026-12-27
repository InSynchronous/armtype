#!/usr/bin/env node
// Independent geometric audit using the real robot-model meshes:
//  - every arm vertex vs tabletop (no vertex below y = -1 mm)
//  - every arm vertex vs all letter OBBs except the letter that arm is
//    intentionally gripping (close..open phases of its own cycle)
// Prints the worst penetrations and offending frames.
import fs from 'node:fs';
import * as THREE from 'three';
import { createRobotArm } from '../src/robot-model.js';
import { LETTERS, LETTER } from '../src/config.js';

const traj = JSON.parse(fs.readFileSync('src/trajectory.json', 'utf8'));
const arms = { L: createRobotArm('L'), R: createRobotArm('R') };
for (const s of ['L', 'R']) arms[s].group.updateMatrixWorld(true);

// Precollect mesh/vertex data. Each arm's meshes share geometry; collect world
// vertices by mesh each frame.
function collectMeshes(arm) {
  const meshes = [];
  arm.group.traverse((o) => { if (o.isMesh) meshes.push(o); });
  return meshes.map((m) => {
    const pos = m.geometry.attributes.position;
    return { mesh: m, pos, count: pos.count };
  });
}
const meshes = { L: collectMeshes(arms.L), R: collectMeshes(arms.R) };
const v = new THREE.Vector3();
const inv = new THREE.Matrix4();

function phaseAt(side, t) {
  const cyc = traj.cycles[side];
  for (const c of cyc) {
    if (t >= c.start - 1e-6 && t <= c.end + 1e-6) {
      const starts = c.phaseStarts;
      const keys = Object.keys(starts).sort((a, b) => starts[a] - starts[b]);
      let ph = keys[0];
      for (const k of keys) if (starts[k] <= t + 1e-6) ph = k;
      return { id: c.id, phase: ph };
    }
  }
  return null;
}
const CONTACT = new Set(['close', 'lift', 'transfer', 'lower', 'open']);

let minTableY = Infinity, minTableInfo = null;
let hits = [];
let checkedFrames = 0, checkedVerts = 0;
const tolOBB = 0.0008; // metres tolerance for numeric grazing

for (let fi = 0; fi < traj.frames.length; fi++) {
  const frame = traj.frames[fi];
  const t = frame.t;
  const letterBoxes = LETTERS.map((L) => {
    const s = frame.letters[L.id];
    return { id: L.id, cx: s.pos[0], cy: s.pos[1], cz: s.pos[2], yaw: s.yaw, hw: L.width / 2, hh: L.height / 2, ht: 0.026 };
  });
  for (const side of ['L', 'R']) {
    const a = frame.arms[side];
    arms[side].setPose(a.q, a.jaw);
    arms[side].group.updateMatrixWorld(true);
    const act = phaseAt(side, t);
    const skipId = act && CONTACT.has(act.phase) ? act.id : null;
    for (const { mesh, pos, count } of meshes[side]) {
      // quick reject if mesh's world bounding sphere is far above the interaction zone
      mesh.geometry.computeBoundingSphere();
      const bs = mesh.geometry.boundingSphere.clone().applyMatrix4(mesh.matrixWorld);
      if (bs.center.y - bs.radius > 0.42) continue; // nothing this mesh can hit (letters top ≤ 0.206)
      for (let i = 0; i < count; i++) {
        v.fromBufferAttribute(pos, i).applyMatrix4(mesh.matrixWorld);
        checkedVerts++;
        if (v.y < minTableY) { minTableY = v.y; minTableInfo = { fi, t, side, x: v.x, z: v.z, mesh: mesh.name || mesh.parent?.name }; }
        if (v.y > 0.42 || v.y < -0.01) continue;
        for (const b of letterBoxes) {
          if (skipId === b.id) continue;
          const dx = v.x - b.cx, dy = v.y - b.cy, dz = v.z - b.cz;
          if (Math.abs(dy) > b.hh + tolOBB) continue;
          if (dx * dx + dz * dz > 0.16) continue;
          const c = Math.cos(b.yaw), s = Math.sin(b.yaw);
          const lx = dx * c - dz * s, lz = dx * s + dz * c;
          const px = b.hw + tolOBB - Math.abs(lx), py = b.hh + tolOBB - Math.abs(dy), pz = b.ht + tolOBB - Math.abs(lz);
          if (px > 0 && py > 0 && pz > 0) {
            const pen = Math.min(px, py, pz);
            hits.push({ fi, t: +t.toFixed(3), side, mesh: mesh.name || mesh.parent?.name, letter: b.id, pen: +pen.toFixed(4), phase: act?.phase || 'park', active: act?.id || null, y: v.y });
          }
        }
      }
    }
  }
  checkedFrames++;
}

console.log(`audited ${checkedFrames} frames, ${(checkedVerts / 1e6).toFixed(1)}M arm vertices`);
console.log(`lowest arm vertex y: ${minTableY.toFixed(4)} m`, JSON.stringify(minTableInfo));
const byLetter = {};
for (const h of hits) {
  const key = `${h.side}:${h.mesh}:${h.letter}:${h.phase}`;
  if (!byLetter[key] || h.pen > byLetter[key].pen) byLetter[key] = h;
}
const worst = Object.values(byLetter).sort((a, b) => b.pen - a.pen);
console.log(`table-penetration frames (y < -0.001): ${minTableY < -0.001 ? 'FAIL' : 'OK'}`);
console.log(`letter-OBB vertex hits (excluding own active letter during grip): ${hits.length} raw / ${worst.length} grouped`);
for (const h of worst.slice(0, 30)) console.log(' ', JSON.stringify(h));
if (minTableY < -0.001 || worst.length) process.exitCode = 1;
