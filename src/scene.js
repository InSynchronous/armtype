// v2 scene: photoreal dark workshop, two real Franka FR3 arms with vacuum tools,
// flat painted-metal letters, HDRI + filmic light rig + post pipeline.
import * as THREE from 'three';
import {
  FPS, DURATION, LETTERS, SCHEDULE, easeInOutSine,
} from './config.js';
import { createEnvironment } from './studio-env.js';
import { createMinimalEnvironment } from './minimal-env.js';
import { createFr3Arm } from './fr3-robot.js';
import { createStudioLighting, parseStudioLightingOptions } from './studio-lighting.js';
import { createPostPipeline, parsePostOptions } from './postfx.js';
import { createLetterFactory } from './letters.js';

const params = new URLSearchParams(location.search);
const WIDTH = parseInt(params.get('w') || '1920', 10);
const HEIGHT = parseInt(params.get('h') || '1080', 10);
const LOOK = (params.get('look') || 'studio').toLowerCase();
const IS_MINIMAL = LOOK === 'minimal';

const canvas = document.getElementById('stage');
canvas.width = WIDTH;
canvas.height = HEIGHT;

const renderer = new THREE.WebGLRenderer({
  canvas,
  antialias: false,            // MSAA happens inside the composer target
  alpha: false,
  powerPreference: 'high-performance',
  preserveDrawingBuffer: true,
});
renderer.setPixelRatio(1);
renderer.setSize(WIDTH, HEIGHT, false);
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xe8ecef);

const camera = new THREE.PerspectiveCamera(SCHEDULE.camera.fov, WIDTH / HEIGHT, 0.03, 40);

// ------------------------------------------------------------------ set ----
const env = IS_MINIMAL
  ? await createMinimalEnvironment({ renderer, anisotropy: 16 })
  : await createEnvironment({ renderer, anisotropy: 16 });
if (env && env.group) scene.add(env.group);

// ------------------------------------------------------------- lighting ----
const lightDefaults = IS_MINIMAL
  ? {
      environmentIntensity: 0.36,
      environmentRotation: (137.5 * Math.PI) / 180,
      key: 1.0, softbox: 0.48, fill: 0.82, hemi: 0.82, rim: 0.08,
      keyColor: 0xffffff, fillColor: 0xf5f7ff, hemiSky: 0xffffff, hemiGround: 0xf3f3f3,
      softboxColor: 0xffffff, rimColor: 0xf2f5ff,
      wallWash: 0.0, gobo: 0.0, shadowRadius: 13.0, background: '#f3f3f3',
    }
  : {
      environmentIntensity: 0.31,
      environmentRotation: (137.5 * Math.PI) / 180,
      key: 1.35, softbox: 0.28, fill: 0.42, hemi: 0.42, gobo: 1.3,
    };
const lighting = await createStudioLighting({
  scene, renderer,
  options: {
    ...lightDefaults,
    ...parseStudioLightingOptions(location.search),
  },
});
if (lighting && lighting.lights) {
  for (const l of lighting.lights) if (!l.parent) scene.add(l);
}

// --------------------------------------------------------------- robots ----
const armL = await createFr3Arm('L');
const armR = await createFr3Arm('R');
scene.add(armL.group, armR.group);
const arms = { L: armL, R: armR };

// -------------------------------------------------- trajectory + letters ----
const trajParam = params.get('traj');
const trajUrl = trajParam ? (trajParam.startsWith('/') ? trajParam : './' + trajParam.replace(/^\.\//, '')) : './src/trajectory.json';
const trajRes = await fetch(trajUrl + '?cb=' + Date.now());
if (!trajRes.ok) throw new Error(`trajectory missing or unreadable: ${trajUrl} (${trajRes.status})`);
const traj = await trajRes.json();

const letterDefs = Array.isArray(traj.letterDefs) && traj.letterDefs.length ? traj.letterDefs : LETTERS;
const letterFactory = await createLetterFactory();
const letterMeshes = {};
for (const letter of letterDefs) {
  const tile = letterFactory.createTile(letter);
  scene.add(tile);
  letterMeshes[letter.id] = tile;
}

// --------------------------------------------------------------- camera ----
const camDef = traj.camera || SCHEDULE.camera;
const camStartPos = new THREE.Vector3(...camDef.start.pos);
const camStartLook = new THREE.Vector3(...camDef.start.look);
const camEndPos = new THREE.Vector3(...camDef.end.pos);
const camEndLook = new THREE.Vector3(...camDef.end.look);
const _camPos = new THREE.Vector3();
const _camLook = new THREE.Vector3();
const _focusPt = new THREE.Vector3(0, 0.04, 0.33);
const _fwd = new THREE.Vector3();
const _rel = new THREE.Vector3();

function updateCamera(t) {
  const u = Math.min(1, Math.max(0, t / (traj.duration || DURATION)));
  const e = easeInOutSine(u);
  _camPos.lerpVectors(camStartPos, camEndPos, e);
  _camLook.lerpVectors(camStartLook, camEndLook, e);
  _camPos.x += Math.sin(u * Math.PI) * 0.012;
  camera.position.copy(_camPos);
  camera.lookAt(_camLook);
  camera.updateMatrixWorld(true);
  // Keep the flat word plane in focus as the camera dollies in.
  camera.getWorldDirection(_fwd);
  _rel.copy(_focusPt).sub(camera.position);
  const focus = Math.max(0.6, _rel.dot(_fwd));
  if (typeof post !== 'undefined' && post && post.setOptions) post.setOptions({ dof: { focus } });
}

// ----------------------------------------------------------------- post ----
const postDefaults = IS_MINIMAL
  ? {
      exposure: 0.98,
      gtao: { enabled: false },
      bloom: { enabled: false },
      dof: { enabled: false },
      film: { enabled: false },
    }
  : {
      exposure: 0.72,
      bloom: { enabled: true, strength: 0.05, radius: 0.3, threshold: 1.7 },
      dof: { enabled: false },
      film: { enabled: true, grain: 0.0018, vignette: 0.022, contrast: 0.07, saturation: 1.0, ca: 0.00015, coolShadows: 0.012, warmHighlights: 0.012 },
    };
const post = createPostPipeline({
  renderer, scene, camera, width: WIDTH, height: HEIGHT,
  options: {
    ...postDefaults,
    ...parsePostOptions(location.search),
  },
});

function applyFrame(frame, t) {
  for (const side of ['L', 'R']) {
    const a = frame.arms[side];
    arms[side].setPose(a.q, a.vacuum ?? 0);
  }
  for (const letter of letterDefs) {
    const s = frame.letters[letter.id];
    const mesh = letterMeshes[letter.id];
    if (!s || !mesh) continue;
    mesh.position.set(s.pos[0], s.pos[1], s.pos[2]);
    mesh.rotation.set(0, s.yaw, 0);
    mesh.updateMatrix();
  }
  updateCamera(t);
}

function renderFrame(t) {
  const idx = Math.max(0, Math.min(traj.frames.length - 1, Math.round(t * FPS)));
  const frame = traj.frames[idx];
  applyFrame(frame, frame.t);
  if (lighting?.update) lighting.update(frame.t);
  if (env?.tick) env.tick(frame.t);
  post.render({ time: frame.t });
  return { idx, t: frame.t };
}

renderFrame(parseFloat(params.get('t') || '0'));
if (renderer.compileAsync) {
  try { await renderer.compileAsync(scene, camera); } catch (_) { /* non-fatal */ }
}
renderFrame(parseFloat(params.get('t') || '0'));

window.renderFrame = renderFrame;
window.renderAtTime = renderFrame;
window.__scene = scene;
window.__camera = camera;
window.__renderer = renderer;
window.__traj = traj;
window.__THREE = THREE;
window.__post = post;
window.__lighting = lighting;
window.__env = env;
window.__arms = arms;
window.__letters = letterMeshes;
window.__letterDefs = letterDefs;
window.__trajMeta = { text: traj.text || null, name: traj.name || 'reference', style: traj.style || null, palette: traj.palette || null };
window.__READY__ = true;
