// Browser scene: wires the environment, robot arms, letter tiles and precomputed
// Jacobian-IK trajectory into one deterministic, frame-addressable renderer.
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import {
  FPS, DURATION, LETTERS, SCHEDULE, ARM, SCENE,
  easeInOutSine, easeInOutCubic, smoothstep, lerp,
} from './config.js';
import { createEnvironment } from './environment.js';
import { createRobotArm } from './robot-model.js';
import { createLetterFactory } from './letters.js';

const params = new URLSearchParams(location.search);
const WIDTH = parseInt(params.get('w') || '1920', 10);
const HEIGHT = parseInt(params.get('h') || '1080', 10);
const EXPOSURE = parseFloat(params.get('exposure') || '1.04');
const ENV_INTENSITY = parseFloat(params.get('env') || '0.48');
const LIGHT_SCALE = parseFloat(params.get('lights') || '1.0');
const BLOOM = params.get('bloom') === '1';

const canvas = document.getElementById('stage');
canvas.width = WIDTH;
canvas.height = HEIGHT;

const renderer = new THREE.WebGLRenderer({
  canvas,
  antialias: true,
  alpha: false,
  powerPreference: 'high-performance',
  preserveDrawingBuffer: true,
});
renderer.setPixelRatio(1);
renderer.setSize(WIDTH, HEIGHT, false);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = EXPOSURE;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.shadowMap.autoUpdate = true;

const scene = new THREE.Scene();

// Image-based lighting for crisp clearcoat / metal reflections.
const pmrem = new THREE.PMREMGenerator(renderer);
const roomEnv = new RoomEnvironment();
const envRT = pmrem.fromScene(roomEnv, 0.035);
scene.environment = envRT.texture;
scene.environmentIntensity = ENV_INTENSITY;
roomEnv.dispose?.();
pmrem.dispose?.();

const camera = new THREE.PerspectiveCamera(SCHEDULE.camera.fov, WIDTH / HEIGHT, 0.04, 60);

// --- Set -------------------------------------------------------------------
const env = createEnvironment({ renderer, scene, shadowMapSize: 4096 });
scene.add(env.group);
if (env.lights) {
  for (const l of env.lights) {
    if (l.isDirectionalLight || l.isPointLight || l.isSpotLight) l.intensity *= LIGHT_SCALE;
    scene.add(l);
  }
}
if (env.background !== undefined) {
  scene.background = env.background instanceof THREE.Color ? env.background : new THREE.Color(env.background);
}

// --- Robots ----------------------------------------------------------------
const armL = createRobotArm('L');
const armR = createRobotArm('R');
scene.add(armL.group, armR.group);
const arms = { L: armL, R: armR };

// --- Trajectory + letters --------------------------------------------------
const trajRes = await fetch('./src/trajectory.json?cb=' + Date.now());
if (!trajRes.ok) throw new Error(`trajectory.json missing or unreadable (${trajRes.status})`);
const traj = await trajRes.json();

const letterFactory = await createLetterFactory();
const letterMeshes = {};
for (const letter of LETTERS) {
  const tile = letterFactory.createTile(letter);
  scene.add(tile);
  letterMeshes[letter.id] = tile;
}

// --- Camera path -----------------------------------------------------------
const camStartPos = new THREE.Vector3(...SCHEDULE.camera.start.pos);
const camStartLook = new THREE.Vector3(...SCHEDULE.camera.start.look);
const camEndPos = new THREE.Vector3(...SCHEDULE.camera.end.pos);
const camEndLook = new THREE.Vector3(...SCHEDULE.camera.end.look);
const _camPos = new THREE.Vector3();
const _camLook = new THREE.Vector3();

function updateCamera(t) {
  const u = Math.min(1, Math.max(0, t / DURATION));
  // Slow, continuous dolly with a gentle settle onto the finished word.
  const e = easeInOutSine(u);
  _camPos.lerpVectors(camStartPos, camEndPos, e);
  _camLook.lerpVectors(camStartLook, camEndLook, e);
  // A whisper of lateral breathing keeps the frame alive during the final hold.
  const drift = Math.sin(u * Math.PI) * 0.015;
  _camPos.x += drift;
  camera.position.copy(_camPos);
  camera.lookAt(_camLook);
  camera.updateMatrixWorld(true);
}

function applyFrame(frame, t) {
  for (const side of ['L', 'R']) {
    const a = frame.arms[side];
    arms[side].setPose(a.q, a.jaw);
  }
  for (const letter of LETTERS) {
    const s = frame.letters[letter.id];
    const mesh = letterMeshes[letter.id];
    mesh.position.set(s.pos[0], s.pos[1], s.pos[2]);
    mesh.rotation.set(0, s.yaw, 0);
    mesh.updateMatrix();
  }
  updateCamera(t);
}

let currentFrameIndex = 0;
function renderFrame(t) {
  const raw = t * FPS;
  const idx = Math.max(0, Math.min(traj.frames.length - 1, Math.round(raw)));
  const frame = traj.frames[idx];
  currentFrameIndex = idx;
  applyFrame(frame, frame.t);
  if (env.tick) env.tick(frame.t);
  renderer.render(scene, camera);
  return { idx, t: frame.t };
}

// Initial frame + shader warm-up.
renderFrame(parseFloat(params.get('t') || '0'));
if (renderer.compileAsync) {
  try { await renderer.compileAsync(scene, camera); } catch (_) { /* non-fatal */ }
}
renderFrame(parseFloat(params.get('t') || '0'));

window.renderFrame = renderFrame;
window.renderAtTime = (t) => renderFrame(t);
window.__scene = scene;
window.__camera = camera;
window.__renderer = renderer;
window.__traj = traj;
window.__THREE = THREE;
window.__READY__ = true;
