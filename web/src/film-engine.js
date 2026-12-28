// Browser-only film renderer. Bundled by scripts/build-web.mjs into
// web/public/film-engine.js. Reuses the exact Three.js set, FR3 meshes, cameras
// and post preset of the reference films, with all asset URLs relative to the
// site base so the same bundle works at / and at /armtype/ on GitHub Pages.
import * as THREE from 'three';
import { FPS, LETTERS, SCHEDULE, easeInOutSine } from '../../src/config.js';
import { createMinimalEnvironment } from '../../src/minimal-env.js';
import { createFr3Arm } from '../../src/fr3-robot.js';
import { createStudioLighting } from '../../src/studio-lighting.js';
import { createPostPipeline } from '../../src/postfx.js';
import { createLetterFactory } from '../../src/letters.js';

const MINIMAL_LIGHT = {
  environmentIntensity: 0.36,
  environmentRotation: (137.5 * Math.PI) / 180,
  key: 1.0, softbox: 0.48, fill: 0.82, hemi: 0.82, rim: 0.08,
  keyColor: 0xffffff, fillColor: 0xf5f7ff, hemiSky: 0xffffff, hemiGround: 0xf3f3f3,
  softboxColor: 0xffffff, rimColor: 0xf2f5ff,
  wallWash: 0.0, gobo: 0.0, shadowRadius: 13.0, background: '#f3f3f3',
};

const MINIMAL_POST = {
  exposure: 0.98,
  gtao: { enabled: false },
  bloom: { enabled: false },
  dof: { enabled: false },
  film: { enabled: false },
};

/**
 * Create the long-lived browser rendering studio: WebGL renderer, white cove,
 * lights, both FR3 arms and the letter factory load once. Each generated film
 * is then just a trajectory (letter meshes, camera path and per-frame poses).
 */
export async function createFilmStudio({ canvas, width = 1280, height = 720, onProgress = null } = {}) {
  const assetBase = new URL('assets/', document.baseURI).href;
  const W = Math.max(16, Math.round(width));
  const H = Math.max(16, Math.round(height));
  canvas.width = W;
  canvas.height = H;
  const say = (m) => { try { onProgress?.(m); } catch (_) {} };

  const renderer = new THREE.WebGLRenderer({
    canvas, antialias: false, alpha: false, powerPreference: 'high-performance', preserveDrawingBuffer: true,
  });
  renderer.setPixelRatio(1);
  renderer.setSize(W, H, false);
  renderer.outputColorSpace = THREE.SRGBColorSpace;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf3f3f3);
  const camera = new THREE.PerspectiveCamera(36, W / H, 0.03, 40);

  say('Building the white studio');
  const env = await createMinimalEnvironment({ renderer, anisotropy: 16 });
  scene.add(env.group);

  say('Warming up the studio lights');
  const lighting = await createStudioLighting({
    scene, renderer,
    options: {
      ...MINIMAL_LIGHT,
      hdri: assetBase + 'hdri/photo_studio_01_2k.hdr',
      hdriFallbacks: [],
    },
  });
  for (const l of lighting.lights) if (!l.parent) scene.add(l);

  say('Loading FR3 arm meshes');
  const armL = await createFr3Arm('L', { baseUrl: assetBase + 'franka/fr3/' });
  const armR = await createFr3Arm('R', { baseUrl: assetBase + 'franka/fr3/' });
  scene.add(armL.group, armR.group);
  const arms = { L: armL, R: armR };

  const letterFactory = await createLetterFactory({ fontUrl: assetBase + 'fonts/Poppins-ExtraBold.typeface.json' });

  const post = createPostPipeline({ renderer, scene, camera, width: W, height: H, options: MINIMAL_POST });

  // Camera state (set per trajectory).
  const camStartPos = new THREE.Vector3();
  const camStartLook = new THREE.Vector3();
  const camEndPos = new THREE.Vector3();
  const camEndLook = new THREE.Vector3();
  const _camPos = new THREE.Vector3();
  const _camLook = new THREE.Vector3();
  const _focusPt = new THREE.Vector3(0, 0.04, 0.33);
  const _fwd = new THREE.Vector3();
  const _rel = new THREE.Vector3();

  let traj = null;
  let letterDefs = [];
  let letterMeshes = {};
  let duration = 1;

  function updateCamera(t) {
    const u = Math.min(1, Math.max(0, t / duration));
    const e = easeInOutSine(u);
    _camPos.lerpVectors(camStartPos, camEndPos, e);
    _camLook.lerpVectors(camStartLook, camEndLook, e);
    _camPos.x += Math.sin(u * Math.PI) * 0.012;
    camera.position.copy(_camPos);
    camera.lookAt(_camLook);
    camera.updateMatrixWorld(true);
    camera.getWorldDirection(_fwd);
    _rel.copy(_focusPt).sub(camera.position);
    const focus = Math.max(0.6, _rel.dot(_fwd));
    post.setOptions({ dof: { focus } });
  }

  async function loadTrajectory(next) {
    traj = next;
    duration = traj.duration || 1;
    for (const m of Object.values(letterMeshes)) scene.remove(m);
    letterMeshes = {};
    letterDefs = Array.isArray(traj.letterDefs) && traj.letterDefs.length ? traj.letterDefs : LETTERS;
    for (const def of letterDefs) {
      const tile = letterFactory.createTile(def);
      scene.add(tile);
      letterMeshes[def.id] = tile;
    }
    const cd = traj.camera || SCHEDULE.camera;
    camStartPos.fromArray(cd.start.pos); camStartLook.fromArray(cd.start.look);
    camEndPos.fromArray(cd.end.pos); camEndLook.fromArray(cd.end.look);
    // Warm up every shader/material on the first frame of the new row.
    renderFrame(0);
    if (renderer.compileAsync) {
      try { await renderer.compileAsync(scene, camera); } catch (_) { /* non-fatal */ }
    }
    renderFrame(0);
    return { frameCount: traj.frameCount, duration, fps: traj.fps || FPS };
  }

  function renderFrame(idx) {
    if (!traj) return 0;
    const i = Math.max(0, Math.min(traj.frames.length - 1, Math.round(idx)));
    const frame = traj.frames[i];
    for (const side of ['L', 'R']) {
      const a = frame.arms[side];
      arms[side].setPose(a.q, a.vacuum ?? 0);
    }
    for (const def of letterDefs) {
      const s = frame.letters[def.id];
      const mesh = letterMeshes[def.id];
      if (!s || !mesh) continue;
      mesh.position.set(s.pos[0], s.pos[1], s.pos[2]);
      mesh.rotation.set(0, s.yaw, 0);
      mesh.updateMatrix();
    }
    updateCamera(frame.t);
    lighting.update?.(frame.t);
    env.tick?.(frame.t);
    post.render({ time: frame.t, frame: i });
    // Make sure the GPU has finished before a VideoFrame or JPEG reads the canvas.
    renderer.getContext().finish();
    return i;
  }

  function capturePoster(quality = 0.9) {
    return new Promise((resolve) => {
      try {
        canvas.toBlob((blob) => resolve(blob), 'image/jpeg', quality);
      } catch (_) { resolve(null); }
    });
  }

  function dispose() {
    try { post.dispose?.(); } catch (_) {}
    for (const side of ['L', 'R']) { try { arms[side].dispose?.(); } catch (_) {} }
    try { lighting.dispose?.(); } catch (_) {}
    try { env.dispose?.(); } catch (_) {}
    try { renderer.dispose(); } catch (_) {}
  }

  return {
    canvas, renderer, scene, camera, width: W, height: H,
    loadTrajectory, renderFrame, capturePoster, dispose,
  };
}
