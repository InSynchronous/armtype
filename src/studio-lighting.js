// Bright white-studio light rig + HDRI for the clean product-film look.
// World: metres, Y up, +Z toward camera. Wall z = -0.62, table top y = 0,
// table x in [-1.6, 1.6], z in [-0.62, 0.95], robot mounts (+-0.42, 0.06, -0.22).
//
// Rig:
//   1. key        warm-neutral soft daylight DirectionalLight (upper-left/front),
//                 4096 PCF shadows onto wall + table, soft radius
//   2. softbox    large RectAreaLight panel for broad, clean speculars
//   3. fill       soft cool-neutral front-right DirectionalLight (opens shadows)
//   4. hemi       HemisphereLight white sky / pale table bounce
//   5. rim        very subtle cool back-right DirectionalLight (edge separation)
//   6. gobo       SpotLight with a procedural leaf/petal cookie texture: soft
//                 dappled studio daylight patches on the wall + rear table.
//                 White shapes only, so it can only add light (no colored cast).
//   HDRI          photo_studio_01_2k.hdr (bright white studio), PMREM, ~0.85.
//
// Usage:
//   import { createStudioLighting, parseStudioLightingOptions } from './studio-lighting.js';
//   const rig = await createStudioLighting({ scene, renderer,
//     options: parseStudioLightingOptions(location.search) });
// Every light (and any .target) is already added to scene unless addToScene:false.

import * as THREE from 'three';
import { HDRLoader } from 'three/addons/loaders/HDRLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RectAreaLightUniformsLib } from 'three/addons/lights/RectAreaLightUniformsLib.js';

const HDRI_DEFAULT = '/assets/hdri/photo_studio_01_2k.hdr';
const HDRI_FALLBACKS = ['/assets/hdri/empty_warehouse_01_2k.hdr', '/assets/hdri/ferndale_studio_11_2k.hdr'];

export const STUDIO_LIGHTING_DEFAULTS = Object.freeze({
  hdri: HDRI_DEFAULT,
  environmentIntensity: 0.24,      // photo_studio_01 is bright; modest IBL is plenty
  environmentRotation: 0.0,
  background: '#e6eaed',
  setBackground: true,
  addToScene: true,
  configureShadowMap: true,
  exposure: undefined,             // optional; exposure normally belongs to postfx

  // --- key soft daylight, upper-left / front --------------------------------
  key: 1.0,
  keyIntensity: 3.0,               // DirectionalLight
  keyColor: 0xfff9f4,
  keyPosition: [-2.1, 3.3, 2.5],
  keyTarget: [0.05, 0.25, -0.05],
  shadowMapSize: 4096,
  shadowRadius: 6.5,               // PCF Vogel-disk radius in texels
  shadowBias: -0.00022,
  shadowNormalBias: 0.015,
  shadowExtent: 2.3,
  shadowNear: 0.5,
  shadowFar: 10.0,

  // --- large softbox panel: broad clean speculars ---------------------------
  softbox: 1.0,
  softboxIntensity: 0.64,          // nits (RectAreaLight)
  softboxColor: 0xfffbf6,
  softboxPosition: [-1.45, 2.65, 1.75],
  softboxLookAt: [0.0, 0.28, 0.02],
  softboxWidth: 3.0,
  softboxHeight: 2.0,

  // --- soft fill from front-right -------------------------------------------
  fill: 1.0,
  fillIntensity: 0.105,            // DirectionalLight
  fillColor: 0xe7f1ff,
  fillPosition: [2.5, 1.9, 2.7],
  fillTarget: [0.0, 0.3, 0.1],

  // --- hemisphere bounce -----------------------------------------------------
  hemi: 1.0,
  hemiIntensity: 0.10,
  hemiSky: 0xffffff,
  hemiGround: 0xe6ebef,

  // --- subtle cool rim / edge separation ------------------------------------
  rim: 1.0,
  rimIntensity: 0.45,
  rimColor: 0xdce9ff,
  rimPosition: [2.1, 2.2, -1.1],
  rimTarget: [0.0, 0.45, 0.0],

  // --- neutral wall wash (soft ceiling strip aimed at the back wall) --------
  wallWash: 1.0,
  wallWashIntensity: 4.2,          // nits (RectAreaLight)
  wallWashColor: 0xe8f3ff,
  wallWashPosition: [0.0, 1.38, -0.12],
  wallWashLookAt: [0.0, 0.56, -0.62],
  wallWashWidth: 3.2,
  wallWashHeight: 0.6,

  // --- dappled leaf / petal gobo spot (white cookie, adds light only) -------
  gobo: 1.0,
  goboIntensity: 45.0,             // candela
  goboColor: 0xfffaf3,
  goboPosition: [0.10, 2.25, 0.35],
  goboTarget: [0.04, 0.62, -0.62],
  goboAngle: 0.52,
  goboPenumbra: 0.72,
  goboDecay: 2.0,
  goboDistance: 9.0,
  goboSeed: 11,
});

function v3(a) { return new THREE.Vector3(a[0], a[1], a[2]); }
function col(v) { return v instanceof THREE.Color ? v.clone() : new THREE.Color(v); }
function finite(v, f) { const n = Number(v); return Number.isFinite(n) ? n : f; }

export function parseStudioLightingOptions(input) {
  const out = {};
  let get, has;
  if (typeof input === 'string') {
    const p = new URLSearchParams(input.startsWith('?') ? input.slice(1) : input);
    get = (k) => p.get(k); has = (k) => p.has(k);
  } else if (input && typeof input.get === 'function') {
    get = (k) => input.get(k); has = (k) => input.has(k);
  } else if (input && typeof input === 'object') {
    get = (k) => (input[k] === undefined || input[k] === null ? null : String(input[k]));
    has = (k) => input[k] !== undefined && input[k] !== null;
  } else return out;
  const num = (k, fn) => { if (!has(k)) return; const n = Number(get(k)); if (Number.isFinite(n)) fn(n); };
  num('env', (n) => { out.environmentIntensity = n; });
  num('envint', (n) => { out.environmentIntensity = n; });
  if (has('envrot')) { const n = Number(get('envrot')); if (Number.isFinite(n)) out.environmentRotation = (n * Math.PI) / 180; }
  if (has('envrotdeg')) { const n = Number(get('envrotdeg')); if (Number.isFinite(n)) out.environmentRotation = (n * Math.PI) / 180; }
  if (has('hdri')) out.hdri = get('hdri');
  if (has('bg')) out.background = get('bg');
  num('key', (n) => { out.key = n; });
  num('keyI', (n) => { out.keyIntensity = n; });
  num('softbox', (n) => { out.softbox = n; });
  num('fill', (n) => { out.fill = n; });
  num('hemi', (n) => { out.hemi = n; });
  num('rim', (n) => { out.rim = n; });
  num('wallWash', (n) => { out.wallWash = n; });
  num('gobo', (n) => { out.gobo = n; });
  num('goboI', (n) => { out.goboIntensity = n; });
  num('shadowRadius', (n) => { out.shadowRadius = n; });
  num('shadowMap', (n) => { out.shadowMapSize = Math.round(n); });
  if (has('exposure')) { const n = Number(get('exposure')); if (Number.isFinite(n)) out.exposure = n; }
  return out;
}

// Soft organic petal/leaf cookie. White shapes on black; blur gives penumbra
// inside the projected spot. No color tint, no green.
export function makeLeafGoboTexture(seed = 11) {
  const S = 512;
  const c = document.createElement('canvas');
  c.width = S; c.height = S;
  const g = c.getContext('2d');
  g.fillStyle = '#000';
  g.fillRect(0, 0, S, S);
  let a = seed >>> 0;
  const rnd = () => { a = (Math.imul(a, 1664525) + 1013904223) >>> 0; return a / 4294967296; };
  // Distinct soft petals spread across the cookie so the projected dapple reads
  // on the visible wall strip (x in [-1.1, 1.1], y in [0.15, 1.05]).
  const petals = [
    [62, 78, 36, 15, -0.55], [150, 58, 32, 13, 0.42], [246, 78, 40, 16, -0.28], [344, 58, 30, 13, 0.55], [438, 82, 36, 15, -0.4],
    [42, 160, 32, 14, 0.30], [130, 144, 42, 17, -0.42], [230, 152, 34, 14, 0.22], [324, 144, 38, 15, -0.35], [420, 162, 33, 13, 0.45],
    [80, 240, 35, 14, 0.48], [170, 232, 42, 17, -0.18], [268, 244, 31, 13, 0.36], [358, 232, 40, 16, -0.5], [452, 246, 31, 13, 0.28],
    [54, 322, 38, 15, -0.22], [144, 318, 32, 13, 0.34], [238, 328, 43, 17, -0.42], [336, 322, 34, 14, 0.24], [434, 330, 38, 15, -0.3],
    [104, 408, 36, 14, 0.4], [208, 412, 40, 16, -0.3], [312, 412, 32, 13, 0.5], [404, 416, 28, 12, -0.18],
  ];
  g.save();
  g.filter = 'blur(3px)';
  for (const [x, y, rx, ry, rot] of petals) {
    const jx = x + (rnd() - 0.5) * 12, jy = y + (rnd() - 0.5) * 12;
    const gr = g.createRadialGradient(jx, jy, rx * 0.1, jx, jy, rx);
    gr.addColorStop(0, 'rgba(255,255,255,1)');
    gr.addColorStop(0.58, 'rgba(255,255,255,0.95)');
    gr.addColorStop(0.82, 'rgba(255,255,255,0.45)');
    gr.addColorStop(1, 'rgba(255,255,255,0)');
    g.save();
    g.translate(jx, jy); g.rotate(rot); g.scale(1, ry / rx); g.translate(-jx, -jy);
    g.fillStyle = gr;
    g.beginPath(); g.arc(jx, jy, rx, 0, Math.PI * 2); g.fill();
    g.restore();
  }
  g.restore();
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.minFilter = THREE.LinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.generateMipmaps = false;
  tex.needsUpdate = true;
  return tex;
}

async function loadStudioEnv(renderer, scene, settings) {
  const pmrem = new THREE.PMREMGenerator(renderer);
  pmrem.compileEquirectangularShader();
  const requested = settings.hdri || HDRI_DEFAULT;
  const candidates = [requested, ...(Array.isArray(settings.hdriFallbacks) ? settings.hdriFallbacks : HDRI_FALLBACKS).filter((u) => u !== requested)];
  const loader = new HDRLoader();
  let hdr = null, used = null;
  for (const url of candidates) {
    try { hdr = await loader.loadAsync(url); used = url; break; }
    catch (err) { console.warn(`[studio-lighting] HDR failed (${url}): ${err?.message || err}`); }
  }
  let rt, fallback = false;
  if (hdr) {
    hdr.mapping = THREE.EquirectangularReflectionMapping;
    hdr.colorSpace = THREE.LinearSRGBColorSpace;
    rt = pmrem.fromEquirectangular(hdr);
    hdr.dispose();
  } else {
    console.warn('[studio-lighting] no HDR available, using RoomEnvironment');
    const room = new RoomEnvironment();
    rt = pmrem.fromScene(room, 0.04);
    room.dispose?.();
    fallback = true; used = 'RoomEnvironment';
  }
  pmrem.dispose();
  rt.texture.name = `studio-lighting.pmrem.${used.split('/').pop()}`;
  scene.environment = rt.texture;
  scene.environmentIntensity = settings.environmentIntensity;
  scene.environmentRotation.set(0, settings.environmentRotation, 0);
  return { rt, envTexture: rt.texture, hdriUsed: used, fallback };
}

export async function createStudioLighting({ scene, renderer, options = {} }) {
  if (!scene) throw new Error('createStudioLighting: scene is required');
  if (!renderer) throw new Error('createStudioLighting: renderer is required');
  const settings = { ...STUDIO_LIGHTING_DEFAULTS, ...options };
  for (const k of Object.keys(STUDIO_LIGHTING_DEFAULTS)) {
    if (settings[k] === undefined) settings[k] = STUDIO_LIGHTING_DEFAULTS[k];
  }

  RectAreaLightUniformsLib.init();
  const envInfo = await loadStudioEnv(renderer, scene, settings);
  if (settings.setBackground) scene.background = col(settings.background);

  if (settings.configureShadowMap) {
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;   // r187: PCF + shadow.radius
    renderer.shadowMap.autoUpdate = true;
    renderer.shadowMap.needsUpdate = true;
  }
  if (settings.exposure !== undefined && Number.isFinite(Number(settings.exposure))) {
    renderer.toneMappingExposure = Number(settings.exposure);
  }

  const added = [];
  const add = (o) => { if (settings.addToScene) { scene.add(o); added.push(o); } };

  // 1. Key soft daylight (shadows)
  const keyIntensity = Math.max(0, finite(settings.keyIntensity, 2.7) * finite(settings.key, 1));
  const key = new THREE.DirectionalLight(col(settings.keyColor), keyIntensity);
  key.name = 'studio.key.directional';
  key.position.copy(v3(settings.keyPosition));
  key.target.position.copy(v3(settings.keyTarget));
  key.castShadow = true;
  const sm = Math.max(512, Math.round(finite(settings.shadowMapSize, 4096)));
  key.shadow.mapSize.set(sm, sm);
  const ext = finite(settings.shadowExtent, 2.3);
  key.shadow.camera.left = -ext; key.shadow.camera.right = ext;
  key.shadow.camera.top = ext; key.shadow.camera.bottom = -ext;
  key.shadow.camera.near = finite(settings.shadowNear, 0.5);
  key.shadow.camera.far = finite(settings.shadowFar, 10.0);
  key.shadow.bias = finite(settings.shadowBias, -0.00022);
  key.shadow.normalBias = finite(settings.shadowNormalBias, 0.015);
  key.shadow.radius = finite(settings.shadowRadius, 6.5);
  add(key); add(key.target);

  // 2. Big softbox panel
  const softboxIntensity = Math.max(0, finite(settings.softboxIntensity, 3.2) * finite(settings.softbox, 1));
  const softbox = new THREE.RectAreaLight(col(settings.softboxColor), softboxIntensity, finite(settings.softboxWidth, 3.0), finite(settings.softboxHeight, 2.0));
  softbox.name = 'studio.softbox.panel';
  softbox.position.copy(v3(settings.softboxPosition));
  softbox.lookAt(v3(settings.softboxLookAt));
  add(softbox);

  // 3. Fill (front-right)
  const fillIntensity = Math.max(0, finite(settings.fillIntensity, 0.55) * finite(settings.fill, 1));
  const fill = new THREE.DirectionalLight(col(settings.fillColor), fillIntensity);
  fill.name = 'studio.fill.directional';
  fill.position.copy(v3(settings.fillPosition));
  fill.target.position.copy(v3(settings.fillTarget));
  add(fill); add(fill.target);

  // 4. Hemisphere bounce
  const hemiIntensity = Math.max(0, finite(settings.hemiIntensity, 0.32) * finite(settings.hemi, 1));
  const hemi = new THREE.HemisphereLight(col(settings.hemiSky), col(settings.hemiGround), hemiIntensity);
  hemi.name = 'studio.bounce.hemi';
  add(hemi);

  // 5. Subtle cool rim
  const rimIntensity = Math.max(0, finite(settings.rimIntensity, 0.45) * finite(settings.rim, 1));
  const rim = new THREE.DirectionalLight(col(settings.rimColor), rimIntensity);
  rim.name = 'studio.rim.directional';
  rim.position.copy(v3(settings.rimPosition));
  rim.target.position.copy(v3(settings.rimTarget));
  add(rim); add(rim.target);

  // 5b. Neutral wall wash (soft ceiling strip aimed at the wall)
  const wallWashIntensity = Math.max(0, finite(settings.wallWashIntensity, 8.0) * finite(settings.wallWash, 1));
  const wallWash = new THREE.RectAreaLight(col(settings.wallWashColor), wallWashIntensity, finite(settings.wallWashWidth, 3.2), finite(settings.wallWashHeight, 0.6));
  wallWash.name = 'studio.wallWash.panel';
  wallWash.position.copy(v3(settings.wallWashPosition));
  wallWash.lookAt(v3(settings.wallWashLookAt));
  add(wallWash);

  // 6. Dappled leaf gobo spot
  const goboIntensity = Math.max(0, finite(settings.goboIntensity, 45.0) * finite(settings.gobo, 1));
  const gobo = new THREE.SpotLight(col(settings.goboColor), goboIntensity, finite(settings.goboDistance, 9), finite(settings.goboAngle, 0.52), finite(settings.goboPenumbra, 0.72), finite(settings.goboDecay, 2));
  gobo.name = 'studio.gobo.leaves';
  gobo.position.copy(v3(settings.goboPosition));
  gobo.target.position.copy(v3(settings.goboTarget));
  gobo.castShadow = false;
  const goboTex = makeLeafGoboTexture(finite(settings.goboSeed, 11));
  gobo.map = goboTex;
  add(gobo); add(gobo.target);

  const lights = [key, softbox, fill, hemi, rim, wallWash, gobo];
  Object.assign(settings, {
    hdriUsed: envInfo.hdriUsed,
    hdriFallback: envInfo.fallback,
    shadowMapType: 'PCFShadowMap',
    keyIntensityEffective: keyIntensity,
    softboxIntensityEffective: softboxIntensity,
    fillIntensityEffective: fillIntensity,
    hemiIntensityEffective: hemiIntensity,
    rimIntensityEffective: rimIntensity,
    wallWashIntensityEffective: wallWashIntensity,
    goboIntensityEffective: goboIntensity,
    addedToScene: !!settings.addToScene,
  });

  let disposed = false;
  return {
    lights, key, softbox, fill, hemi, rim, wallWash, gobo, targets: [key.target, fill.target, rim.target, gobo.target],
    envTexture: envInfo.envTexture, envRenderTarget: envInfo.rt, environmentIntensity: scene.environmentIntensity,
    goboTexture: goboTex,
    update(_t) {}, // static studio rig; deterministic
    dispose() {
      if (disposed) return;
      disposed = true;
      for (const o of added) if (o.parent) o.parent.remove(o);
      for (const l of lights) { l.dispose?.(); if (l.shadow?.map) { l.shadow.map.dispose(); l.shadow.map = null; } }
      goboTex.dispose();
      if (scene.environment === envInfo.envTexture) { scene.environment = null; scene.environmentRotation.set(0, 0, 0); }
      envInfo.rt.dispose();
    },
    settings,
  };
}
