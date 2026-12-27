// Filmic post-processing pipeline for the robot-sort render (three r187, WebGL2).
//
// Pass order (all HDR work happens in linear scene-referred half-float):
//   RenderPass (HalfFloat RGBA, MSAA x4)
//     -> BokehPass (optional subtle DOF; word plane in focus)
//     -> GTAOPass (contact AO, Default output, denoised)
//     -> UnrealBloomPass (high threshold, low strength)
//     -> OutputPass (Neutral default; AgX/ACES selectable + sRGB; the ONLY tone
//        map + color conversion)
//     -> FilmGradePass (display-referred: split tone, gentle S-curve, <=7%
//        vignette, deterministic 30 fps film grain <= ~1.2/255, tiny CA)
//
// Usage:
//   import { configureRenderer, createPostPipeline, parsePostOptions } from './postfx.js';
//   configureRenderer(renderer, { toneMapping: 'neutral', exposure: 1.12 });
//   renderer.setPixelRatio(1);
//   renderer.setSize(W, H, false);
//   const post = createPostPipeline({ renderer, scene, camera, width: W, height: H,
//     options: parsePostOptions(location.search) });
//   post.render({ time: frameIndex / 30 });   // instead of renderer.render()
//   const jpeg = canvas.toDataURL('image/jpeg', 0.92);  // preserveDrawingBuffer:true
//
// Wiring notes:
//   * createLighting() sets scene.environment + lights + shadow map type; this
//     module sets renderer.outputColorSpace, toneMapping and toneMappingExposure.
//     Call configureRenderer (or createPostPipeline) after creating the renderer.
//   * Do not call renderer.render() afterwards: the final FilmGradePass is the
//     only pass that draws to the default framebuffer. Do not enable
//     renderer.toneMapping anywhere else; RenderPass targets are half-float and
//     three disables material tone mapping when drawing into render targets.
//   * Keep renderer pixel ratio at 1. The composer renders at exact pixel
//     dimensions passed to the constructor / setSize().
//   * The last pass writes raw display-encoded values to the canvas, so the
//     preserveDrawingBuffer canvas can be captured with toDataURL directly.

import * as THREE from 'three';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { GTAOPass } from 'three/addons/postprocessing/GTAOPass.js';
import { UnrealBloomPass } from 'three/addons/postprocessing/UnrealBloomPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { ShaderPass } from 'three/addons/postprocessing/ShaderPass.js';
import { BokehPass } from 'three/addons/postprocessing/BokehPass.js';

export const FPS = 30;

const TONE_MAP_BY_NAME = {
  agx: THREE.AgXToneMapping,
  agxtone: THREE.AgXToneMapping,
  agxtonemapping: THREE.AgXToneMapping,
  neutral: THREE.NeutralToneMapping,
  neutraltonemapping: THREE.NeutralToneMapping,
  aces: THREE.ACESFilmicToneMapping,
  acesfilmic: THREE.ACESFilmicToneMapping,
  reinhard: THREE.ReinhardToneMapping,
  cineon: THREE.CineonToneMapping,
  linear: THREE.LinearToneMapping,
  none: THREE.NoToneMapping,
};

const NAME_BY_TONE_MAP = new Map([
  [THREE.AgXToneMapping, 'agx'],
  [THREE.NeutralToneMapping, 'neutral'],
  [THREE.ACESFilmicToneMapping, 'aces'],
  [THREE.ReinhardToneMapping, 'reinhard'],
  [THREE.CineonToneMapping, 'cineon'],
  [THREE.LinearToneMapping, 'linear'],
  [THREE.NoToneMapping, 'none'],
]);

export function resolveToneMapping(value) {
  if (typeof value === 'string') {
    const key = value.trim().toLowerCase().replace(/[\s_-]+/g, '');
    const found = TONE_MAP_BY_NAME[key];
    if (found !== undefined) return found;
    throw new Error(`postfx: unknown toneMapping "${value}" (use agx, neutral or aces)`);
  }
  if (typeof value === 'number') return value;
  return THREE.NeutralToneMapping;
}

export function toneMappingName(value) {
  const constant = resolveToneMapping(value);
  return NAME_BY_TONE_MAP.get(constant) || 'custom';
}

/**
 * Recommended renderer configuration. Call once after creating WebGLRenderer
 * and before creating the first materials/lights (shadow map type requires a
 * shader recompile if changed later).
 */
export function configureRenderer(renderer, { toneMapping = 'neutral', exposure = 1.12, shadows = true } = {}) {
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = resolveToneMapping(toneMapping);
  renderer.toneMappingExposure = Number.isFinite(Number(exposure)) ? Number(exposure) : 1.0;
  renderer.setPixelRatio(1);
  if (shadows) {
    renderer.shadowMap.enabled = true;
    // r187 removed PCFSoftShadowMap; PCFShadowMap uses a rotated Vogel disk
    // whose softness comes from light.shadow.radius (set in lighting.js).
    renderer.shadowMap.type = THREE.PCFShadowMap;
  }
  return renderer;
}

export const RECOMMENDED_RENDERER_SETTINGS = Object.freeze({
  antialias: true,
  alpha: false,
  powerPreference: 'high-performance',
  preserveDrawingBuffer: true,
  pixelRatio: 1,
  outputColorSpace: 'srgb',
  toneMapping: 'neutral',
  toneMappingExposure: 1.12,
  shadowMapEnabled: true,
  shadowMapType: 'PCFShadowMap (r187; control softness with light.shadow.radius)',
  composerRenderTarget: 'HalfFloatType RGBA, depthBuffer true, samples 4',
});

export const FILM_DEFAULTS = Object.freeze({
  enabled: true,
  grain: 0.0046,        // display-referred peak amplitude; 0.0046 = ~1.17 / 255
  vignette: 0.068,      // corner darkening fraction (<= 0.08 hard cap)
  contrast: 0.18,       // 0..1 blend toward a smooth S-curve (0.5 pivot)
  saturation: 1.04,
  ca: 0.0004,           // radial chromatic aberration (sub-pixel, outer field)
  coolShadows: 0.05,    // multiplicative split-tone strength
  warmHighlights: 0.04,
});

export const POST_DEFAULTS = Object.freeze({
  toneMapping: 'neutral',
  exposure: 1.12,
  msaa: 4,
  configureRenderer: true,
  gtao: Object.freeze({
    enabled: true,
    blend: 0.82,
    radius: 0.20,           // world-space AO radius (m)
    scale: 2.2,             // AO power (higher = darker contact)
    thickness: 0.12,        // depth thickness guard (m): rejects robot-on-wall halos
    distanceExponent: 1.4,
    distanceFallOff: 1.0,
    samples: 16,
    output: 'default',      // 'default' | 'ao' | 'denoise'
    denoiseRadius: 8,
    lumaPhi: 10,
    depthPhi: 2,
    normalPhi: 3,
    rings: 2,
    denoiseSamples: 16,
    radiusExponent: 2,
  }),
  bloom: Object.freeze({
    enabled: true,
    strength: 0.12,
    radius: 0.38,
    threshold: 1.90,        // only true speculars/emissives (>1.9 HDR) bloom; white paint stays crisp
  }),
  dof: Object.freeze({
    enabled: true,
    focus: 2.15,            // metres along camera view axis (word plane)
    aperture: 0.006,        // BokehShader aperture (smaller = deeper focus)
    maxBlur: 0.0045,        // max UV blur radius
  }),
  film: FILM_DEFAULTS,
});

// ---------------------------------------------------------------------------
// Final film / grade shader (display-referred, runs AFTER OutputPass).
// ---------------------------------------------------------------------------
export const FilmGradeShader = {
  name: 'FilmGradeShader',
  uniforms: {
    tDiffuse: { value: null },
    uSeed: { value: 0 },
    uResolution: { value: new THREE.Vector2(1600, 900) },
    uGrain: { value: FILM_DEFAULTS.grain },
    uVignette: { value: FILM_DEFAULTS.vignette },
    uContrast: { value: FILM_DEFAULTS.contrast },
    uSaturation: { value: FILM_DEFAULTS.saturation },
    uCA: { value: FILM_DEFAULTS.ca },
    uCoolShadows: { value: FILM_DEFAULTS.coolShadows },
    uWarmHighlights: { value: FILM_DEFAULTS.warmHighlights },
  },
  vertexShader: /* glsl */ `
    varying vec2 vUv;
    void main() {
      vUv = uv;
      gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
    }
  `,
  fragmentShader: /* glsl */ `
    precision highp float;
    uniform sampler2D tDiffuse;
    uniform float uSeed;
    uniform vec2 uResolution;
    uniform float uGrain;
    uniform float uVignette;
    uniform float uContrast;
    uniform float uSaturation;
    uniform float uCA;
    uniform float uCoolShadows;
    uniform float uWarmHighlights;
    varying vec2 vUv;

    float hash12(vec2 p) {
      vec3 p3 = fract(vec3(p.xyx) * 0.1031);
      p3 += dot(p3, p3.yzx + 33.33);
      return fract((p3.x + p3.y) * p3.z);
    }

    void main() {
      vec2 uv = vUv;
      vec2 centered = uv - 0.5;
      float r2 = dot(centered, centered);

      // Tiny radial chromatic aberration, zero at centre; only in outer field.
      vec2 caOff = centered * (uCA * r2 * 4.0);
      vec3 col;
      col.r = texture2D(tDiffuse, uv + caOff).r;
      col.g = texture2D(tDiffuse, uv).g;
      col.b = texture2D(tDiffuse, uv - caOff).b;

      // Restrained split tone: slightly cool shadows, warm highlights.
      float luma = dot(col, vec3(0.2126, 0.7152, 0.0722));
      float shadowW = 1.0 - smoothstep(0.0, 0.38, luma);
      float highlightW = smoothstep(0.52, 1.0, luma);
      col *= mix(vec3(1.0),
                 vec3(1.0 - uCoolShadows, 1.0 - uCoolShadows * 0.28, 1.0 + uCoolShadows * 1.35),
                 shadowW);
      col *= mix(vec3(1.0),
                 vec3(1.0 + uWarmHighlights, 1.0 + uWarmHighlights * 0.18, 1.0 - uWarmHighlights * 1.15),
                 highlightW);
      col = clamp(col, 0.0, 1.0);

      // Gentle display-referred S-curve (0 and 1 fixed, pivot 0.5) for AgX/Neutral.
      vec3 curved = col * col * (3.0 - 2.0 * col);
      col = mix(col, curved, uContrast);

      // Saturation.
      float l2 = dot(col, vec3(0.2126, 0.7152, 0.0722));
      col = mix(vec3(l2), col, uSaturation);

      // Aspect-correct circular vignette, max darkening = uVignette at corners.
      float aspect = uResolution.x / max(uResolution.y, 1.0);
      vec2 vc = centered * vec2(aspect, 1.0);
      float vr = length(vc) / length(vec2(aspect * 0.5, 0.5));
      float vig = 1.0 - uVignette * smoothstep(0.52, 1.0, vr);
      col *= vig;

      // Deterministic 30 fps monochrome film grain (triangular distribution).
      // uSeed is the frame index; identical frames produce identical pixels.
      vec2 px = floor(gl_FragCoord.xy);
      float seed = mod(uSeed, 4096.0);
      float g1 = hash12(px + vec2(seed * 17.31 + 3.1, seed * 7.17 + 11.7));
      float g2 = hash12(px + vec2(seed * 5.73 + 23.9, seed * 13.67 + 2.3));
      float grain = (g1 + g2 - 1.0) * uGrain;
      float grainW = 0.55 + 0.45 * smoothstep(0.02, 0.4, l2);
      col += grain * grainW;

      gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    }
  `,
};

// ---------------------------------------------------------------------------
// Options helpers
// ---------------------------------------------------------------------------
function mergePostOptions(base, partial) {
  const out = {
    ...base,
    gtao: { ...base.gtao, ...(partial.gtao || {}) },
    bloom: { ...base.bloom, ...(partial.bloom || {}) },
    dof: { ...base.dof, ...(partial.dof || {}) },
    film: { ...base.film, ...(partial.film || {}) },
  };
  for (const k of ['toneMapping', 'exposure', 'msaa', 'configureRenderer']) {
    if (partial[k] !== undefined) out[k] = partial[k];
  }
  return out;
}

function flattenDefaults() {
  return {
    toneMapping: POST_DEFAULTS.toneMapping,
    exposure: POST_DEFAULTS.exposure,
    msaa: POST_DEFAULTS.msaa,
    configureRenderer: POST_DEFAULTS.configureRenderer,
    gtao: { ...POST_DEFAULTS.gtao },
    bloom: { ...POST_DEFAULTS.bloom },
    dof: { ...POST_DEFAULTS.dof },
    film: { ...POST_DEFAULTS.film },
  };
}

/**
 * Parse look-dev query parameters for post-processing.
 * Accepts URLSearchParams / query string / plain object.
 *
 * Recognised keys:
 *   tm (agx|neutral|aces), exposure,
 *   ao (0/1), aoBlend, aoRadius, aoScale, aoThick, aoDebug (default|ao|denoise),
 *   bloom (0/1), bloomStrength, bloomThreshold, bloomRadius,
 *   dof (0/1), focus, dofAperture, dofMaxBlur,
 *   film (0/1), grain, vignette, contrast, saturation, ca,
 *   cool, warm (split tone strengths)
 */
export function parsePostOptions(input) {
  const out = {};
  let get;
  let has;
  if (typeof input === 'string') {
    const p = new URLSearchParams(input.startsWith('?') ? input.slice(1) : input);
    get = (k) => p.get(k);
    has = (k) => p.has(k);
  } else if (input && typeof input.get === 'function') {
    get = (k) => input.get(k);
    has = (k) => input.has(k);
  } else if (input && typeof input === 'object') {
    get = (k) => (input[k] === undefined || input[k] === null ? null : String(input[k]));
    has = (k) => input[k] !== undefined && input[k] !== null;
  } else {
    return out;
  }

  const bool = (v) => {
    const s = String(v).toLowerCase();
    return !(s === '0' || s === 'false' || s === 'off' || s === 'no');
  };
  const readNum = (key) => {
    if (!has(key)) return undefined;
    const n = Number(get(key));
    return Number.isFinite(n) ? n : undefined;
  };
  const set = (key, path, transform = (v) => v) => {
    const n = readNum(key);
    if (n === undefined) return;
    const [group, name] = path.includes('.') ? path.split('.') : [null, path];
    if (group) {
      out[group] = out[group] || {};
      out[group][name] = transform(n);
    } else {
      out[name] = transform(n);
    }
  };

  if (has('tm')) out.toneMapping = get('tm');
  set('exposure', 'exposure');
  if (has('ao')) out.gtao = { ...(out.gtao || {}), enabled: bool(get('ao')) };
  if (has('aoBlend')) out.gtao = { ...(out.gtao || {}), blend: readNum('aoBlend') };
  if (has('aoRadius')) out.gtao = { ...(out.gtao || {}), radius: readNum('aoRadius') };
  if (has('aoScale')) out.gtao = { ...(out.gtao || {}), scale: readNum('aoScale') };
  if (has('aoThick')) out.gtao = { ...(out.gtao || {}), thickness: readNum('aoThick') };
  if (has('aoDebug')) out.gtao = { ...(out.gtao || {}), output: get('aoDebug') };
  if (has('bloom')) out.bloom = { ...(out.bloom || {}), enabled: bool(get('bloom')) };
  if (has('bloomStrength')) out.bloom = { ...(out.bloom || {}), strength: readNum('bloomStrength') };
  if (has('bloomThreshold')) out.bloom = { ...(out.bloom || {}), threshold: readNum('bloomThreshold') };
  if (has('bloomRadius')) out.bloom = { ...(out.bloom || {}), radius: readNum('bloomRadius') };
  if (has('dof')) out.dof = { ...(out.dof || {}), enabled: bool(get('dof')) };
  if (has('focus')) out.dof = { ...(out.dof || {}), focus: readNum('focus') };
  if (has('dofAperture')) out.dof = { ...(out.dof || {}), aperture: readNum('dofAperture') };
  if (has('dofMaxBlur')) out.dof = { ...(out.dof || {}), maxBlur: readNum('dofMaxBlur') };
  if (has('film')) out.film = { ...(out.film || {}), enabled: bool(get('film')) };
  if (has('grain')) out.film = { ...(out.film || {}), grain: readNum('grain') };
  if (has('vignette')) out.film = { ...(out.film || {}), vignette: readNum('vignette') };
  if (has('contrast')) out.film = { ...(out.film || {}), contrast: readNum('contrast') };
  if (has('saturation')) out.film = { ...(out.film || {}), saturation: readNum('saturation') };
  if (has('ca')) out.film = { ...(out.film || {}), ca: readNum('ca') };
  if (has('cool')) out.film = { ...(out.film || {}), coolShadows: readNum('cool') };
  if (has('warm')) out.film = { ...(out.film || {}), warmHighlights: readNum('warm') };
  return out;
}

// ---------------------------------------------------------------------------
// Pipeline
// ---------------------------------------------------------------------------
/**
 * @param {{renderer: THREE.WebGLRenderer, scene: THREE.Scene, camera: THREE.Camera,
 *          width: number, height: number, options?: object}} args
 */
export function createPostPipeline({ renderer, scene, camera, width, height, options = {} }) {
  if (!renderer) throw new Error('createPostPipeline: renderer is required');
  if (!scene) throw new Error('createPostPipeline: scene is required');
  if (!camera) throw new Error('createPostPipeline: camera is required');

  const W = Math.max(1, Math.round(width || 1));
  const H = Math.max(1, Math.round(height || 1));
  let opts = mergePostOptions(flattenDefaults(), options || {});

  if (opts.configureRenderer !== false) {
    configureRenderer(renderer, {
      toneMapping: opts.toneMapping,
      exposure: opts.exposure,
    });
  } else {
    // Still respect explicit toneMapping/exposure overrides from the caller.
    renderer.toneMapping = resolveToneMapping(opts.toneMapping);
    renderer.toneMappingExposure = Number(opts.exposure);
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.setPixelRatio(1);
  }

  // --- HalfFloat MSAA composer buffers --------------------------------------
  const samples = Math.max(0, Math.min(8, Math.round(opts.msaa ?? 4)));
  const renderTarget = new THREE.WebGLRenderTarget(W, H, {
    type: THREE.HalfFloatType,
    format: THREE.RGBAFormat,
    minFilter: THREE.LinearFilter,
    magFilter: THREE.LinearFilter,
    depthBuffer: true,
    stencilBuffer: false,
    samples,
  });
  renderTarget.texture.name = 'PostFX.HDR.MSAA';
  renderTarget.texture.generateMipmaps = false;

  const composer = new EffectComposer(renderer, renderTarget);
  composer.setPixelRatio(1);
  composer.setSize(W, H);

  // --- Pass 0: beauty (linear HDR, MSAA) ------------------------------------
  const renderPass = new RenderPass(scene, camera);
  renderPass.name = 'RenderPass';
  composer.addPass(renderPass);

  // --- Pass 1: optional depth of field (linear HDR, before AO/bloom/tonemap) --
  const dofPass = new BokehPass(scene, camera, {
    focus: opts.dof.focus,
    aperture: opts.dof.aperture,
    maxblur: opts.dof.maxBlur,
  });
  dofPass.enabled = !!opts.dof.enabled;
  composer.addPass(dofPass);

  // --- Pass 2: GTAO (grounding / contact shadows) ---------------------------
  const gtaoPass = new GTAOPass(scene, camera, W, H);
  gtaoPass.output = GTAOPass.OUTPUT.Default;
  gtaoPass.blendIntensity = opts.gtao.blend;
  gtaoPass.clear = true;
  composer.addPass(gtaoPass);

  // --- Pass 3: subtle bloom -------------------------------------------------
  const bloomPass = new UnrealBloomPass(
    new THREE.Vector2(W, H),
    opts.bloom.strength,
    opts.bloom.radius,
    opts.bloom.threshold,
  );
  composer.addPass(bloomPass);

  // --- Pass 4: tone mapping + sRGB (the only color conversion in the chain) --
  const outputPass = new OutputPass();
  composer.addPass(outputPass);

  // --- Pass 5: final film grade (display-referred, renders to screen) -------
  const filmPass = new ShaderPass(FilmGradeShader);
  filmPass.material.name = 'FilmGradeShader';
  composer.addPass(filmPass);

  const AO_OUTPUTS = {
    default: GTAOPass.OUTPUT.Default,
    ao: GTAOPass.OUTPUT.AO,
    denoise: GTAOPass.OUTPUT.Denoise,
    off: GTAOPass.OUTPUT.Off,
  };

  function applyGtaoOptions() {
    const g = opts.gtao;
    gtaoPass.enabled = !!g.enabled;
    gtaoPass.blendIntensity = Math.max(0, Math.min(1, Number(g.blend)));
    const key = String(g.output || 'default').toLowerCase();
    gtaoPass.output = AO_OUTPUTS[key] !== undefined ? AO_OUTPUTS[key] : GTAOPass.OUTPUT.Default;
    gtaoPass.updateGtaoMaterial({
      radius: Number(g.radius),
      scale: Number(g.scale),
      thickness: Number(g.thickness),
      distanceExponent: Number(g.distanceExponent),
      distanceFallOff: Number(g.distanceFallOff),
      samples: Math.max(4, Math.min(32, Math.round(Number(g.samples)))),
    });
    gtaoPass.updatePdMaterial({
      lumaPhi: Number(g.lumaPhi),
      depthPhi: Number(g.depthPhi),
      normalPhi: Number(g.normalPhi),
      radius: Number(g.denoiseRadius),
      rings: Math.max(1, Math.min(4, Math.round(Number(g.rings)))),
      samples: Math.max(4, Math.min(32, Math.round(Number(g.denoiseSamples)))),
      radiusExponent: Number(g.radiusExponent),
    });
    // AO is computed from the beauty pass camera; keep its clip planes current.
    gtaoPass.camera = camera;
  }

  function applyBloomOptions() {
    const b = opts.bloom;
    bloomPass.enabled = !!b.enabled;
    bloomPass.strength = Math.max(0, Number(b.strength));
    bloomPass.radius = Math.max(0, Math.min(1, Number(b.radius)));
    bloomPass.threshold = Math.max(0, Number(b.threshold));
  }

  function applyDofOptions() {
    const d = opts.dof;
    dofPass.enabled = !!d.enabled;
    dofPass.camera = camera;
    dofPass.uniforms.focus.value = Math.max(0.05, Number(d.focus));
    dofPass.uniforms.aperture.value = Math.max(0, Number(d.aperture));
    dofPass.uniforms.maxblur.value = Math.max(0, Number(d.maxBlur));
    dofPass.uniforms.aspect.value = W / H;
    dofPass.uniforms.nearClip.value = camera.near;
    dofPass.uniforms.farClip.value = camera.far;
  }

  function applyFilmOptions() {
    const f = opts.film;
    filmPass.enabled = !!f.enabled;
    const u = filmPass.uniforms;
    u.uGrain.value = Math.max(0, Math.min(0.0058, Number(f.grain)));      // hard cap ~1.48/255
    u.uVignette.value = Math.max(0, Math.min(0.08, Number(f.vignette)));  // hard cap 8%
    u.uContrast.value = Math.max(0, Math.min(1, Number(f.contrast)));
    u.uSaturation.value = Math.max(0, Number(f.saturation));
    u.uCA.value = Math.max(0, Number(f.ca));
    u.uCoolShadows.value = Math.max(0, Number(f.coolShadows));
    u.uWarmHighlights.value = Math.max(0, Number(f.warmHighlights));
  }

  function syncCameraClip() {
    if (!camera) return;
    dofPass.uniforms.nearClip.value = camera.near;
    dofPass.uniforms.farClip.value = camera.far;
    dofPass.camera = camera;
    gtaoPass.camera = camera;
    renderPass.camera = camera;
  }

  applyGtaoOptions();
  applyBloomOptions();
  applyDofOptions();
  applyFilmOptions();

  let lastTime = 0;
  let lastFrame = 0;

  function render(arg) {
    // Accept render({ time, frame }) or render(timeSeconds).
    let time = lastTime;
    let frame = null;
    if (typeof arg === 'number') {
      time = arg;
    } else if (arg && typeof arg === 'object') {
      if (Number.isFinite(arg.time)) time = arg.time;
      if (Number.isFinite(arg.frame)) frame = arg.frame;
    }
    lastTime = time;
    lastFrame = frame !== null ? Math.round(frame) : Math.round(time * FPS);
    filmPass.uniforms.uSeed.value = lastFrame;
    filmPass.uniforms.uResolution.value.set(W, H);
    syncCameraClip();
    // Fixed delta keeps any pass using delta time deterministic.
    composer.render(1 / FPS);
    return lastFrame;
  }

  function setSize(w, h) {
    const nw = Math.max(1, Math.round(w));
    const nh = Math.max(1, Math.round(h));
    if (nw === width && nh === height) return;
    width = nw;
    height = nh;
    composer.setSize(nw, nh);
    filmPass.uniforms.uResolution.value.set(nw, nh);
    dofPass.uniforms.aspect.value = nw / nh;
  }

  function setCamera(cam) {
    if (!cam) return;
    camera = cam;
    renderPass.camera = cam;
    dofPass.camera = cam;
    gtaoPass.camera = cam;
    syncCameraClip();
  }

  function setOptions(partial = {}) {
    partial = partial || {};
    opts = mergePostOptions(opts, partial);
    if (partial.toneMapping !== undefined) {
      renderer.toneMapping = resolveToneMapping(opts.toneMapping);
    }
    if (partial.exposure !== undefined) {
      renderer.toneMappingExposure = Number(opts.exposure);
    }
    if (partial.gtao) applyGtaoOptions();
    if (partial.bloom) applyBloomOptions();
    if (partial.dof) applyDofOptions();
    if (partial.film) applyFilmOptions();
    return api;
  }

  function dispose() {
    for (const pass of composer.passes) {
      try { pass.dispose?.(); } catch (err) { console.warn('[postfx] pass dispose failed', err); }
    }
    composer.dispose();
    renderTarget.dispose();
  }

  const api = {
    composer,
    passes: {
      render: renderPass,
      dof: dofPass,
      gtao: gtaoPass,
      bloom: bloomPass,
      output: outputPass,
      film: filmPass,
    },
    render,
    setSize,
    setCamera,
    setOptions,
    dispose,
    get width() { return width; },
    get height() { return height; },
    get options() { return opts; },
    get exposure() { return renderer.toneMappingExposure; },
    set exposure(v) {
      const n = Number(v);
      if (Number.isFinite(n)) {
        opts.exposure = n;
        renderer.toneMappingExposure = n;
      }
    },
    get toneMapping() { return toneMappingName(renderer.toneMapping); },
    set toneMapping(v) {
      const c = resolveToneMapping(v);
      opts.toneMapping = toneMappingName(c);
      renderer.toneMapping = c;
    },
    get toneMappingConstant() { return renderer.toneMapping; },
    get lastFrame() { return lastFrame; },
    get renderer() { return renderer; },
    get scene() { return scene; },
    get camera() { return camera; },
  };

  return api;
}
