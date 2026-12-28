// AHSAN.FOO Robot Sort Studio — client.
// Everything runs in the visitor's browser: the FR3 IK planner, the Three.js
// studio, WebCodecs H.264 encoding (worker) and MP4 muxing. No backend.

import { CONFIG as PLANNER_CONFIG, generateFilm } from './app-planner.js';
import { createFilmStudio } from './film-engine.js';

const $ = (id) => document.getElementById(id);
const MAX_HISTORY = 6;
const RENDER_W = 1280;
const RENDER_H = 720;
const RENDER_FPS = 30;
const RENDER_BITRATE = 6_000_000;

const FALLBACK_CONFIG = PLANNER_CONFIG;

const SAMPLE = {
  id: 'sample', isSample: true, text: 'AHSAN.FOO', style: 'unsteady', palette: 'split', duration: 18.5,
  videoUrl: 'sample.mp4', posterUrl: 'sample-poster.jpg', ext: 'mp4', width: 1920, height: 1080,
  missed: 5, aborted: 6, letters: 9,
};

const TIMELINE_LABEL = {
  planning: 'Solving Jacobian IK for every frame',
  loading: 'Loading the studio',
  rendering: 'Rendering frames',
  encoding: 'Encoding silent MP4',
};

const state = {
  config: FALLBACK_CONFIG,
  style: 'unsteady',
  palette: 'split',
  pending: false,
  lastPayload: null,
  currentFilm: null,   // last completed film object (or null for the sample)
  history: [],
  stageMode: 'sample', // 'sample' | 'job'
  reducedMotion: window.matchMedia('(prefers-reduced-motion: reduce)').matches,
  studio: null,
  studioPromise: null,
};

const el = {
  form: $('generator'), input: $('text-input'), textCard: $('text-card'), help: $('text-help'),
  letterCount: $('letter-count'), counter: document.querySelector('.counter'),
  chips: $('example-chips'),
  styleControl: $('style-control'), paletteControl: $('palette-control'),
  styleHelp: $('style-help'), paletteHelp: $('palette-help'),
  generateBtn: $('generate-btn'), generateLabel: $('generate-label'), surpriseBtn: $('surprise-btn'),
  stageCard: document.querySelector('.stage-card'), stageFrame: $('stage-frame'),
  renderCanvas: $('render-canvas'), preview: $('preview'), overlay: $('frame-overlay'),
  overlayKicker: $('overlay-kicker'), overlayTitle: $('overlay-title'),
  progressBar: $('progress-bar'), progressFill: $('progress-fill'),
  overlayStage: $('overlay-stage'), overlayPct: $('overlay-pct'), overlayNote: $('overlay-note'),
  overlayError: $('overlay-error'), overlayErrorText: $('overlay-error-text'), retryBtn: $('retry-btn'),
  badge: $('stage-badge'), badgeLabel: $('badge-label'), stageNote: $('stage-note'),
  title: $('stage-title'), sub: $('stage-sub'), statChips: $('stat-chips'),
  downloadBtn: $('download-btn'), downloadLabel: $('download-label'), zipBtn: $('zip-btn'),
  history: $('history'), historyStrip: $('history-strip'),
  live: $('live-region'),
};

const tick = (ms = 0) => new Promise((resolve) => window.setTimeout(resolve, ms));

// ---------------------------------------------------------------------------
// Text helpers
// ---------------------------------------------------------------------------
function normalize(raw) {
  let s = String(raw ?? '').normalize('NFD').replace(/[\u0300-\u036f]/g, '').toUpperCase();
  s = s.replace(/[\u2018\u2019`\u00b4]/g, "'").replace(/[\u201c\u201d]/g, '').replace(/[\u2013\u2014\u2212]/g, '-');
  return s.replace(/\s+/g, ' ').trim();
}
function letterCountOf(raw) {
  return [...normalize(raw)].filter((c) => c !== ' ').length;
}
function rawLetterCount(raw) {
  return [...String(raw ?? '')].filter((c) => c !== ' ' && c !== '\t' && c !== '\n').length;
}
function safeAllowed() {
  return state.config.allowed || FALLBACK_CONFIG.allowed;
}

function rowWidthAt(text, n, scale) {
  const L = state.config.layout || FALLBACK_CONFIG.layout;
  const glyphs = state.config.glyphs || {};
  const gap = L.gap * Math.max(0.84, Math.min(1, scale));
  const rowGap = n <= 2 ? Math.max(gap, 0.155) : n === 3 ? Math.max(gap, 0.074) : gap;
  const sf = (L.capHeight * scale - 2 * L.bevel) / L.capUnits;
  const tokens = [...text].map((ch) => {
    if (ch === ' ') return L.spaceWidth * scale;
    const g = glyphs[ch];
    return g ? (g.w / 1000) * sf + 2 * L.bevel : 0;
  });
  return tokens.reduce((a, b) => a + b, 0) + rowGap * Math.max(0, tokens.length - 1);
}

function fitCheck(text, n) {
  const L = state.config.layout || FALLBACK_CONFIG.layout;
  if (!state.config.glyphs || Object.keys(state.config.glyphs).length === 0) return { ok: true };
  const preferred = n <= 2 ? 1.22 : n <= 4 ? 1.10 : 1.0;
  const natural = rowWidthAt(text, n, preferred);
  let scale = preferred;
  if (natural > L.rowMaxWidth) scale *= L.rowMaxWidth / natural;
  scale = Math.min(preferred, +scale.toFixed(3));
  if (scale < L.minScale - 1e-6) return { ok: false, error: 'That\'s too wide for the table. Trim a letter or two.' };
  return { ok: true };
}

// Returns { ok, text, letterCount, empty?, error? }
function validate(raw) {
  const s = normalize(raw);
  const cfg = state.config;
  if (!s) return { ok: false, empty: true, error: '', letterCount: 0 };
  const allowed = safeAllowed();
  const bad = [...new Set([...s].filter((ch) => ch !== ' ' && !allowed.includes(ch)))];
  if (bad.length) {
    return { ok: false, error: `No tile for ${bad.slice(0, 3).map((c) => `"${c}"`).join(', ')}. Use ${cfg.hint || FALLBACK_CONFIG.hint}.`, letterCount: letterCountOf(s) };
  }
  const n = [...s].filter((c) => c !== ' ').length;
  if (n === 0) return { ok: false, error: 'Type at least one letter.', letterCount: 0 };
  if (n > cfg.maxLetters) return { ok: false, error: `${n} letters is too many. The table fits ${cfg.maxLetters}.`, letterCount: n };
  if (s.length > cfg.maxTextLength) return { ok: false, error: `Keep it under ${cfg.maxTextLength} characters including spaces.`, letterCount: n };
  const fit = fitCheck(s, n);
  if (!fit.ok) return { ok: false, error: fit.error, letterCount: n };
  return { ok: true, text: s, letterCount: n };
}

function styleMeta(id) {
  return (state.config.styles || FALLBACK_CONFIG.styles).find((s) => s.id === id) || { id, label: id, help: '' };
}
function paletteMeta(id) {
  return (state.config.palettes || FALLBACK_CONFIG.palettes).find((p) => p.id === id) || { id, label: id, help: '' };
}

// ---------------------------------------------------------------------------
// Form UI
// ---------------------------------------------------------------------------
function updateInputUI() {
  const raw = el.input.value;
  const v = validate(raw);
  const rawCount = rawLetterCount(raw);
  el.letterCount.textContent = String(rawCount);
  el.counter.classList.toggle('is-over', rawCount > state.config.maxLetters);
  const showError = !v.ok && !v.empty;
  el.textCard.classList.toggle('is-error', showError);
  el.input.setAttribute('aria-invalid', showError ? 'true' : 'false');
  el.help.classList.toggle('is-error', showError);
  if (showError) {
    el.help.textContent = v.error;
    el.help.setAttribute('role', 'alert');
  } else {
    el.help.removeAttribute('role');
    el.help.textContent = v.empty && raw.length > 0 ? 'Spaces alone won\'t cut it. Type a letter.' : `A–Z, 0–9 and . , ! ? - + & : ' · spaces make gaps`;
    if (v.empty && raw.length > 0) { el.help.classList.add('is-error'); el.textCard.classList.add('is-error'); }
  }
  el.generateBtn.disabled = state.pending || !v.ok;
  el.surpriseBtn.disabled = state.pending;
  return v;
}

function showFieldError(message) {
  el.textCard.classList.add('is-error');
  el.input.setAttribute('aria-invalid', 'true');
  el.help.classList.add('is-error');
  el.help.setAttribute('role', 'alert');
  el.help.textContent = message;
}

function setSegmented(container, key, value) {
  container.querySelectorAll('[data-' + key + ']').forEach((btn) => {
    btn.setAttribute('aria-pressed', btn.dataset[key] === value ? 'true' : 'false');
  });
}

function renderExamples() {
  const examples = (state.config.examples && state.config.examples.length ? state.config.examples : FALLBACK_CONFIG.examples).slice(0, 4);
  el.chips.textContent = '';
  for (const ex of examples) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'chip';
    b.textContent = ex;
    b.addEventListener('click', () => {
      if (state.pending) return;
      el.input.value = ex;
      updateInputUI();
      el.input.focus();
      el.input.setSelectionRange(ex.length, ex.length);
    });
    el.chips.appendChild(b);
  }
}

function setPreviewInert(inert) {
  el.preview.inert = inert;
  if (inert) el.preview.setAttribute('aria-hidden', 'true');
  else el.preview.removeAttribute('aria-hidden');
}

function setPending(pending) {
  state.pending = pending;
  el.input.disabled = pending;
  el.historyStrip.inert = pending;
  el.chips.querySelectorAll('button').forEach((b) => { b.disabled = pending; });
  el.styleControl.querySelectorAll('button').forEach((b) => { b.disabled = pending; });
  el.paletteControl.querySelectorAll('button').forEach((b) => { b.disabled = pending; });
  el.surpriseBtn.disabled = pending;
  el.generateBtn.classList.toggle('is-busy', pending);
  el.stageFrame.setAttribute('aria-busy', pending ? 'true' : 'false');
  if (pending) {
    el.generateBtn.disabled = true;
  } else {
    el.generateBtn.disabled = !validate(el.input.value).ok;
    el.generateLabel.textContent = 'Generate film';
  }
}

// ---------------------------------------------------------------------------
// Stage UI
// ---------------------------------------------------------------------------
function updateBadge(kind, label) {
  el.badge.dataset.kind = kind;
  el.badgeLabel.textContent = label;
}

function plural(n, one, many) { return `${n} ${n === 1 ? one : many}`; }

function chipsForJob(film) {
  if (film.isSample) return ['5 missed picks', '6 aborted placements', 'All-white set'];
  if (film.style === 'steady') return ['Clean pass', 'Steady', 'Rendered in-browser'];
  return [
    plural(film.missed || 0, 'missed pick', 'missed picks'),
    plural(film.aborted || 0, 'aborted placement', 'aborted placements'),
    'Unsteady',
  ];
}

function renderChips(list) {
  el.statChips.textContent = '';
  for (const text of list) {
    const li = document.createElement('li');
    li.textContent = text;
    el.statChips.appendChild(li);
  }
}

function slugOf(text) {
  return String(text).toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '') || 'film';
}
function downloadHrefFor(film) {
  return film.isSample ? 'sample.mp4' : film.videoUrl;
}
function downloadNameFor(film) {
  if (film.isSample) return 'ahsan-foo-sample.mp4';
  return `${slugOf(film.text)}-robot-sort.${film.ext || 'mp4'}`;
}

function showStageMeta(film) {
  el.title.textContent = film.text;
  el.sub.textContent = `${Number(film.duration || 0).toFixed(1)} s · ${film.width || RENDER_W}×${film.height || RENDER_H} · ${RENDER_FPS} fps · silent`;
  el.stageNote.textContent = `${styleMeta(film.style).label} · ${Number(film.duration || 0).toFixed(1)} s`;
  renderChips(chipsForJob(film));
  el.downloadBtn.hidden = false;
  el.downloadBtn.href = downloadHrefFor(film);
  el.downloadBtn.setAttribute('download', downloadNameFor(film));
  const ext = (film.ext || 'mp4').toUpperCase();
  el.downloadLabel.textContent = film.isSample ? 'Download sample' : `Download ${ext}`;
  if (!film.isSample && film.zipUrl) {
    el.zipBtn.hidden = false;
    el.zipBtn.href = film.zipUrl;
    el.zipBtn.download = downloadNameFor(film).replace(/\.(mp4|webm)$/i, '.zip');
  } else {
    el.zipBtn.hidden = true;
    el.zipBtn.removeAttribute('href');
  }
  if (film.isSample) updateBadge('sample', 'Example film');
  else updateBadge('done', 'Your film');
}

function loadFilm(film, { autoplay = true } = {}) {
  state.stageMode = film.isSample ? 'sample' : 'job';
  state.currentFilm = film.isSample ? null : film;
  el.overlay.hidden = true;
  el.overlay.classList.remove('is-error');
  setPreviewInert(false);
  el.preview.poster = film.posterUrl || '';
  el.preview.src = film.videoUrl;
  el.preview.muted = true;
  el.preview.loop = false;
  el.preview.controls = true;
  showStageMeta(film);
  if (autoplay && !state.reducedMotion) {
    const p = el.preview.play();
    if (p && p.catch) p.catch(() => {});
  }
  markHistoryCurrent(film.id);
}

function restoreStageMeta() {
  el.overlay.hidden = true;
  setPreviewInert(false);
  const film = state.currentFilm || SAMPLE;
  state.stageMode = film.isSample ? 'sample' : 'job';
  showStageMeta(film);
  markHistoryCurrent(film.id);
}

function showOverlayLoading(text, pct, message, kicker = 'Rendering') {
  el.overlay.hidden = false;
  el.overlay.classList.remove('is-error');
  setPreviewInert(true);
  el.overlayKicker.textContent = kicker;
  el.overlayTitle.textContent = `Building ${text}`;
  el.overlayError.hidden = true;
  el.overlayErrorText.textContent = '';
  setOverlayProgress(pct, message);
  el.overlayNote.textContent = 'Keep this tab open. Rendering runs in your browser; a full-length film usually takes 10 to 40 seconds.';
  el.downloadBtn.hidden = true;
  el.zipBtn.hidden = true;
}

function setOverlayProgress(pct, message) {
  const p = Math.max(0, Math.min(100, Math.round(pct || 0)));
  el.overlay.style.setProperty('--p', p + '%');
  el.progressBar.setAttribute('aria-valuenow', String(p));
  el.overlayPct.textContent = p + '%';
  if (message) el.overlayStage.textContent = message;
}

function showOverlayFailure(message) {
  el.overlay.hidden = false;
  el.overlay.classList.add('is-error');
  setPreviewInert(true);
  el.overlayKicker.textContent = 'Render failed';
  el.overlayTitle.textContent = 'That take didn\'t render.';
  el.overlayErrorText.textContent = message || 'Something went wrong while rendering. Try again.';
  el.overlayError.hidden = false;
  el.downloadBtn.hidden = true;
  el.zipBtn.hidden = true;
  updateBadge('error', 'Render failed');
  el.stageNote.textContent = 'Nothing was saved';
  el.sub.textContent = 'Render failed · nothing was saved';
}

function announce(message) {
  if (!el.live) return;
  el.live.textContent = '';
  window.setTimeout(() => { el.live.textContent = message; }, 30);
}

// ---------------------------------------------------------------------------
// Session history (in-memory blob URLs)
// ---------------------------------------------------------------------------
function revokeFilmUrls(film) {
  if (!film || film.isSample) return;
  for (const k of ['videoUrl', 'posterUrl', 'zipUrl']) {
    const u = film[k];
    if (typeof u === 'string' && u.startsWith('blob:')) { try { URL.revokeObjectURL(u); } catch (_) {} }
  }
}

function addHistory(film) {
  state.history = [film, ...state.history.filter((f) => f.id !== film.id)];
  while (state.history.length > MAX_HISTORY) {
    const dropped = state.history.pop();
    if (!state.currentFilm || dropped.id !== state.currentFilm.id) window.setTimeout(() => revokeFilmUrls(dropped), 0);
  }
  renderHistory();
}

function renderHistory() {
  if (!state.history.length) {
    el.history.hidden = true;
    el.historyStrip.textContent = '';
    return;
  }
  el.history.hidden = false;
  el.historyStrip.textContent = '';
  for (const film of state.history) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'history-item';
    btn.dataset.filmId = film.id;
    btn.setAttribute('aria-label', `Play ${film.text}, ${film.duration.toFixed(1)} seconds, ${styleMeta(film.style).label}`);
    if (state.currentFilm && state.currentFilm.id === film.id) btn.setAttribute('aria-current', 'true');
    const img = document.createElement('img');
    img.className = 'history-thumb';
    img.loading = 'lazy';
    img.alt = '';
    img.src = film.posterUrl || '';
    const name = document.createElement('span');
    name.className = 'history-name';
    name.textContent = film.text;
    const meta = document.createElement('span');
    meta.className = 'history-meta';
    meta.textContent = `${film.duration.toFixed(1)} s · ${styleMeta(film.style).label}`;
    btn.append(img, name, meta);
    btn.addEventListener('click', () => {
      if (state.pending) return;
      if (state.currentFilm && state.currentFilm.id === film.id) {
        el.preview.play().catch(() => {});
        return;
      }
      loadFilm(film, { autoplay: true });
      if (window.matchMedia('(max-width: 960px)').matches) {
        el.stageCard.scrollIntoView({ behavior: state.reducedMotion ? 'auto' : 'smooth', block: 'start' });
      }
    });
    el.historyStrip.appendChild(btn);
  }
}

function markHistoryCurrent(filmId) {
  el.historyStrip.querySelectorAll('.history-item').forEach((b) => {
    if (b.dataset.filmId === filmId) b.setAttribute('aria-current', 'true');
    else b.removeAttribute('aria-current');
  });
}

// ---------------------------------------------------------------------------
// Generation flow: plan -> in-browser Three.js frames -> WebCodecs MP4
// ---------------------------------------------------------------------------
async function ensureStudio() {
  if (state.studio) return state.studio;
  if (!state.studioPromise) {
    state.studioPromise = createFilmStudio({
      canvas: el.renderCanvas, width: RENDER_W, height: RENDER_H,
      onProgress: (msg) => setOverlayProgress(7, `${msg} (first run only)`),
    }).then((studio) => { state.studio = studio; return studio; })
      .catch((err) => { state.studioPromise = null; throw err; });
  }
  return state.studioPromise;
}

function finishGeneration(film) {
  state.pending = false;
  setPending(false);
  addHistory(film);
  loadFilm(film, { autoplay: true });
  announce(`Film ready: ${film.text}. ${film.duration.toFixed(1)} seconds, silent.`);
}

function failGeneration(message) {
  state.pending = false;
  setPending(false);
  showOverlayFailure(message);
  announce('Render failed. ' + message);
}

function completeGeneration(payload, traj, { videoBlob, posterBlob, zipBlob = null, ext = 'mp4', mime = 'video/mp4' }) {
  const id = 'f_' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6);
  const film = {
    id, isSample: false, text: payload.text, style: payload.style, palette: payload.palette,
    duration: Number(traj.duration) || 0, ext, mime,
    videoUrl: URL.createObjectURL(videoBlob),
    posterUrl: posterBlob ? URL.createObjectURL(posterBlob) : '',
    zipUrl: zipBlob ? URL.createObjectURL(zipBlob) : null,
    missed: traj.stats?.failedAttempts || 0,
    aborted: traj.stats?.abortedPlacements || 0,
    letters: traj.letterDefs?.length || 0,
    createdAt: Date.now(),
  };
  finishGeneration(film);
}

async function renderWithWorker(studio, traj, payload) {
  const N = traj.frameCount, fps = traj.fps || RENDER_FPS, duration = traj.duration;
  const worker = new Worker(new URL('video-worker.js', document.baseURI).href);
  try {
    await new Promise((resolve, reject) => {
      const timer = window.setTimeout(() => reject(Object.assign(new Error('The video encoder did not start in time.'), { code: 'ENCODER_TIMEOUT' })), 12000);
      worker.onmessage = (e) => {
        const m = e.data;
        if (m.type === 'ready') { clearTimeout(timer); resolve(m); }
        else if (m.type === 'error') { clearTimeout(timer); reject(Object.assign(new Error(m.message || 'Encoder error'), { code: m.code })); }
      };
      worker.onerror = () => { clearTimeout(timer); reject(Object.assign(new Error('The video encoder worker failed to load.'), { code: 'ENCODER_WORKER' })); };
      worker.postMessage({ type: 'init', width: RENDER_W, height: RENDER_H, fps, bitrate: RENDER_BITRATE, totalFrames: N });
    });

    let acked = 0, waiter = null, failure = null, doneResolve, doneReject;
    const doneP = new Promise((res, rej) => { doneResolve = res; doneReject = rej; });
    worker.onmessage = (e) => {
      const m = e.data;
      if (m.type === 'ack') {
        acked = Math.max(acked, m.index + 1);
        if (waiter) { const w = waiter; waiter = null; w(); }
      } else if (m.type === 'done') {
        doneResolve(m);
      } else if (m.type === 'error') {
        failure = Object.assign(new Error(m.message || 'Encoder error'), { code: m.code });
        doneReject(failure);
        if (waiter) { const w = waiter; waiter = null; w(); }
      }
    };
    worker.onerror = () => {
      failure = Object.assign(new Error('The video encoder worker crashed.'), { code: 'ENCODER_WORKER' });
      doneReject(failure);
      if (waiter) { const w = waiter; waiter = null; w(); }
    };

    el.stageNote.textContent = `${styleMeta(payload.style).label} · rendering`;
    const frameDurUs = 1e6 / fps;
    setOverlayProgress(12, `Rendering 0 / ${N} frames`);
    el.generateLabel.textContent = 'Rendering 12%';
    await tick(0);
    let lastPaint = performance.now();
    for (let f = 0; f < N; f++) {
      if (failure) throw failure;
      studio.renderFrame(f);
      const vf = new VideoFrame(el.renderCanvas, {
        timestamp: Math.round(f * frameDurUs), duration: Math.round(frameDurUs),
      });
      worker.postMessage({ type: 'frame', frame: vf, index: f, keyFrame: f % (fps * 2) === 0 }, [vf]);
      while (f - acked >= 4 && !failure) {
        await new Promise((res) => { waiter = res; });
      }
      const now = performance.now();
      if (f === N - 1 || now - lastPaint > 90) {
        const pct = 12 + 76 * ((f + 1) / N);
        setOverlayProgress(pct, `Rendering ${f + 1} / ${N} frames`);
        el.generateLabel.textContent = `Rendering ${Math.round(pct)}%`;
        lastPaint = now;
        await tick(0);
      }
    }
    if (failure) throw failure;
    setOverlayProgress(90, 'Finishing the H.264 stream');
    el.generateLabel.textContent = 'Encoding…';
    await tick(0);

    const posterBlob = await studio.capturePoster(0.9);
    const posterBuf = posterBlob ? await posterBlob.arrayBuffer() : null;
    const info = [
      payload.text, `${payload.style} / ${payload.palette}`,
      `${duration.toFixed(1)} s, ${N} frames, ${RENDER_W}x${RENDER_H}, ${RENDER_FPS} fps, silent`,
      'Generated in the browser by AHSAN.FOO Robot Sort Studio.', '',
    ].join('\n');
    worker.postMessage({ type: 'finish', duration, poster: posterBuf, info }, posterBuf ? [posterBuf] : []);
    const res = await doneP;
    setOverlayProgress(98, 'Packing MP4');
    await tick(0);
    const videoBlob = new Blob([res.video], { type: 'video/mp4' });
    const zipBlob = new Blob([res.zip], { type: 'application/zip' });
    completeGeneration(payload, traj, { videoBlob, posterBlob, zipBlob, ext: 'mp4', mime: 'video/mp4' });
  } finally {
    try { worker.terminate(); } catch (_) {}
  }
}

// Compatibility path for browsers/contexts without WebCodecs H.264 (for
// example an insecure http:// origin). Records the real-time canvas to MP4 or
// WebM via MediaRecorder. Slower, but needs no encoder API.
async function renderWithRecorder(studio, traj, payload) {
  const N = traj.frameCount, fps = traj.fps || RENDER_FPS;
  if (typeof MediaRecorder === 'undefined' || typeof el.renderCanvas.captureStream !== 'function') {
    throw new Error('This browser cannot encode video. Use a recent Chrome, Edge, Firefox or Safari over HTTPS.');
  }
  const mimes = ['video/mp4;codecs=avc1.42E01E', 'video/mp4', 'video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'];
  const mime = mimes.find((m) => { try { return MediaRecorder.isTypeSupported(m); } catch (_) { return false; } });
  if (!mime) throw new Error('This browser has no supported video recording format.');
  const ext = mime.includes('mp4') ? 'mp4' : 'webm';
  el.stageNote.textContent = `${styleMeta(payload.style).label} · recording`;
  setOverlayProgress(12, 'Recording in real time (compatibility mode)');
  el.generateLabel.textContent = 'Recording…';
  await tick(0);
  const stream = el.renderCanvas.captureStream(0);
  const track = stream.getVideoTracks()[0];
  const chunks = [];
  let recorder;
  try {
    recorder = new MediaRecorder(stream, { mimeType: mime, videoBitsPerSecond: RENDER_BITRATE });
  } catch (_) {
    recorder = new MediaRecorder(stream);
  }
  recorder.ondataavailable = (e) => { if (e.data && e.data.size) chunks.push(e.data); };
  const stopped = new Promise((resolve, reject) => {
    recorder.onstop = resolve;
    recorder.onerror = (e) => reject((e && e.error) || new Error('The browser recorder failed.'));
  });
  studio.renderFrame(0);
  recorder.start();
  const start = performance.now();
  let lastPaint = 0;
  for (let f = 0; f < N; f++) {
    const due = start + (f * 1000) / fps;
    const wait = due - performance.now();
    if (wait > 1) await new Promise((r) => window.setTimeout(r, wait));
    studio.renderFrame(f);
    if (track && track.requestFrame) track.requestFrame();
    const now = performance.now();
    if (now - lastPaint > 120 || f === N - 1) {
      const pct = 12 + 76 * ((f + 1) / N);
      setOverlayProgress(pct, `Recording ${f + 1} / ${N} frames (real time)`);
      el.generateLabel.textContent = `Recording ${Math.round(pct)}%`;
      lastPaint = now;
    }
  }
  await new Promise((r) => window.setTimeout(r, Math.max(80, 1000 / fps)));
  await tick(0);
  recorder.stop();
  await stopped;
  if (!chunks.length) throw new Error('The browser recorder returned no video data.');
  const videoBlob = new Blob(chunks, { type: mime.split(';')[0] });
  const posterBlob = await studio.capturePoster(0.9);
  completeGeneration(payload, traj, { videoBlob, posterBlob, zipBlob: null, ext, mime: mime.split(';')[0] });
}

async function startGeneration(payload) {
  if (state.pending) return;
  state.pending = true;
  state.lastPayload = payload;
  setPending(true);
  el.generateLabel.textContent = 'Planning…';
  updateBadge('rendering', 'Rendering');
  el.stageNote.textContent = `${styleMeta(payload.style).label} · planning`;
  el.title.textContent = payload.text;
  el.sub.textContent = 'Rendering in your browser';
  renderChips([]);
  showOverlayLoading(payload.text, 3, TIMELINE_LABEL.planning);
  announce(`Rendering ${payload.text}. This runs in your browser and can take up to a minute.`);
  if (window.matchMedia('(max-width: 960px)').matches) {
    el.stageCard.scrollIntoView({ behavior: state.reducedMotion ? 'auto' : 'smooth', block: 'start' });
  }
  await tick(30);

  // 1. Plan the IK trajectory on the main thread (fast; bundled FR3 solver).
  let plan;
  try {
    plan = generateFilm({ text: payload.text, style: payload.style, palette: payload.palette, seed: 1 });
  } catch (err) {
    failGeneration(`Planner error: ${(err && err.message) || err}`);
    return;
  }
  if (!plan || !plan.ok) {
    const msg = (plan && plan.error) || 'Could not plan that text.';
    if (plan && (plan.code === 'BAD_TEXT' || plan.code === 'TOO_WIDE')) {
      state.pending = false;
      setPending(false);
      restoreStageMeta();
      showFieldError(msg);
      el.input.focus();
      announce(msg);
      return;
    }
    failGeneration(msg);
    return;
  }
  const traj = plan.trajectory;

  // 2. Load the studio once, then swap in this film's letters and camera.
  let studio;
  try {
    if (!state.studio) {
      setOverlayProgress(5, 'Loading the studio (robot meshes, first run only)');
      el.generateLabel.textContent = 'Loading studio…';
      await tick(20);
    }
    studio = await ensureStudio();
    el.generateLabel.textContent = 'Setting up letters…';
    setOverlayProgress(10, 'Setting up your letters');
    await tick(0);
    await studio.loadTrajectory(traj);
  } catch (err) {
    console.error(err);
    failGeneration(`Could not start the in-browser renderer: ${(err && err.message) || err}`);
    return;
  }

  // 3. Render frames + encode, modern WebCodecs path first.
  try {
    const canModern = window.isSecureContext && typeof VideoEncoder !== 'undefined' && typeof VideoFrame !== 'undefined' && typeof Worker !== 'undefined';
    if (canModern) {
      try {
        await renderWithWorker(studio, traj, payload);
        return;
      } catch (err) {
        if (!err || err.code !== 'UNSUPPORTED') throw err;
        console.warn('WebCodecs H.264 unavailable, using real-time recorder fallback:', err.message);
        await tick(0);
      }
    }
    await renderWithRecorder(studio, traj, payload);
  } catch (err) {
    console.error(err);
    failGeneration((err && err.message) || String(err));
  }
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------
el.input.addEventListener('input', updateInputUI);
el.input.addEventListener('blur', () => {
  const v = validate(el.input.value);
  if (v.ok) el.input.value = v.text;
  else if (v.empty) el.input.value = '';
  updateInputUI();
});

el.form.addEventListener('submit', (e) => {
  e.preventDefault();
  if (state.pending) return;
  const v = updateInputUI();
  if (!v.ok) {
    if (!v.empty) el.input.focus();
    return;
  }
  el.input.value = v.text;
  state.lastPayload = { text: v.text, style: state.style, palette: state.palette };
  startGeneration(state.lastPayload);
});

el.styleControl.addEventListener('click', (e) => {
  const btn = e.target.closest('[data-style]');
  if (!btn || state.pending) return;
  state.style = btn.dataset.style;
  setSegmented(el.styleControl, 'style', state.style);
  el.styleHelp.textContent = styleMeta(state.style).help;
});
el.paletteControl.addEventListener('click', (e) => {
  const btn = e.target.closest('[data-palette]');
  if (!btn || state.pending) return;
  state.palette = btn.dataset.palette;
  setSegmented(el.paletteControl, 'palette', state.palette);
  el.paletteHelp.textContent = paletteMeta(state.palette).help;
});

el.surpriseBtn.addEventListener('click', () => {
  if (state.pending) return;
  const list = (state.config.examples || FALLBACK_CONFIG.examples).filter((ex) => normalize(ex) !== (state.lastPayload?.text || ''));
  const pick = list.length ? list[Math.floor(Math.random() * list.length)] : 'HELLO WORLD';
  el.input.value = pick;
  updateInputUI();
  el.input.focus();
  el.input.setSelectionRange(pick.length, pick.length);
});

el.retryBtn.addEventListener('click', () => {
  if (state.pending) return;
  if (state.lastPayload) startGeneration(state.lastPayload);
  else { el.overlay.hidden = true; el.input.focus(); }
});

el.preview.addEventListener('error', () => {
  if (state.pending || state.stageMode !== 'job' || !state.currentFilm) return;
  if (!el.preview.currentSrc && !el.preview.getAttribute('src')) return;
  showOverlayFailure('This browser could not play that film file. Generate it again or use the download button.');
});

document.addEventListener('keydown', (e) => {
  if (e.key !== '/' || e.metaKey || e.ctrlKey || e.altKey) return;
  const t = e.target;
  const tag = (t && t.tagName ? t.tagName : '').toLowerCase();
  if (tag === 'input' || tag === 'textarea' || tag === 'select' || (t && t.isContentEditable)) return;
  e.preventDefault();
  el.input.focus();
});

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------
function init() {
  state.config = FALLBACK_CONFIG;
  renderExamples();
  setSegmented(el.styleControl, 'style', state.style);
  setSegmented(el.paletteControl, 'palette', state.palette);
  el.styleHelp.textContent = styleMeta(state.style).help;
  el.paletteHelp.textContent = paletteMeta(state.palette).help;
  updateInputUI();

  state.currentFilm = null;
  state.stageMode = 'sample';
  el.preview.poster = SAMPLE.posterUrl;
  el.preview.src = SAMPLE.videoUrl;
  el.preview.muted = true;
  el.preview.loop = false;
  el.preview.controls = true;
  showStageMeta(SAMPLE);
  if (!state.reducedMotion) {
    const p = el.preview.play();
    if (p && p.catch) p.catch(() => {});
  }
  renderHistory();
}

init();
