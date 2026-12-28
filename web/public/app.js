// AHSAN.FOO Robot Sort Studio — client.
// One job: type text, watch it render, play and download the silent film.

const $ = (id) => document.getElementById(id);
const STORAGE_KEY = 'ahs_robot_sort_films_v1';
const MAX_HISTORY = 6;

const FALLBACK_CONFIG = {
  maxLetters: 10,
  maxTextLength: 20,
  allowed: "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,!?-+&:'",
  hint: "A-Z, 0-9 and . , ! ? - + & : '",
  examples: ['AHSAN.FOO', 'HELLO WORLD', 'NICE!', 'ROBOT?', 'LEVEL UP!'],
  styles: [
    { id: 'unsteady', label: 'Unsteady', help: 'Misses a pick, hesitates, aborts a placement, tries again.' },
    { id: 'steady', label: 'Steady', help: 'One clean pass. No missed picks, no aborts.' },
  ],
  palettes: [
    { id: 'split', label: 'Split', help: 'Blue up to the dot, gold after. No dot? Left arm blue, right arm gold.' },
    { id: 'blue', label: 'Blue', help: 'Every tile in cobalt.' },
    { id: 'gold', label: 'Gold', help: 'Every tile in warm gold.' },
  ],
  layout: { capHeight: 0.18, bevel: 0.002, capUnits: 0.979, gap: 0.036, spaceWidth: 0.024, rowMaxWidth: 1.78, minScale: 0.7 },
  glyphs: {},
};

const SAMPLE = {
  id: 'sample', isSample: true, text: 'AHSAN.FOO', style: 'unsteady', palette: 'split', duration: 18.5,
  videoUrl: 'sample.mp4', posterUrl: 'sample-poster.jpg',
  missed: 5, aborted: 6, letters: 9,
};

// GitHub Pages (and any other static host) has no Node renderer behind /api.
// Detect it so the form explains itself instead of failing with a bare 404.
const STATIC_PREVIEW = location.hostname.endsWith('.github.io');
const STATIC_MESSAGE = "This is a static preview — there's no renderer on GitHub Pages. Run `npm start` locally to generate films.";

const TIMELINE_LABEL = {
  queued: 'Waiting for the renderer',
  planning: 'Solving Jacobian IK for every frame',
  rendering: 'Rendering frames',
  encoding: 'Encoding silent MP4',
};

const state = {
  config: FALLBACK_CONFIG,
  style: 'unsteady',
  palette: 'split',
  pending: false,
  jobId: null,
  pollTimer: null,
  pollErrors: 0,
  lastPayload: null,
  currentFilm: null,   // last completed job (or null for the sample)
  history: [],
  stageMode: 'sample', // 'sample' | 'job'
  reducedMotion: window.matchMedia('(prefers-reduced-motion: reduce)').matches,
};

const el = {
  form: $('generator'), input: $('text-input'), textCard: $('text-card'), help: $('text-help'),
  letterCount: $('letter-count'), counter: document.querySelector('.counter'),
  chips: $('example-chips'),
  styleControl: $('style-control'), paletteControl: $('palette-control'),
  styleHelp: $('style-help'), paletteHelp: $('palette-help'),
  generateBtn: $('generate-btn'), generateLabel: $('generate-label'), surpriseBtn: $('surprise-btn'),
  stageCard: document.querySelector('.stage-card'), stageFrame: $('stage-frame'), preview: $('preview'), overlay: $('frame-overlay'),
  overlayKicker: $('overlay-kicker'), overlayTitle: $('overlay-title'),
  progressBar: $('progress-bar'), progressFill: $('progress-fill'),
  overlayStage: $('overlay-stage'), overlayPct: $('overlay-pct'), overlayNote: $('overlay-note'),
  overlayError: $('overlay-error'), overlayErrorText: $('overlay-error-text'), retryBtn: $('retry-btn'),
  badge: $('stage-badge'), badgeLabel: $('badge-label'), stageNote: $('stage-note'),
  title: $('stage-title'), sub: $('stage-sub'), statChips: $('stat-chips'),
  downloadBtn: $('download-btn'), downloadLabel: $('download-label'),
  history: $('history'), historyStrip: $('history-strip'),
  live: $('live-region'),
};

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
  if (scale < L.minScale - 1e-6) {
    return { ok: false, error: `That's too wide for the table. Trim a letter or two.` };
  }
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
    const base = `A–Z, 0–9 and . , ! ? - + & : ' · spaces make gaps`;
    el.help.textContent = v.empty && raw.length > 0 ? 'Spaces alone won\'t cut it. Type a letter.' : base;
    if (v.empty && raw.length > 0) el.help.classList.add('is-error');
    if (v.empty && raw.length > 0) el.textCard.classList.add('is-error');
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

function setSegmented(container, key, value, helpEl, helpId) {
  container.querySelectorAll('[data-' + key + ']').forEach((btn) => {
    btn.setAttribute('aria-pressed', btn.dataset[key] === value ? 'true' : 'false');
  });
  const meta = key === 'style' ? styleMeta(value) : paletteMeta(value);
  helpEl.textContent = meta.help;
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
  if (film.style === 'steady') return ['Clean pass', 'Steady', 'All-white set'];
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

function downloadHrefFor(film) {
  if (film.isSample) return 'sample.mp4';
  const slug = film.text.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '') || 'film';
  return `/jobs/${encodeURIComponent(film.id)}/video.mp4?download=1&name=${encodeURIComponent(slug + '-robot-sort.mp4')}`;
}
function downloadNameFor(film) {
  if (film.isSample) return 'ahsan-foo-sample.mp4';
  const slug = film.text.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '') || 'film';
  return `${slug}-robot-sort.mp4`;
}

function showStageMeta(film) {
  el.title.textContent = film.text;
  el.sub.textContent = `${film.duration.toFixed(1)} s · 1920×1080 · 30 fps · silent`;
  el.stageNote.textContent = `${styleMeta(film.style).label} · ${film.duration.toFixed(1)} s`;
  renderChips(chipsForJob(film));
  el.downloadBtn.hidden = false;
  el.downloadBtn.href = downloadHrefFor(film);
  el.downloadBtn.setAttribute('download', downloadNameFor(film));
  el.downloadLabel.textContent = film.isSample ? 'Download sample' : 'Download MP4';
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
  el.preview.src = film.videoUrl + (film.isSample ? '' : `?v=${Date.now()}`);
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
  // Put the stage back to whatever film was showing before a failed start.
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
  el.overlayNote.textContent = 'Keep this tab open. A full-length film usually takes 30 to 60 seconds.';
  el.downloadBtn.hidden = true;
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
  el.overlayTitle.textContent = "That take didn't render.";
  el.overlayErrorText.textContent = message || 'Something went wrong while rendering. Try again.';
  el.overlayError.hidden = false;
  el.downloadBtn.hidden = true;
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
// History (localStorage)
// ---------------------------------------------------------------------------
function loadHistory() {
  try {
    const raw = JSON.parse(localStorage.getItem(STORAGE_KEY) || '[]');
    if (!Array.isArray(raw)) return [];
    return raw.filter((x) => x && typeof x.id === 'string' && typeof x.text === 'string').slice(0, MAX_HISTORY);
  } catch (_) { return []; }
}
function saveHistory() {
  try { localStorage.setItem(STORAGE_KEY, JSON.stringify(state.history.slice(0, MAX_HISTORY))); } catch (_) {}
}
function filmFromJob(job) {
  return {
    id: job.id, text: job.text, style: job.style || 'unsteady', palette: job.palette || 'split',
    duration: Number(job.duration) || 0, videoUrl: job.videoUrl, posterUrl: job.posterUrl || '',
    missed: job.stats?.failedAttempts ?? job.missed ?? 0,
    aborted: job.stats?.abortedPlacements ?? job.aborted ?? 0,
    letters: job.stats?.letters ?? [...String(job.text)].filter((c) => c !== ' ').length,
    createdAt: job.createdAt || job.finishedAt || Date.now(),
  };
}
function addHistory(job) {
  const film = filmFromJob(job);
  state.history = [film, ...state.history.filter((f) => f.id !== film.id)].slice(0, MAX_HISTORY);
  saveHistory();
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
// Generation flow
// ---------------------------------------------------------------------------
async function startGeneration(payload) {
  if (state.pending) return;
  clearTimeout(state.pollTimer);
  state.pending = true;
  state.lastPayload = payload;
  state.jobId = null;
  state.pollErrors = 0;
  setPending(true);
  el.generateLabel.textContent = 'Starting…';
  updateBadge('rendering', 'Rendering');
  el.stageNote.textContent = `${styleMeta(payload.style).label} · queued`;
  el.title.textContent = payload.text;
  el.sub.textContent = 'Solving the robot path';
  renderChips([]);
  showOverlayLoading(payload.text, 2, 'Warming up the studio');
  announce(`Rendering ${payload.text}. This can take up to a minute.`);

  if (STATIC_PREVIEW) {
    failGeneration(STATIC_MESSAGE);
    return;
  }

  if (window.matchMedia('(max-width: 960px)').matches) {
    el.stageCard.scrollIntoView({ behavior: state.reducedMotion ? 'auto' : 'smooth', block: 'start' });
  }

  let res;
  try {
    res = await fetch('/api/generate', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
  } catch (_) {
    failGeneration('Could not reach the studio server. Check that it is still running, then try again.');
    return;
  }

  let data = null;
  try { data = await res.json(); } catch (_) {}

  if (res.status === 400 && data && data.error) {
    // Input-level rejection: stay on the form, keep the previous film on stage.
    state.pending = false;
    state.jobId = null;
    setPending(false);
    restoreStageMeta();
    showFieldError(data.error);
    el.input.focus();
    announce(data.error);
    return;
  }
  if (!res.ok || !data || !data.job) {
    failGeneration((data && data.error) || `The studio server answered with ${res.status}. Try again in a moment.`);
    return;
  }

  state.jobId = data.job.id;
  applyJobUpdate(data.job);
  schedulePoll(600);
}

function applyJobUpdate(job) {
  if (job.status === 'queued') {
    setOverlayProgress(Math.max(1, job.progress || 1), job.message || TIMELINE_LABEL.queued);
    el.generateLabel.textContent = job.message && /ahead/i.test(job.message) ? 'Queued…' : 'Starting…';
    el.stageNote.textContent = `${styleMeta(job.style || state.lastPayload?.style).label} · queued`;
  } else if (job.status === 'planning') {
    setOverlayProgress(Math.max(8, job.progress || 8), TIMELINE_LABEL.planning);
    el.generateLabel.textContent = 'Planning…';
  } else if (job.status === 'rendering') {
    setOverlayProgress(job.progress || 10, job.message || TIMELINE_LABEL.rendering);
    el.generateLabel.textContent = `Rendering ${job.progress || 0}%`;
    el.stageNote.textContent = `${styleMeta(job.style || state.lastPayload?.style).label} · rendering`;
  } else if (job.status === 'encoding') {
    setOverlayProgress(Math.max(93, job.progress || 93), TIMELINE_LABEL.encoding);
    el.generateLabel.textContent = 'Encoding…';
    el.stageNote.textContent = `${styleMeta(job.style || state.lastPayload?.style).label} · encoding`;
  }
}

function schedulePoll(delay) {
  clearTimeout(state.pollTimer);
  state.pollTimer = window.setTimeout(pollJob, delay);
}

async function pollJob() {
  const id = state.jobId;
  if (!id) return;
  let res, data;
  try {
    res = await fetch(`/api/jobs/${encodeURIComponent(id)}`, { cache: 'no-store' });
    if (res.status === 404) {
      failGeneration('That render disappeared from the server. Try generating it again.');
      return;
    }
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    data = await res.json();
  } catch (_) {
    state.pollErrors += 1;
    if (state.pollErrors >= 6) {
      failGeneration('Lost contact with the studio server. Check that it is still running, then try again.');
      return;
    }
    schedulePoll(1300);
    return;
  }
  if (state.jobId !== id) return;
  state.pollErrors = 0;
  const job = data.job;
  if (!job) { failGeneration('The server sent an empty job update. Try again.'); return; }
  if (job.status === 'done') {
    finishGeneration(job);
  } else if (job.status === 'error') {
    failGeneration(job.error || 'The render failed before it finished.');
  } else {
    applyJobUpdate(job);
    schedulePoll(650);
  }
}

function finishGeneration(job) {
  clearTimeout(state.pollTimer);
  const film = filmFromJob(job);
  state.pending = false;
  state.jobId = null;
  setPending(false);
  addHistory(job);
  loadFilm(film, { autoplay: true });
  announce(`Film ready: ${film.text}. ${film.duration.toFixed(1)} seconds, silent.`);
}

function failGeneration(message) {
  clearTimeout(state.pollTimer);
  state.pending = false;
  state.jobId = null;
  state.pollErrors = 0;
  setPending(false);
  showOverlayFailure(message);
  announce('Render failed. ' + message);
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------
el.input.addEventListener('input', updateInputUI);
el.input.addEventListener('blur', () => {
  // Normalize casing/spaces once the user leaves the field.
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
  setSegmented(el.styleControl, 'style', state.style, el.styleHelp);
});
el.paletteControl.addEventListener('click', (e) => {
  const btn = e.target.closest('[data-palette]');
  if (!btn || state.pending) return;
  state.palette = btn.dataset.palette;
  setSegmented(el.paletteControl, 'palette', state.palette, el.paletteHelp);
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
  // Only surface playback errors for generated/history films, not the initial empty state.
  if (state.pending || state.stageMode !== 'job' || !state.currentFilm) return;
  if (!el.preview.currentSrc && !el.preview.getAttribute('src')) return;
  showOverlayFailure('This browser could not play that film file. The job may still be finishing, or the file was removed.');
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
async function init() {
  // History first so it is available in render functions.
  state.history = loadHistory();
  renderHistory();

  // Config (glyph widths for the live fit check, examples, helper copy).
  try {
    const res = await fetch('/api/config', { cache: 'no-store' });
    if (res.ok) {
      const cfg = await res.json();
      state.config = { ...FALLBACK_CONFIG, ...cfg, layout: { ...FALLBACK_CONFIG.layout, ...(cfg.layout || {}) }, glyphs: cfg.glyphs || {} };
    }
  } catch (_) { /* keep fallback config; server errors surface on submit */ }

  if (STATIC_PREVIEW) {
    const fine = document.querySelector('.fineprint');
    if (fine) fine.textContent = 'Static preview. Run `npm start` locally to generate films — GitHub Pages has no renderer.';
  }

  renderExamples();
  setSegmented(el.styleControl, 'style', state.style, el.styleHelp);
  setSegmented(el.paletteControl, 'palette', state.palette, el.paletteHelp);
  if (el.help) el.help.textContent = `A–Z, 0–9 and . , ! ? - + & : ' · spaces make gaps`;
  updateInputUI();

  // Sample film in the stage.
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
}

init();
