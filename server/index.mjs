#!/usr/bin/env node
// AHSAN.FOO Robot Sort Studio server.
// Serves the static site, accepts text-to-film jobs, plans each trajectory with
// the FR3 Jacobian IK generator, renders frames in headless Chromium and encodes
// a silent 1080p MP4. One render runs at a time; the rest wait in a small queue.
//
// Run: node server/index.mjs        (PORT=4173 by default)

import http from 'node:http';
import fs from 'node:fs';
import fsp from 'node:fs/promises';
import path from 'node:path';
import crypto from 'node:crypto';
import os from 'node:os';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';

import { generateTrajectory, normalizeText } from '../src/generator/plan.js';
import {
  MAX_LETTERS, MAX_TEXT_LENGTH, ALLOWED_CHARS, EXAMPLES, GLYPH_DATA, glyphAdvice,
  DEFAULT_MAX_ROW_WIDTH, MIN_SCALE,
} from '../src/generator/glyphs.js';
import { LETTER } from '../src/config.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const SITE_DIR = path.join(ROOT, 'web', 'public');
const JOBS_DIR = path.join(ROOT, 'jobs');
const PORT = Number(process.env.PORT || 4173);
const HOST = process.env.HOST || '0.0.0.0';

const MAX_QUEUE = 8;          // waiting + running jobs
const MAX_STORED_JOBS = 30;   // oldest finished jobs are pruned beyond this
const RENDER_WORKERS = 2;
const RENDER_TIMEOUT_MS = 5 * 60 * 1000;
const ENCODE_TIMEOUT_MS = 2 * 60 * 1000;
const JOB_ID_RE = /^j_[a-z0-9]{6,24}$/;

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.png': 'image/png',
  '.mp4': 'video/mp4',
  '.ttf': 'font/ttf',
  '.woff2': 'font/woff2',
  '.ico': 'image/x-icon',
};

fs.mkdirSync(JOBS_DIR, { recursive: true });

// ---------------------------------------------------------------------------
// Job store
// ---------------------------------------------------------------------------
const jobs = new Map(); // id -> job object (active or recently finished)
const queue = [];
let running = false;
let currentJob = null;

function jobMeta(job) {
  return {
    id: job.id, text: job.text, style: job.style, palette: job.palette, seed: job.seed,
    status: job.status, progress: job.progress, message: job.message, error: job.error || null,
    createdAt: job.createdAt, startedAt: job.startedAt || null, finishedAt: job.finishedAt || null,
    duration: job.duration || null, frameCount: job.frameCount || null,
    videoUrl: job.videoUrl || null, posterUrl: job.posterUrl || null,
    stats: job.stats || null,
  };
}

function persist(job) {
  try {
    const dir = path.join(JOBS_DIR, job.id);
    fs.mkdirSync(dir, { recursive: true });
    const tmp = path.join(dir, 'job.json.tmp');
    fs.writeFileSync(tmp, JSON.stringify(jobMeta(job), null, 2));
    fs.renameSync(tmp, path.join(dir, 'job.json'));
  } catch (err) {
    console.error(`[site] persist ${job.id} failed:`, err.message);
  }
}

function publicJob(job) {
  return jobMeta(job);
}

function readJobFromDisk(id) {
  if (!JOB_ID_RE.test(id)) return null;
  try {
    const meta = JSON.parse(fs.readFileSync(path.join(JOBS_DIR, id, 'job.json'), 'utf8'));
    return meta;
  } catch (_) { return null; }
}

function getJob(id) {
  if (jobs.has(id)) return jobs.get(id);
  const meta = readJobFromDisk(id);
  if (!meta) return null;
  // Rehydrate finished jobs into memory only if their video still exists.
  if (meta.status === 'done' && fs.existsSync(path.join(JOBS_DIR, id, 'video.mp4'))) {
    jobs.set(id, meta);
  }
  return meta;
}

function updateJob(job, patch) {
  Object.assign(job, patch);
  persist(job);
}

function failJob(job, message) {
  // Remove partial outputs so a failed job can never be mistaken for a film.
  for (const rel of ['video.mp4', 'poster.jpg', 'frames']) {
    try { fs.rmSync(path.join(JOBS_DIR, job.id, rel), { recursive: true, force: true }); } catch (_) {}
  }
  updateJob(job, {
    status: 'error', progress: 100, message: 'Render failed',
    error: String(message || 'Unknown error').slice(0, 500), finishedAt: Date.now(),
    videoUrl: null, posterUrl: null,
  });
  console.error(`[site] job ${job.id} failed: ${message}`);
}

function pruneJobs() {
  try {
    const names = fs.readdirSync(JOBS_DIR).filter((n) => JOB_ID_RE.test(n));
    const metas = [];
    for (const id of names) {
      if (jobs.get(id)?.status === 'done' || currentJob?.id === id || queue.some((j) => j.id === id)) continue;
      try {
        const m = JSON.parse(fs.readFileSync(path.join(JOBS_DIR, id, 'job.json'), 'utf8'));
        metas.push({ id, finishedAt: m.finishedAt || m.createdAt || 0 });
      } catch (_) { /* ignore broken dirs */ }
    }
    metas.sort((a, b) => b.finishedAt - a.finishedAt);
    // Count in-memory finished jobs and disk-only jobs together.
    const memDone = [...jobs.values()].filter((j) => j.status === 'done');
    const all = [
      ...memDone.map((j) => ({ id: j.id, finishedAt: j.finishedAt || j.createdAt || 0, mem: true })),
      ...metas.map((m) => ({ ...m, mem: false })),
    ].sort((a, b) => b.finishedAt - a.finishedAt);
    all.slice(MAX_STORED_JOBS).forEach((m) => {
      if (currentJob?.id === m.id || queue.some((j) => j.id === m.id)) return;
      if (m.mem) jobs.delete(m.id);
      fs.rmSync(path.join(JOBS_DIR, m.id), { recursive: true, force: true });
    });
  } catch (err) {
    console.warn('[site] prune warn:', err.message);
  }
}

// Remove any half-rendered frames left by a crash; keep job.json/video.
function cleanupFramesOnBoot() {
  try {
    for (const name of fs.readdirSync(JOBS_DIR)) {
      if (!JOB_ID_RE.test(name)) continue;
      const dir = path.join(JOBS_DIR, name);
      const fr = path.join(dir, 'frames');
      if (fs.existsSync(fr)) fs.rmSync(fr, { recursive: true, force: true });
      // A job that was mid-flight when the process died can never finish; close it out.
      const metaPath = path.join(dir, 'job.json');
      try {
        const meta = JSON.parse(fs.readFileSync(metaPath, 'utf8'));
        if (meta.status !== 'done' && meta.status !== 'error') {
          meta.status = 'error';
          meta.progress = 100;
          meta.message = 'Render failed';
          meta.error = 'The studio restarted before this film finished. Generate it again.';
          meta.finishedAt = Date.now();
          meta.videoUrl = null; meta.posterUrl = null;
          fs.writeFileSync(metaPath, JSON.stringify(meta, null, 2));
        }
      } catch (_) {}
    }
  } catch (_) {}
}

// ---------------------------------------------------------------------------
// Child process helpers
// ---------------------------------------------------------------------------
function runProcess(cmd, args, { cwd = ROOT, timeoutMs = 120000, onStdoutLine = null, onStderrLine = null } = {}) {
  return new Promise((resolve, reject) => {
    const child = spawn(cmd, args, { cwd, stdio: ['ignore', 'pipe', 'pipe'], env: process.env });
    let stdout = '', stderr = '', outBuf = '', errBuf = '', timedOut = false;
    const timer = setTimeout(() => {
      timedOut = true;
      try { child.kill('SIGKILL'); } catch (_) {}
    }, timeoutMs);
    const feed = (chunk, which) => {
      const text = chunk.toString();
      if (which === 'out') stdout += text; else stderr += text;
      let buf = which === 'out' ? outBuf + text : errBuf + text;
      let idx;
      while ((idx = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, idx).replace(/\r$/, '');
        buf = buf.slice(idx + 1);
        if (which === 'out') onStdoutLine?.(line); else onStderrLine?.(line);
      }
      if (which === 'out') outBuf = buf; else errBuf = buf;
      // keep memory small on chatty children
      if (stdout.length > 200000) stdout = stdout.slice(-100000);
      if (stderr.length > 200000) stderr = stderr.slice(-100000);
    };
    child.stdout.on('data', (c) => feed(c, 'out'));
    child.stderr.on('data', (c) => feed(c, 'err'));
    child.on('error', (err) => { clearTimeout(timer); reject(err); });
    child.on('close', (code, signal) => {
      clearTimeout(timer);
      if (outBuf) { const l = outBuf.trim(); if (l && onStdoutLine) onStdoutLine(l); }
      if (errBuf) { const l = errBuf.trim(); if (l && onStderrLine) onStderrLine(l); }
      if (timedOut) return reject(new Error(`${cmd} timed out after ${Math.round(timeoutMs / 1000)} s`));
      if (code === 0) return resolve({ stdout, stderr });
      const tail = (stderr || stdout).trim().split('\n').slice(-4).join(' | ');
      reject(new Error(`${path.basename(cmd)} exited with code ${code}${signal ? ` (${signal})` : ''}${tail ? `: ${tail}` : ''}`));
    });
  });
}

// ---------------------------------------------------------------------------
// Job pipeline
// ---------------------------------------------------------------------------
async function runJob(job) {
  const jobDir = path.join(JOBS_DIR, job.id);
  fs.mkdirSync(jobDir, { recursive: true });
  const relDir = path.posix.join('jobs', job.id);
  job.startedAt = Date.now();

  updateJob(job, { status: 'planning', progress: 3, message: 'Solving Jacobian IK for every frame' });
  const plan = generateTrajectory({ text: job.text, style: job.style, palette: job.palette, seed: job.seed });
  if (!plan.ok) {
    failJob(job, plan.error || 'Could not plan that text.');
    return;
  }
  const traj = plan.trajectory;
  fs.writeFileSync(path.join(jobDir, 'trajectory.json'), JSON.stringify(traj));
  const total = traj.frameCount;
  const stats = {
    letters: traj.letterDefs.length,
    scale: traj.scale,
    failedAttempts: traj.stats.failedAttempts,
    abortedPlacements: traj.stats.abortedPlacements,
    attempts: traj.stats.attempts,
    aborts: traj.stats.aborts,
    finishTimes: traj.stats.finishTimes,
    validation: traj.stats.validation,
    planAttempts: traj.stats.attemptsLog?.length || 0,
  };
  updateJob(job, {
    status: 'rendering', progress: 8, message: `Rendering 0 / ${total} frames`,
    frameCount: total, duration: traj.duration, stats,
  });
  console.log(`[site] ${job.id} render start: "${job.text}" ${job.style}/${job.palette} ${total}f (${traj.duration}s), scale ${traj.scale}`);

  const renderArgs = [
    'src/render.mjs', '--all',
    `--out=${relDir}/frames`, '--prefix=f', '--w=1920', '--h=1080', '--quality=96',
    `--workers=${RENDER_WORKERS}`,
    `--traj=${relDir}/trajectory.json`, '--query=look=minimal',
  ];
  let lastPersist = 0;
  await runProcess(process.execPath, renderArgs, {
    cwd: ROOT, timeoutMs: RENDER_TIMEOUT_MS,
    onStdoutLine: (line) => {
      const m = line.match(/(\d+)\s*\/\s*(\d+)\s+frames/);
      if (m) {
        const done = Number(m[1]), tot = Number(m[2]);
        const pct = Math.max(8, Math.min(90, 8 + Math.round((done / tot) * 82)));
        job.progress = pct;
        job.message = `Rendering ${done} / ${tot} frames`;
        const now = Date.now();
        if (now - lastPersist > 400 || done === tot) { lastPersist = now; persist(job); }
      }
    },
  });

  updateJob(job, { status: 'encoding', progress: 93, message: 'Encoding silent MP4' });
  console.log(`[site] ${job.id} encode start`);
  // Same flags as scripts/encode.sh, invoked directly so the server only needs node + ffmpeg.
  await runProcess('ffmpeg', [
    '-y', '-hide_banner', '-loglevel', 'error', '-framerate', '30',
    '-i', `${relDir}/frames/f_%04d.jpg`,
    '-c:v', 'libx264', '-preset', 'slow', '-crf', '16', '-pix_fmt', 'yuv420p',
    '-profile:v', 'high', '-level', '4.2',
    '-vf', 'scale=in_range=full:out_range=limited,format=yuv420p',
    '-color_range', 'tv', '-colorspace', 'bt709', '-color_primaries', 'bt709', '-color_trc', 'bt709',
    '-x264-params', 'colorprim=bt709:transfer=bt709:colormatrix=bt709',
    '-movflags', '+faststart', `${relDir}/video.mp4`,
  ], { cwd: ROOT, timeoutMs: ENCODE_TIMEOUT_MS });

  // Poster from near the end so it shows the finished row.
  const posterAt = Math.max(0, traj.duration - 0.25).toFixed(2);
  let posterOk = false;
  try {
    await runProcess('ffmpeg', [
      '-y', '-hide_banner', '-loglevel', 'error', '-ss', posterAt,
      '-i', `${relDir}/video.mp4`, '-frames:v', '1', '-update', '1', '-q:v', '2',
      `${relDir}/poster.jpg`,
    ], { cwd: ROOT, timeoutMs: 60000 });
    posterOk = fs.existsSync(path.join(jobDir, 'poster.jpg'));
  } catch (err) {
    console.warn(`[site] ${job.id} poster failed (non-fatal): ${err.message}`);
  }

  // Keep trajectory.json and job.json for debugging; drop the heavy frame stack.
  fs.rmSync(path.join(jobDir, 'frames'), { recursive: true, force: true });

  updateJob(job, {
    status: 'done', progress: 100, message: 'Done', finishedAt: Date.now(),
    videoUrl: `/jobs/${job.id}/video.mp4`, posterUrl: posterOk ? `/jobs/${job.id}/poster.jpg` : null,
  });
  console.log(`[site] ${job.id} done in ${((Date.now() - job.startedAt) / 1000).toFixed(1)} s`);
}

async function pump() {
  if (running) return;
  const job = queue.shift();
  if (!job) return;
  running = true;
  currentJob = job;
  try {
    await runJob(job);
  } catch (err) {
    failJob(job, err.message || String(err));
  } finally {
    running = false;
    currentJob = null;
    pruneJobs();
    pumpPositions();
    setImmediate(pump);
  }
}

function pumpPositions() {
  queue.forEach((job, idx) => {
    job.progress = 0;
    job.message = idx === 0 ? 'Next in line' : `Waiting in queue (${idx + 1} ahead)`;
    persist(job);
  });
}

function enqueueJob(data) {
  const id = `j_${Date.now().toString(36)}${crypto.randomBytes(4).toString('hex')}`;
  const job = {
    id, text: data.text, style: data.style, palette: data.palette, seed: data.seed || 1,
    status: 'queued', progress: 0,
    message: running ? 'Waiting in queue' : 'Starting renderer',
    error: null, createdAt: Date.now(), startedAt: null, finishedAt: null,
    duration: null, frameCount: null, videoUrl: null, posterUrl: null, stats: null,
  };
  jobs.set(id, job);
  fs.mkdirSync(path.join(JOBS_DIR, id), { recursive: true });
  persist(job);
  queue.push(job);
  pumpPositions();
  setImmediate(pump);
  return job;
}

// ---------------------------------------------------------------------------
// HTTP helpers
// ---------------------------------------------------------------------------
function json(res, status, body) {
  const data = Buffer.from(JSON.stringify(body));
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Content-Length': data.length,
    'Cache-Control': 'no-store',
    'X-Content-Type-Options': 'nosniff',
  });
  res.end(data);
}

function notFound(res) {
  res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8', 'Cache-Control': 'no-store' });
  res.end('Not found');
}

function serveFile(req, res, filePath, { cache = 'no-cache', downloadName = null } = {}) {
  let stat;
  try { stat = fs.statSync(filePath); } catch (_) { return notFound(res); }
  if (!stat.isFile()) return notFound(res);
  const ext = path.extname(filePath).toLowerCase();
  const type = MIME[ext] || 'application/octet-stream';
  const total = stat.size;
  const range = req.headers.range;
  const baseHeaders = {
    'Content-Type': type,
    'Accept-Ranges': 'bytes',
    'Cache-Control': cache,
    'X-Content-Type-Options': 'nosniff',
  };
  if (downloadName) baseHeaders['Content-Disposition'] = `attachment; filename="${downloadName.replace(/["\\\r\n]/g, '')}"`;
  if (range) {
    const m = /^bytes=(\d*)-(\d*)$/.exec(range);
    if (!m || (m[1] === '' && m[2] === '')) {
      res.writeHead(416, { 'Content-Range': `bytes */${total}` });
      return res.end();
    }
    let start, end;
    if (m[1] === '') { start = Math.max(0, total - Number(m[2])); end = total - 1; }
    else { start = Number(m[1]); end = m[2] === '' ? total - 1 : Math.min(total - 1, Number(m[2])); }
    if (!Number.isFinite(start) || !Number.isFinite(end) || start > end || start >= total) {
      res.writeHead(416, { 'Content-Range': `bytes */${total}` });
      return res.end();
    }
    res.writeHead(206, {
      ...baseHeaders,
      'Content-Range': `bytes ${start}-${end}/${total}`,
      'Content-Length': end - start + 1,
    });
    if (req.method === 'HEAD') return res.end();
    return fs.createReadStream(filePath, { start, end }).pipe(res);
  }
  res.writeHead(200, { ...baseHeaders, 'Content-Length': total });
  if (req.method === 'HEAD') return res.end();
  return fs.createReadStream(filePath).pipe(res);
}

function readJsonBody(req, limit = 8192) {
  return new Promise((resolve, reject) => {
    let size = 0;
    const chunks = [];
    req.on('data', (c) => {
      size += c.length;
      if (size > limit) { reject(Object.assign(new Error('Request body too large'), { status: 413 })); req.destroy(); return; }
      chunks.push(c);
    });
    req.on('end', () => {
      try {
        const raw = Buffer.concat(chunks).toString('utf8');
        resolve(raw ? JSON.parse(raw) : {});
      } catch (_) { reject(Object.assign(new Error('Invalid JSON body'), { status: 400 })); }
    });
    req.on('error', (e) => reject(e));
  });
}

function safeSitePath(rel) {
  const clean = path.posix.normalize('/' + rel).slice(1);
  const full = path.join(SITE_DIR, clean);
  if (!full.startsWith(SITE_DIR + path.sep) && full !== SITE_DIR) return null;
  return full;
}

// ---------------------------------------------------------------------------
// API config
// ---------------------------------------------------------------------------
const glyphUnits = Object.fromEntries(Object.entries(GLYPH_DATA.chars).map(([ch, c]) => [ch, { w: c.width, h: c.height }]));
const CONFIG = {
  maxLetters: MAX_LETTERS,
  maxTextLength: MAX_TEXT_LENGTH,
  allowed: ALLOWED_CHARS,
  hint: glyphAdvice(),
  examples: EXAMPLES,
  styles: [
    { id: 'unsteady', label: 'Unsteady', help: 'Misses a pick, hesitates, aborts a placement, tries again.' },
    { id: 'steady', label: 'Steady', help: 'One clean pass. No missed picks, no aborts.' },
  ],
  palettes: [
    { id: 'split', label: 'Split', help: 'Blue up to the dot, gold after. No dot? Left arm blue, right arm gold.' },
    { id: 'blue', label: 'Blue', help: 'Every tile in cobalt.' },
    { id: 'gold', label: 'Gold', help: 'Every tile in warm gold.' },
  ],
  layout: {
    capHeight: LETTER.capHeight,
    bevel: LETTER.bevel,
    capUnits: GLYPH_DATA.capUnits / 1000,
    gap: LETTER.gap,
    spaceWidth: 0.024,
    rowMaxWidth: DEFAULT_MAX_ROW_WIDTH,
    minScale: MIN_SCALE,
    maxRenderSeconds: 60,
  },
  glyphs: glyphUnits,
};

// Coarse per-IP submission limit for public deployments.
const submissions = new Map();
function allowSubmission(ip) {
  const now = Date.now();
  const windowMs = 10 * 60 * 1000;
  const arr = (submissions.get(ip) || []).filter((t) => now - t < windowMs);
  if (arr.length >= 20) { submissions.set(ip, arr); return false; }
  arr.push(now);
  submissions.set(ip, arr);
  if (submissions.size > 5000) {
    for (const [k, v] of submissions) if (!v.some((t) => now - t < windowMs)) submissions.delete(k);
  }
  return true;
}

// ---------------------------------------------------------------------------
// Server
// ---------------------------------------------------------------------------
const server = http.createServer(async (req, res) => {
  try {
    const url = new URL(req.url, 'http://localhost');
    const p = url.pathname;
    const method = req.method || 'GET';

    if (p === '/healthz') {
      res.writeHead(200, { 'Content-Type': 'text/plain; charset=utf-8' });
      return res.end('ok');
    }

    if (p === '/api/config' && method === 'GET') {
      return json(res, 200, CONFIG);
    }

    if (p === '/api/generate' && method === 'POST') {
      let body;
      try { body = await readJsonBody(req); }
      catch (err) { return json(res, err.status || 400, { error: err.message }); }
      const norm = normalizeText(body.text);
      if (!norm.ok) return json(res, 400, { error: norm.error, field: 'text' });
      const style = ['unsteady', 'steady'].includes(body.style) ? body.style : 'unsteady';
      const palette = ['split', 'blue', 'gold'].includes(body.palette) ? body.palette : 'split';
      const seed = Number.isInteger(body.seed) && body.seed >= 0 && body.seed < 100000 ? body.seed : 1;
      const activeCount = queue.length + (running ? 1 : 0);
      if (activeCount >= MAX_QUEUE) {
        return json(res, 429, { error: 'The studio queue is full right now. Give it a minute and try again.' });
      }
      const ip = req.socket.remoteAddress || 'unknown';
      if (!allowSubmission(ip)) {
        return json(res, 429, { error: 'That is a lot of films for ten minutes. Take a short break and try again.' });
      }
      const job = enqueueJob({ text: norm.text, style, palette, seed });
      return json(res, 202, { job: publicJob(job) });
    }

    const jobApi = /^\/api\/jobs\/([a-z0-9_]+)$/.exec(p);
    if (jobApi && method === 'GET') {
      const job = getJob(jobApi[1]);
      if (!job) return json(res, 404, { error: 'Job not found.' });
      // Disk-only jobs are only served if their film file still exists.
      if (job.status === 'done' && !fs.existsSync(path.join(JOBS_DIR, job.id, 'video.mp4'))) {
        return json(res, 404, { error: 'That film is no longer on disk.' });
      }
      return json(res, 200, { job: publicJob(job) });
    }

    const jobFile = /^\/jobs\/(j_[a-z0-9]{6,24})\/(video\.mp4|poster\.jpg)$/.exec(p);
    if (jobFile && (method === 'GET' || method === 'HEAD')) {
      const id = jobFile[1], file = jobFile[2];
      if (file === 'video.mp4' && url.searchParams.get('download') === '1') {
        return serveFile(req, res, path.join(JOBS_DIR, id, file), { cache: 'private, max-age=3600', downloadName: safeDownloadName(url.searchParams.get('name') || 'robot-sort.mp4') });
      }
      return serveFile(req, res, path.join(JOBS_DIR, id, file), { cache: 'private, max-age=3600' });
    }

    if ((p === '/' || p === '/index.html') && (method === 'GET' || method === 'HEAD')) {
      return serveFile(req, res, path.join(SITE_DIR, 'index.html'), { cache: 'no-cache' });
    }

    if (p.startsWith('/site/') && (method === 'GET' || method === 'HEAD')) {
      const full = safeSitePath(decodeURIComponent(p.slice('/site/'.length)));
      if (!full) return notFound(res);
      const cache = /\.(mp4|jpg|png|ttf|svg)$/i.test(full) ? 'public, max-age=3600' : 'no-cache';
      return serveFile(req, res, full, { cache });
    }

    // Root-level assets mirror the relative URLs the same files use on GitHub
    // Pages, where the site is served from the repo subpath instead of /site/.
    const ROOT_ASSETS = new Set(['/styles.css', '/app.js', '/favicon.svg', '/sample.mp4', '/sample-poster.jpg']);
    if ((ROOT_ASSETS.has(p) || p.startsWith('/fonts/')) && (method === 'GET' || method === 'HEAD')) {
      const rel = p === '/fonts/Poppins-ExtraBold.ttf' || p === '/fonts/OFL.txt' ? p.slice(1) : p.slice(1);
      const full = safeSitePath(rel);
      if (!full) return notFound(res);
      const cache = /\.(mp4|jpg|png|ttf|svg)$/i.test(full) ? 'public, max-age=3600' : 'no-cache';
      return serveFile(req, res, full, { cache });
    }

    return notFound(res);
  } catch (err) {
    console.error('[site] request error:', err);
    if (!res.headersSent) json(res, 500, { error: 'Server error.' });
    else res.end();
  }
});

function safeDownloadName(name) {
  const base = String(name).replace(/[^A-Za-z0-9._-]+/g, '-').replace(/^-+|-+$/g, '').slice(0, 48) || 'robot-sort';
  return base.toLowerCase().endsWith('.mp4') ? base : `${base}.mp4`;
}

cleanupFramesOnBoot();

server.listen(PORT, HOST, () => {
  const shownHost = HOST === '0.0.0.0' ? 'localhost' : HOST;
  console.log(`[site] AHSAN.FOO Robot Sort Studio running at http://${shownHost}:${PORT}`);
  if (HOST === '0.0.0.0') {
    const lan = Object.values(os.networkInterfaces()).flat().find((i) => i && i.family === 'IPv4' && !i.internal)?.address;
    if (lan) console.log(`[site] on this network: http://${lan}:${PORT}`);
  }
  console.log(`[site] jobs dir: ${JOBS_DIR}`);
});

function shutdown() {
  console.log('\n[site] shutting down');
  server.close(() => process.exit(0));
  setTimeout(() => process.exit(0), 1500).unref();
}
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
