#!/usr/bin/env node
// Deterministic frame renderer: boots the Three.js scene in headless Chromium
// (Metal-backed WebGL) and captures exact trajectory frames from the canvas.
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const CHROME = process.env.CHROME_PATH || `${process.env.HOME}/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing`;

function parseArgs(argv) {
  const args = { mode: 'times', out: 'previews', prefix: 'still', w: 1920, h: 1080, quality: 95, fmt: 'jpg', workers: 1, times: null, include: null, exclude: null, query: '', traj: null };
  for (const a of argv.slice(2)) {
    if (a === '--all') args.mode = 'all';
    else if (a === '--png') args.fmt = 'png';
    else if (a === '--jpg') args.fmt = 'jpg';
    else if (a.startsWith('--times=')) args.times = a.slice(8).split(',').map(Number);
    else if (a.startsWith('--out=')) args.out = a.slice(6);
    else if (a.startsWith('--prefix=')) args.prefix = a.slice(9);
    else if (a.startsWith('--w=')) args.w = parseInt(a.slice(4), 10);
    else if (a.startsWith('--h=')) args.h = parseInt(a.slice(4), 10);
    else if (a.startsWith('--quality=')) args.quality = parseInt(a.slice(10), 10);
    else if (a.startsWith('--workers=')) args.workers = parseInt(a.slice(10), 10);
    else if (a.startsWith('--include=')) args.include = a.slice(10).split(',').map(Number);
    else if (a.startsWith('--exclude=')) args.exclude = a.slice(10).split(',').map(Number);
    else if (a.startsWith('--query=')) args.query = a.slice(8);
    else if (a.startsWith('--traj=')) args.traj = a.slice(7);
  }
  return args;
}

const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8', '.ttf': 'font/ttf', '.png': 'image/png', '.jpg': 'image/jpeg',
  '.css': 'text/css; charset=utf-8', '.wasm': 'application/wasm', '.svg': 'image/svg+xml',
  '.hdr': 'application/octet-stream', '.dae': 'model/vnd.collada+xml', '.glb': 'model/gltf-binary', '.gltf': 'model/gltf+json', '.bin': 'application/octet-stream', '.exr': 'application/octet-stream',
};

function startServer() {
  return new Promise((resolve) => {
    const server = http.createServer((req, res) => {
      try {
        const url = new URL(req.url, 'http://localhost');
        let rel = decodeURIComponent(url.pathname);
        if (rel === '/') rel = '/index.html';
        const file = path.join(ROOT, rel);
        if (!file.startsWith(ROOT) || !fs.existsSync(file) || fs.statSync(file).isDirectory()) {
          res.writeHead(404); res.end('not found'); return;
        }
        const ext = path.extname(file).toLowerCase();
        res.writeHead(200, { 'Content-Type': MIME[ext] || 'application/octet-stream', 'Cache-Control': 'no-store', 'Access-Control-Allow-Origin': '*' });
        fs.createReadStream(file).pipe(res);
      } catch (e) {
        res.writeHead(500); res.end(String(e));
      }
    });
    server.listen(0, '127.0.0.1', () => resolve({ server, port: server.address().port }));
  });
}

async function openPage(browser, port, args) {
  const context = await browser.newContext({ viewport: { width: args.w, height: args.h }, deviceScaleFactor: 1 });
  const page = await context.newPage();
  page.on('pageerror', (e) => console.error('[pageerror]', e.message));
  page.on('console', (m) => {
    if (m.type() === 'error') console.error('[console.error]', m.text());
    else if (m.type() === 'warning' && process.env.VERBOSE) console.warn('[console.warn]', m.text());
  });
  const extra = [];
  if (args.traj) extra.push('traj=' + encodeURIComponent(args.traj));
  if (args.query) extra.push(args.query);
  const url = `http://127.0.0.1:${port}/index.html?w=${args.w}&h=${args.h}${extra.length ? '&' + extra.join('&') : ''}`;
  await page.goto(url, { waitUntil: 'load', timeout: 120000 });
  await page.waitForFunction('window.__READY__ === true', { timeout: 180000 });
  const info = await page.evaluate(() => {
    const gl = window.__renderer.getContext();
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const gpu = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : 'unknown';
    return { frames: window.__traj.frames.length, fps: window.__traj.fps, duration: window.__traj.duration, gpu };
  });
  if (/swiftshader|llvmpipe|software/i.test(info.gpu)) throw new Error(`Refusing software WebGL renderer: ${info.gpu}`);
  return { page, context, info };
}

async function capture(page, t, mime, quality) {
  return page.evaluate(([tt, m, q]) => {
    window.renderFrame(tt);
    return document.getElementById('stage').toDataURL(m, q);
  }, [t, mime, quality]);
}

async function main() {
  const args = parseArgs(process.argv);
  const mime = args.fmt === 'png' ? 'image/png' : 'image/jpeg';
  const outDir = path.resolve(ROOT, args.out);
  fs.mkdirSync(outDir, { recursive: true });
  const { server, port } = await startServer();
  const browser = await chromium.launch({
    headless: true,
    executablePath: CHROME,
    args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist', '--hide-scrollbars', '--force-device-scale-factor=1', '--disable-background-timer-throttling', '--disable-renderer-backgrounding'],
  });

  try {
    const jobs = [];
    if (args.mode === 'all') {
      // Peek frame count from the trajectory file to schedule workers.
      const trajPath = args.traj ? path.resolve(ROOT, args.traj) : path.join(ROOT, 'src', 'trajectory.json');
      const traj = JSON.parse(fs.readFileSync(trajPath, 'utf8'));
      let ids = Array.from({ length: traj.frames.length }, (_, i) => i);
      if (args.include) ids = ids.filter((i) => args.include.includes(i));
      if (args.exclude) ids = ids.filter((i) => !args.exclude.includes(i));
      const nWorkers = Math.max(1, Math.min(args.workers, ids.length));
      const buckets = Array.from({ length: nWorkers }, () => []);
      ids.forEach((id, k) => buckets[k % nWorkers].push(id));
      console.log(`Rendering ${ids.length} frames at ${args.w}x${args.h} (${args.fmt}) with ${nWorkers} worker(s)…`);
      const t0 = Date.now();
      let done = 0;
      await Promise.all(buckets.map(async (bucket, wi) => {
        if (!bucket.length) return;
        const { page, context, info } = await openPage(browser, port, args);
        if (wi === 0) console.log(`Scene ready: ${info.frames} frames @ ${info.fps} fps, ${info.duration}s | GPU: ${info.gpu}`);
        for (const idx of bucket) {
          const t = idx / info.fps;
          const dataUrl = await capture(page, t, mime, args.quality / 100);
          const buf = Buffer.from(dataUrl.slice(dataUrl.indexOf(',') + 1), 'base64');
          const ext = args.fmt === 'png' ? 'png' : 'jpg';
          fs.writeFileSync(path.join(outDir, `${args.prefix}_${String(idx).padStart(4, '0')}.${ext}`), buf);
          done++;
          if (done % 15 === 0 || done === ids.length) {
            const el = (Date.now() - t0) / 1000;
            console.log(`  ${done}/${ids.length} frames  (${(done / el).toFixed(2)} fps, ${el.toFixed(1)}s elapsed)`);
          }
        }
        await context.close();
      }));
      console.log(`Done in ${((Date.now() - t0) / 1000).toFixed(1)}s -> ${outDir}`);
    } else {
      const { page, context, info } = await openPage(browser, port, args);
      console.log(`Scene ready: ${info.frames} frames @ ${info.fps} fps, ${info.duration}s | GPU: ${info.gpu}`);
      const times = args.times || [0, info.duration / 2, info.duration - 1 / info.fps];
      for (let k = 0; k < times.length; k++) {
        const t = Math.min(info.duration - 1 / info.fps, Math.max(0, times[k]));
        const t0 = Date.now();
        const dataUrl = await capture(page, t, mime, args.quality / 100);
        const buf = Buffer.from(dataUrl.slice(dataUrl.indexOf(',') + 1), 'base64');
        const ext = args.fmt === 'png' ? 'png' : 'jpg';
        const name = `${args.prefix}_${t.toFixed(2).padStart(5, '0')}.${ext}`;
        fs.writeFileSync(path.join(outDir, name), buf);
        console.log(`  t=${t.toFixed(2)}s -> ${path.join(args.out, name)} (${(Date.now() - t0)}ms, ${(buf.length / 1024).toFixed(0)} KB)`);
      }
      await context.close();
    }
  } finally {
    await browser.close();
    server.close();
  }
}

main().catch((e) => { console.error(e); process.exit(1); });
