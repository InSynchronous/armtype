#!/usr/bin/env node
// Renders previews/robot-preview.html with headless Chromium (Playwright) and
// saves a PNG. Serves the project root over a tiny local HTTP server so ES
// modules and the import map resolve.
//
// Usage:
//   node scripts/preview-robot.mjs                       -> previews/robot-preview.png
//   node scripts/preview-robot.mjs --view=gripperL --letter=1 --out=/tmp/arm-grip.png
//   Options: --view=<name> --out=<file> --width=<px> --height=<px> --hud=1 --query=<raw>

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT = path.resolve(__dirname, '..');

const args = Object.fromEntries(
  process.argv.slice(2).map((a) => {
    const m = a.match(/^--([^=]+)(?:=(.*))?$/);
    return m ? [m[1], m[2] ?? '1'] : [a, '1'];
  })
);

const view = args.view || 'full';
const width = Number(args.width || 1600);
const height = Number(args.height || 900);
const outPath = path.resolve(ROOT, args.out || 'previews/robot-preview.png');
const hud = args.hud === '1' || args.hud === 'true';
const letter = args.letter === '1' || args.letter === 'true';

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.svg': 'image/svg+xml',
  '.ttf': 'font/ttf',
  '.woff2': 'font/woff2',
  '.wasm': 'application/wasm',
};

const server = http.createServer((req, res) => {
  try {
    const url = new URL(req.url, 'http://127.0.0.1');
    let rel = decodeURIComponent(url.pathname);
    if (rel === '/') rel = '/previews/robot-preview.html';
    const file = path.normalize(path.join(ROOT, rel));
    if (!file.startsWith(ROOT + path.sep) && file !== ROOT) {
      res.writeHead(403).end('forbidden');
      return;
    }
    if (!fs.existsSync(file) || fs.statSync(file).isDirectory()) {
      res.writeHead(404).end('not found');
      return;
    }
    res.writeHead(200, {
      'Content-Type': MIME[path.extname(file).toLowerCase()] || 'application/octet-stream',
      'Cache-Control': 'no-store',
    });
    fs.createReadStream(file).pipe(res);
  } catch (err) {
    res.writeHead(500).end(String(err));
  }
});

const CHROME =
  process.env.CHROME_PATH ||
  process.env.HOME + '/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing';

await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
const port = server.address().port;

const query = new URLSearchParams();
query.set('view', view);
if (hud) query.set('hud', '1');
if (letter) query.set('letter', '1');
if (args.query) {
  for (const [k, v] of new URLSearchParams(args.query)) query.set(k, v);
}
for (const k of ['cam', 'look', 'fov', 'pose']) if (args[k]) query.set(k, args[k]);

const url = `http://127.0.0.1:${port}/previews/robot-preview.html?${query.toString()}`;

const browser = await chromium.launch({
  executablePath: CHROME,
  headless: true,
  args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist'],
});

let exitCode = 0;
try {
  const page = await browser.newPage({ viewport: { width, height }, deviceScaleFactor: 1 });
  const problems = [];
  page.on('pageerror', (e) => problems.push('pageerror: ' + e.message));
  page.on('console', (m) => {
    if (m.type() === 'error') problems.push('console.error: ' + m.text());
    else if (m.type() === 'warning' && /THREE|WebGL/i.test(m.text())) problems.push('console.warn: ' + m.text());
  });
  await page.goto(url, { waitUntil: 'load' });
  await page.waitForFunction(() => window.__previewReady === true, null, { timeout: 30000 });
  const stats = await page.evaluate(() => window.__previewStats);
  fs.mkdirSync(path.dirname(outPath), { recursive: true });
  await page.screenshot({ path: outPath, type: 'png' });
  console.log('saved', outPath);
  console.log(JSON.stringify(stats, null, 2));
  if (problems.length) {
    console.log('--- browser problems ---');
    for (const p of problems.slice(0, 20)) console.log(p);
  }
  if (!stats.debug?.ok) {
    console.error('DEBUG CHECKS FAILED');
    exitCode = 2;
  }
} catch (err) {
  console.error(err);
  exitCode = 1;
} finally {
  await browser.close();
  server.close();
}
process.exit(exitCode);
