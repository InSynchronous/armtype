#!/usr/bin/env node
// scripts/preview-studio.mjs — renders previews/studio-preview.jpg from
// previews/studio-preview.html using a tiny static server + Playwright Chromium
// (Metal ANGLE, headless).
//
// Usage:
//   node scripts/preview-studio.mjs
//   node scripts/preview-studio.mjs --query "cam=gantry" --out /tmp/gantry.jpg
//   node scripts/preview-studio.mjs --query "frame=40&exposure=1.1" --out /tmp/alt.jpg
//   node scripts/preview-studio.mjs --query "cam=end" --out previews/studio-preview-end.jpg
//   node scripts/preview-studio.mjs --no-jpg           # checks only

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const CHROME = process.env.CHROME_PATH || process.env.HOME + '/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing';

function parseArgs(argv) {
  const out = {};
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (!a.startsWith('--')) continue;
    const key = a.slice(2);
    const next = argv[i + 1];
    if (next !== undefined && !next.startsWith('--')) {
      out[key] = next;
      i++;
    } else {
      out[key] = 'true';
    }
  }
  return out;
}

const args = parseArgs(process.argv.slice(2));
const query = args.query ? `?${args.query}` : '';
const outPath = path.resolve(ROOT, args.out || 'previews/studio-preview.jpg');
const isJpeg = /\.jpe?g$/i.test(outPath);
const quality = Number(args.quality || 94);
const writeImage = args['no-jpg'] !== 'true';
const W = Number(args.w || 1600);
const H = Number(args.h || 1000);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.ttf': 'font/ttf',
  '.hdr': 'application/octet-stream',
  '.dae': 'model/vnd.collada+xml',
};

const server = http.createServer((req, res) => {
  try {
    const u = new URL(req.url, 'http://127.0.0.1');
    const rel = decodeURIComponent(u.pathname);
    const f = path.resolve(ROOT, '.' + rel);
    if (!f.startsWith(ROOT + path.sep) || !fs.existsSync(f) || !fs.statSync(f).isFile()) {
      res.writeHead(404, { 'Content-Type': 'text/plain' });
      res.end('404');
      return;
    }
    res.writeHead(200, {
      'Content-Type': MIME[path.extname(f)] || 'application/octet-stream',
      'Cache-Control': 'no-store',
    });
    fs.createReadStream(f).pipe(res);
  } catch (err) {
    res.writeHead(500);
    res.end(String(err));
  }
});
await new Promise((r) => server.listen(0, '127.0.0.1', r));
const port = server.address().port;

const browser = await chromium.launch({
  headless: true,
  executablePath: CHROME,
  args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist'],
});
const page = await browser.newPage({ viewport: { width: W, height: H }, deviceScaleFactor: 1 });
const problems = [];
page.on('pageerror', (e) => { problems.push('pageerror: ' + e.message); console.error('PAGEERROR', e.message, e.stack || ''); });
page.on('console', (m) => {
  const t = m.text();
  if (m.type() === 'error') { problems.push('console.error: ' + t); console.error('CONSOLE.ERROR', t); return; }
  if (t.startsWith('STUDIO_SELFTEST ')) {
    console.log('selftest:', t.slice('STUDIO_SELFTEST '.length));
    return;
  }
  if (t.startsWith('STUDIO_CHECKS ')) {
    const c = JSON.parse(t.slice('STUDIO_CHECKS '.length));
    console.log('checks:', JSON.stringify({
      rayTopAtMountL: c.rayTopAtMountL, rayTopAtMountR: c.rayTopAtMountR,
      rayTopDeckFront: c.rayTopDeckFront, rayTopTableMid: c.rayTopTableMid,
      rayTopTableFront: c.rayTopTableFront, frame: c.frame, gl: c.gridTextureImage,
    }));
    const s = c.envStats;
    console.log('env stats:', JSON.stringify({
      triangles: s.triangles, meshes: s.meshes, drawCalls: s.drawCalls, materials: s.materials,
      textures: s.textureNames, gridTexture: s.gridTexture,
    }));
    console.log('bounds:', JSON.stringify(s.bounds));
    console.log('checks:', JSON.stringify(s.checks));
    return;
  }
  if (m.type() === 'warning') console.log('[warn]', t);
});

const url = `http://127.0.0.1:${port}/previews/studio-preview.html${query}`;
await page.goto(url, { waitUntil: 'load', timeout: 180000 });
await page.waitForFunction('window.__READY__ === true', null, { timeout: 180000 });
await page.waitForTimeout(120);

if (writeImage) {
  const data = await page.evaluate(([type, q]) => window.__preview.toDataURL(type, q), [isJpeg ? 'image/jpeg' : 'image/png', quality]);
  fs.mkdirSync(path.dirname(outPath), { recursive: true });
  fs.writeFileSync(outPath, Buffer.from(data.split(',')[1], 'base64'));
  console.log(`wrote ${path.relative(ROOT, outPath)} (${(fs.statSync(outPath).size / 1024).toFixed(0)} KB)`);
}

const info = await page.evaluate(() => window.__preview.info());
console.log('render info:', JSON.stringify(info));
await browser.close();
server.close();
if (problems.length) {
  console.error('PROBLEMS:', problems.length);
  process.exit(1);
}
