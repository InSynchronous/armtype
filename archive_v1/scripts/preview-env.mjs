#!/usr/bin/env node
// Renders previews/environment-preview.png from previews/environment-preview.html
// with a tiny static server + Playwright Chromium (Metal ANGLE, headless).
//
// Usage:
//   node scripts/preview-env.mjs
//   node scripts/preview-env.mjs --query "cam=end" --out previews/end.png
//   node scripts/preview-env.mjs --query "arms=0&letters=0" --out previews/clean.png

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT = path.resolve(__dirname, '..');
const WIDTH = 1600;
const HEIGHT = 900;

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
const query = args.query || '';
const outPath = path.resolve(ROOT, args.out || 'previews/environment-preview.png');
const timeoutMs = Number(args.timeout || 90000);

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
  '.woff': 'font/woff',
  '.woff2': 'font/woff2',
};

function startServer() {
  return new Promise((resolve, reject) => {
    const server = http.createServer((req, res) => {
      try {
        const url = new URL(req.url, 'http://127.0.0.1');
        let rel = decodeURIComponent(url.pathname);
        if (rel === '/') rel = '/previews/environment-preview.html';
        const filePath = path.resolve(ROOT, '.' + rel);
        if (!filePath.startsWith(ROOT + path.sep) && filePath !== ROOT) {
          res.writeHead(403);
          res.end('Forbidden');
          return;
        }
        fs.stat(filePath, (err, stat) => {
          if (err || !stat.isFile()) {
            res.writeHead(404, { 'Content-Type': 'text/plain' });
            res.end('Not found: ' + rel);
            return;
          }
          const ext = path.extname(filePath).toLowerCase();
          res.writeHead(200, {
            'Content-Type': MIME[ext] || 'application/octet-stream',
            'Content-Length': stat.size,
            'Cache-Control': 'no-store',
          });
          fs.createReadStream(filePath).pipe(res);
        });
      } catch (e) {
        res.writeHead(500);
        res.end(String(e));
      }
    });
    server.on('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const addr = server.address();
      resolve({ server, port: addr.port });
    });
  });
}

function chromeExecutable() {
  if (process.env.CHROME_PATH) return process.env.CHROME_PATH;
  return path.join(
    os.homedir(),
    'Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing'
  );
}

async function main() {
  const { server, port } = await startServer();
  const browser = await chromium.launch({
    executablePath: chromeExecutable(),
    headless: true,
    args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist'],
  });
  try {
    const context = await browser.newContext({
      viewport: { width: WIDTH, height: HEIGHT },
      deviceScaleFactor: 1,
    });
    const page = await context.newPage();
    const consoleLines = [];
    const pageErrors = [];
    page.on('console', (msg) => {
      const line = `[${msg.type()}] ${msg.text()}`;
      consoleLines.push(line);
      if (msg.type() === 'error') console.error(line);
    });
    page.on('pageerror', (err) => {
      const line = String(err && err.stack ? err.stack : err);
      pageErrors.push(line);
      console.error('[pageerror]', line);
    });

    const url = `http://127.0.0.1:${port}/previews/environment-preview.html${query ? '?' + query : ''}`;
    await page.goto(url, { waitUntil: 'load', timeout: timeoutMs });
    await page.waitForFunction(() => window.__ENV_READY === true || !!window.__ENV_ERROR, null, { timeout: timeoutMs });

    const envError = await page.evaluate(() => window.__ENV_ERROR || null);
    if (envError) throw new Error('Preview page failed:\n' + envError);

    // Let the compositor present the first frame before grabbing pixels.
    await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
    fs.mkdirSync(path.dirname(outPath), { recursive: true });
    await page.screenshot({ path: outPath, type: 'png' });
    const stats = await page.evaluate(() => window.__ENV_STATS || null);

    console.log(JSON.stringify({
      ok: true,
      out: path.relative(ROOT, outPath),
      width: WIDTH,
      height: HEIGHT,
      query: query || null,
      stats,
      pageErrors,
    }, null, 2));
  } finally {
    await browser.close();
    await new Promise((resolve) => server.close(resolve));
  }
}

main().catch((err) => {
  console.error(err && err.stack ? err.stack : err);
  process.exitCode = 1;
});
