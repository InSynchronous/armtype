#!/usr/bin/env node
// Browser-side geometry audit: uses the real FR3 robot meshes and the solved
// trajectory, transforms every vertex of every low-hanging mesh, and reports
// bench penetrations and intersections with letter boxes (excluding the arm's
// own letter while it is intentionally under vacuum during grip..release).
import http from 'node:http'; import fs from 'node:fs'; import path from 'node:path'; import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const CHROME = process.env.CHROME_PATH || `${process.env.HOME}/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing`;
const MIME = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.json': 'application/json', '.dae': 'model/vnd.collada+xml', '.hdr': 'application/octet-stream', '.ttf': 'font/ttf' };
const TRAJ_ARG = process.argv.find((a) => a.startsWith('--traj='));
const TRAJ_REL = TRAJ_ARG ? TRAJ_ARG.slice(7) : 'src/trajectory.json';
const server = http.createServer((req, res) => {
  const u = new URL(req.url, 'http://x'); const f = path.join(ROOT, decodeURIComponent(u.pathname));
  if (!fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); res.end(); return; }
  res.writeHead(200, { 'Content-Type': MIME[path.extname(f)] || 'application/octet-stream', 'Cache-Control': 'no-store' });
  fs.createReadStream(f).pipe(res);
});
await new Promise((r) => server.listen(0, '127.0.0.1', r));
const port = server.address().port;
const browser = await chromium.launch({ headless: true, executablePath: CHROME, args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist'] });
const page = await browser.newPage({ viewport: { width: 800, height: 600 } });
page.on('pageerror', (e) => console.error('[pageerror]', e.message));
page.on('console', (m) => { if (m.type() === 'error') console.error('[console.error]', m.text()); });
await page.goto(`http://127.0.0.1:${port}/previews/audit-v2.html?traj=${encodeURIComponent(TRAJ_REL)}`, { waitUntil: 'load', timeout: 180000 });
await page.waitForFunction('window.__AUDIT__ !== undefined', { timeout: 300000 });
const a = await page.evaluate(() => window.__AUDIT__);
console.log(`audited ${a.frames} frames, ${(a.checkedVerts / 1e6).toFixed(1)}M arm vertices (low meshes)`);
console.log(`lowest arm vertex y: ${a.minY} m`, JSON.stringify(a.minYInfo));
console.log(`robot-module tip vs trajectory FK: max ${a.maxTipErrMm} mm, max yaw ${a.maxYawErrDeg} deg`);
console.log(`bench penetration check: ${a.tableOK ? 'OK' : 'FAIL'}`);
console.log(`letter-OBB vertex hits (outside each arm's own current pick): ${a.hits} raw / ${a.grouped.length} grouped`);
for (const h of a.grouped.slice(0, 20)) console.log(' ', JSON.stringify(h));
await browser.close(); server.close();
if (!a.tableOK || a.grouped.length || a.maxTipErrMm > 2 || a.maxYawErrDeg > 0.2) process.exit(1);
