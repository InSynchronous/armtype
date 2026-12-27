#!/usr/bin/env node
// scripts/preview-fr3.mjs — renders the FR3 hero preview sheets and runs the
// numeric checks baked into previews/fr3-preview.html.
//
//   node scripts/preview-fr3.mjs            # all shots
//   node scripts/preview-fr3.mjs main tool  # only selected shots

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.mjs': 'text/javascript',
  '.json': 'application/json', '.dae': 'model/vnd.collada+xml', '.hdr': 'application/octet-stream',
  '.png': 'image/png', '.jpg': 'image/jpeg', '.ttf': 'font/ttf', '.woff2': 'font/woff2',
};
const CHROME = process.env.HOME + '/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing';

const server = http.createServer((req, res) => {
  const u = new URL(req.url, 'http://x');
  const f = path.join(ROOT, decodeURIComponent(u.pathname));
  if (!f.startsWith(ROOT) || !fs.existsSync(f) || fs.statSync(f).isDirectory()) { res.writeHead(404); res.end('404'); return; }
  res.writeHead(200, { 'Content-Type': MIME[path.extname(f)] || 'application/octet-stream' });
  fs.createReadStream(f).pipe(res);
});
await new Promise((r) => server.listen(0, '127.0.0.1', r));
const port = server.address().port;

const browser = await chromium.launch({
  headless: true, executablePath: CHROME,
  args: ['--use-angle=metal', '--enable-webgl', '--ignore-gpu-blocklist'],
});
const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } });
const problems = [];
page.on('pageerror', (e) => { problems.push('pageerror: ' + e.message); console.error('PAGEERROR', e.message, e.stack || ''); });
page.on('console', (m) => {
  const t = m.text();
  if (m.type() === 'error') { problems.push('console.error: ' + t); console.error('CONSOLE.ERROR', t); return; }
  if (t.startsWith('FR3_CHECKS ')) { console.log('\n--- FR3_CHECKS ---\n' + JSON.stringify(JSON.parse(t.slice(11)), null, 2)); return; }
  if (m.type() === 'warning' || m.type() === 'info') console.log(`[${m.type()}] ${t}`);
});

await page.goto(`http://127.0.0.1:${port}/previews/fr3-preview.html`);
await page.waitForFunction('window.__READY__ === true', null, { timeout: 180000 });

const only = process.argv.slice(2).filter((a) => !a.startsWith('--'));
const want = (n) => only.length === 0 || only.includes(n);
const shots = [];
function addShot(name, file) { if (want(name)) shots.push({ name, file }); }
addShot('main', 'fr3-preview.jpg');
addShot('closeup', 'fr3-preview-closeup.jpg');
addShot('tooloff', 'fr3-preview-tool-off.jpg');
addShot('base', 'fr3-preview-base.jpg');
addShot('forearm', 'fr3-preview-forearm.jpg');

async function renderAndSave(file, spec) {
  await page.evaluate((s) => window.__preview.render(s), spec);
  await page.waitForTimeout(80);
  const data = await page.evaluate(() => window.__preview.toDataURL('image/jpeg', 0.95));
  const out = path.join(ROOT, 'previews', file);
  fs.writeFileSync(out, Buffer.from(data.split(',')[1], 'base64'));
  const kb = (fs.statSync(out).size / 1024).toFixed(0);
  console.log(`wrote previews/${file} (${kb} KB)`);
}

for (const s of shots) {
  if (s.name === 'main') {
    const camSpec = await page.evaluate(() => window.__preview.mainCam);
    await renderAndSave(s.file, { cam: camSpec, pose: 'main' });
  } else if (s.name === 'closeup') {
    const spec = await page.evaluate(() => {
      const p = window.__preview;
      return { cam: p.toolCam('R', [0.20, 0.02, 0.25], [-0.005, 0.0, 0], 27), pose: 'main' };
    });
    await renderAndSave(s.file, spec);
  } else if (s.name === 'tooloff') {
    const spec = await page.evaluate(() => {
      const p = window.__preview;
      const pose = { L: { q: p.poses.main.L.q, vac: 0 }, R: { q: p.poses.main.R.q, vac: 1 } };
      return { cam: p.toolCam('L', [0.18, 0.02, 0.26], [0.0, 0.0, 0], 27), pose };
    });
    await renderAndSave(s.file, spec);
  } else if (s.name === 'base') {
    await renderAndSave(s.file, { cam: { pos: [-0.78, 0.34, 0.26], look: [-0.545, 0.13, -0.25], fov: 32 }, pose: 'main' });
  } else if (s.name === 'forearm') {
    await page.evaluate(() => window.__preview.render({ cam: window.__preview.mainCam, pose: 'main' }));
    const spec = await page.evaluate(() => {
      const p = window.__preview;
      return { cam: p.frameCam('R', 4, [0.42, 0.16, 0.10], [0.032, 0.082, -0.12], 31), pose: 'main' };
    });
    await renderAndSave(s.file, spec);
  }
}

// restore main pose for any later consumer
await page.evaluate(() => window.__preview.render({ cam: window.__preview.mainCam, pose: 'main' }));

await browser.close();
server.close();

if (problems.length) {
  console.error('\nCHECKS FAILED: console/page errors detected');
  for (const p of problems) console.error('  ' + p);
  process.exitCode = 1;
} else {
  console.log('\nno console errors');
}
