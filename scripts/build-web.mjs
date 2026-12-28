#!/usr/bin/env node
// Builds the static web app bundles and copies the runtime assets into
// web/public so GitHub Pages can serve the whole thing with no server:
//   web/public/app-planner.js  (ESM: FR3 IK + text trajectory generator)
//   web/public/film-engine.js  (ESM: Three.js studio + FR3 arms + letters)
//   web/public/assets/{franka/fr3,hdri,fonts}
// Run: node scripts/build-web.mjs
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { build } from 'esbuild';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const PUBLIC = path.join(ROOT, 'web', 'public');

const common = {
  bundle: true,
  format: 'esm',
  platform: 'browser',
  target: ['es2020'],
  minify: true,
  legalComments: 'none',
};

await build({
  ...common,
  entryPoints: [path.join(ROOT, 'web', 'src', 'planner-entry.js')],
  outfile: path.join(PUBLIC, 'app-planner.js'),
});
await build({
  ...common,
  entryPoints: [path.join(ROOT, 'web', 'src', 'film-engine.js')],
  outfile: path.join(PUBLIC, 'film-engine.js'),
});

// Copy only the assets the browser renderer actually requests.
const copies = [];
for (let i = 0; i < 8; i++) copies.push([`assets/franka/fr3/link${i}.dae`, `assets/franka/fr3/link${i}.dae`]);
copies.push(['assets/hdri/photo_studio_01_2k.hdr', 'assets/hdri/photo_studio_01_2k.hdr']);
copies.push(['assets/fonts/Poppins-ExtraBold.typeface.json', 'assets/fonts/Poppins-ExtraBold.typeface.json']);
copies.push(['assets/fonts/OFL.txt', 'assets/fonts/OFL.txt']);
for (const [from, to] of copies) {
  const dst = path.join(PUBLIC, to);
  fs.mkdirSync(path.dirname(dst), { recursive: true });
  fs.copyFileSync(path.join(ROOT, from), dst);
}

const kb = (f) => `${(fs.statSync(path.join(PUBLIC, f)).size / 1024).toFixed(0)} KB`;
console.log(`built web/public/app-planner.js (${kb('app-planner.js')}), film-engine.js (${kb('film-engine.js')}), copied ${copies.length} runtime assets`);
