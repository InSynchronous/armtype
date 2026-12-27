import fs from 'fs';
import * as THREE from 'three';
import { FontLoader } from 'three/examples/jsm/loaders/FontLoader.js';
import { TextGeometry } from 'three/examples/jsm/geometries/TextGeometry.js';
for (const name of ['Poppins-ExtraBold','Poppins-Black']) {
  const json = JSON.parse(fs.readFileSync(`assets/fonts/${name}.typeface.json`,'utf8'));
  const font = new FontLoader().parse(json);
  console.log('\n'+name);
  let sumAdv = 0;
  for (const ch of ['A','H','S','N','F','O','.']) {
    const g = new TextGeometry(ch, { font, size: 1, depth: 0, curveSegments: 6, bevelEnabled: false });
    g.computeBoundingBox();
    const b = g.boundingBox;
    const w = b.max.x-b.min.x, h = b.max.y-b.min.y;
    console.log(ch, 'w', w.toFixed(3), 'h', h.toFixed(3), 'xmin', b.min.x.toFixed(3), 'ymin', b.min.y.toFixed(3), 'ratio w/h', (w/h).toFixed(3));
  }
}
