import fs from 'node:fs';
import { LETTERS } from '../src/config.js';
const out = Object.fromEntries(LETTERS.map((l) => [l.id, { id: l.id, ch: l.ch, arm: l.arm, order: l.order, color: l.color, pick: l.pick, place: l.place, width: l.width, height: l.height }]));
fs.mkdirSync('out', { recursive: true });
fs.writeFileSync('out/letter_layout.json', JSON.stringify(out, null, 2));
console.log('wrote out/letter_layout.json');
