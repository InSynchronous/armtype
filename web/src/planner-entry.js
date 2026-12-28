// Browser entry for the client-side planner. Bundled by scripts/build-web.mjs
// into web/public/app-planner.js (IIFE global ArmtypePlanner).
import { generateTrajectory, normalizeText } from '../../src/generator/plan.js';
import {
  MAX_LETTERS, MAX_TEXT_LENGTH, ALLOWED_CHARS, EXAMPLES, glyphAdvice,
  GLYPH_DATA, DEFAULT_MAX_ROW_WIDTH, MIN_SCALE,
} from '../../src/generator/glyphs.js';
import { LETTER } from '../../src/config.js';

const glyphUnits = Object.fromEntries(
  Object.entries(GLYPH_DATA.chars).map(([ch, c]) => [ch, { w: c.width, h: c.height }]),
);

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
  },
  glyphs: glyphUnits,
};

function generateFilm({ text, style = 'unsteady', palette = 'split', seed = 1 } = {}) {
  const r = generateTrajectory({ text, style, palette, seed });
  if (!r.ok) return { ok: false, code: r.code || 'GENERATION_FAILED', error: r.error };
  return { ok: true, trajectory: r.trajectory, validation: r.validation.stats };
}

export { CONFIG, generateFilm, normalizeText };
