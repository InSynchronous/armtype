const fs = require('fs');
const opentype = require('opentype.js');
function convertFont(font) {
  const round = Math.round;
  const glyphs = {};
  const scale = 100000 / ((font.unitsPerEm || 2048) * 72);
  const glyphIndexMap = font.encoding.cmap.glyphIndexMap;
  const unicodes = Object.keys(glyphIndexMap);
  for (const unicode of unicodes) {
    const glyph = font.glyphs.glyphs[glyphIndexMap[unicode]];
    if (unicode === undefined || !glyph) continue;
    const token = { ha: round(glyph.advanceWidth * scale), x_min: round(glyph.xMin * scale), x_max: round(glyph.xMax * scale), o: '' };
    glyph.path.commands.forEach(function (command) {
      if (command.type.toLowerCase() === 'c') command.type = 'b';
      token.o += command.type.toLowerCase() + ' ';
      if (command.x !== undefined && command.y !== undefined) token.o += round(command.x * scale) + ' ' + round(command.y * scale) + ' ';
      if (command.x1 !== undefined && command.y1 !== undefined) token.o += round(command.x1 * scale) + ' ' + round(command.y1 * scale) + ' ';
      if (command.x2 !== undefined && command.y2 !== undefined) token.o += round(command.x2 * scale) + ' ' + round(command.y2 * scale) + ' ';
    });
    if (Array.isArray(glyph.unicodes) && glyph.unicodes.length > 0) {
      glyph.unicodes.forEach(u => { glyphs[String.fromCodePoint(u)] = token; });
    } else {
      glyphs[String.fromCodePoint(glyph.unicode)] = token;
    }
  }
  return { glyphs, familyName: font.getEnglishName('fullName'), ascender: round(font.ascender * scale), descender: round(font.descender * scale), underlinePosition: font.tables.post.underlinePosition, underlineThickness: font.tables.post.underlineThickness, boundingBox: { xMin: font.tables.head.xMin, xMax: font.tables.head.xMax, yMin: font.tables.head.yMin, yMax: font.tables.head.yMax }, resolution: 1000, original_font_information: font.tables.name };
}
for (const name of ['Poppins-ExtraBold','Poppins-Black']) {
  const buf = fs.readFileSync(`assets/fonts/${name}.ttf`);
  const font = opentype.parse(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));
  const json = convertFont(font);
  fs.writeFileSync(`assets/fonts/${name}.typeface.json`, JSON.stringify(json));
  console.log(name, 'glyphs', Object.keys(json.glyphs).length, 'sample', ['A','H','S','N','F','O','.'].map(c=>c+':'+json.glyphs[c]?.ha));
}
