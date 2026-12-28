// In-browser H.264 encoder + MP4/zip muxer. No dependencies, no server, no
// ffmpeg: WebCodecs VideoEncoder produces AVCC samples, which we wrap in our own
// ISO BMFF (MP4) container and package with the poster as a stored ZIP.
/* global VideoEncoder */

const te = new TextEncoder();
const u8 = (...xs) => new Uint8Array(xs);
const u16 = (n) => u8((n >>> 8) & 255, n & 255);
const u32 = (n) => u8((n >>> 24) & 255, (n >>> 16) & 255, (n >>> 8) & 255, n & 255);
const str = (s) => te.encode(s);
const zeros = (n) => new Uint8Array(n);
function cat(...parts) {
  let len = 0;
  for (const p of parts) len += p.length;
  const out = new Uint8Array(len);
  let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
}
function box(type, ...parts) {
  const body = cat(...parts);
  return cat(u32(8 + body.length), str(type), body);
}
function fullbox(type, version, flags, ...parts) {
  return box(type, u8(version, (flags >>> 16) & 255, (flags >>> 8) & 255, flags & 255), ...parts);
}
const MATRIX = cat(u32(0x00010000), u32(0), u32(0), u32(0), u32(0x00010000), u32(0), u32(0), u32(0), u32(0x40000000));

// ------------------------------------------------------------------ MP4 mux
function muxMp4({ chunks, avcC, width, height, fps, duration }) {
  const N = chunks.length;
  const movieTimescale = 1000;
  const mediaTimescale = 30000;
  const sampleDelta = Math.round(mediaTimescale / fps);
  const movieDuration = Math.round(duration * movieTimescale);
  const mediaDuration = N * sampleDelta;
  if (!N) throw new Error('MP4 muxer got zero frames');
  if (!avcC || !avcC.length) throw new Error('Encoder produced no AVC decoder config');

  const ftyp = box('ftyp', str('isom'), u32(0x200), str('isom'), str('iso2'), str('avc1'), str('mp41'));
  const mvhd = fullbox('mvhd', 0, 0,
    u32(0), u32(0), u32(movieTimescale), u32(movieDuration),
    u32(0x00010000), u16(0x0100), u16(0), u32(0), u32(0),
    MATRIX, zeros(24), u32(2));
  const tkhd = fullbox('tkhd', 0, 3,
    u32(0), u32(0), u32(1), u32(0), u32(movieDuration), zeros(8),
    u16(0), u16(0), u16(0), u16(0), MATRIX, u32((width * 65536) >>> 0), u32((height * 65536) >>> 0));
  const mdhd = fullbox('mdhd', 0, 0,
    u32(0), u32(0), u32(mediaTimescale), u32(mediaDuration), u16(0x55c4), u16(0));
  const hdlr = fullbox('hdlr', 0, 0, u32(0), str('vide'), u32(0), u32(0), u32(0), str('VideoHandler\0'));
  const vmhd = fullbox('vmhd', 0, 1, u16(0), u16(0), u16(0), u16(0));
  const dinf = box('dinf', fullbox('dref', 0, 0, u32(1), fullbox('url ', 0, 1)));
  const avc1 = box('avc1',
    zeros(6), u16(1), u16(0), u16(0), u32(0), u32(0), u32(0),
    u16(width), u16(height), u32(0x00480000), u32(0x00480000), u32(0), u16(1),
    zeros(32), u16(0x0018), u16(0xffff),
    box('avcC', avcC),
    box('pasp', u32(1), u32(1)),
    box('colr', str('nclx'), u16(1), u16(1), u16(1), u8(0)));
  const stsd = fullbox('stsd', 0, 0, u32(1), avc1);
  const stts = fullbox('stts', 0, 0, u32(1), u32(N), u32(sampleDelta));
  const keys = [];
  chunks.forEach((c, i) => { if (c.type === 'key' || i === 0) keys.push(i + 1); });
  const stss = fullbox('stss', 0, 0, u32(keys.length), ...keys.map(u32));
  const stsc = fullbox('stsc', 0, 0, u32(1), u32(1), u32(N), u32(1));
  const stsz = fullbox('stsz', 0, 0, u32(0), u32(N), ...chunks.map((c) => u32(c.data.length)));

  const makeMoov = (chunkOffset) => {
    const stco = fullbox('stco', 0, 0, u32(1), u32(chunkOffset));
    const stbl = box('stbl', stsd, stts, stss, stsc, stsz, stco);
    const minf = box('minf', vmhd, dinf, stbl);
    const mdia = box('mdia', mdhd, hdlr, minf);
    const trak = box('trak', tkhd, mdia);
    return box('moov', mvhd, trak);
  };
  const moov0 = makeMoov(0);
  const dataOffset = ftyp.length + moov0.length + 8; // mdat header (8) + payload start
  const moov = makeMoov(dataOffset);
  const payload = cat(...chunks.map((c) => c.data));
  const mdat = cat(u32(8 + payload.length), str('mdat'), payload);
  return cat(ftyp, moov, mdat);
}

// -------------------------------------------------------------------- ZIP
const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1);
    t[n] = c >>> 0;
  }
  return t;
})();
function crc32(data) {
  let c = 0xFFFFFFFF;
  for (let i = 0; i < data.length; i++) c = CRC_TABLE[(c ^ data[i]) & 255] ^ (c >>> 8);
  return (c ^ 0xFFFFFFFF) >>> 0;
}
function makeZip(files) {
  const le16 = (n) => u8(n & 255, (n >>> 8) & 255);
  const le32 = (n) => u8(n & 255, (n >>> 8) & 255, (n >>> 16) & 255, (n >>> 24) & 255);
  const locals = [];
  const centrals = [];
  let offset = 0;
  for (const f of files) {
    const name = str(f.name);
    const data = f.data;
    const crc = crc32(data);
    const local = cat(
      le32(0x04034b50), le16(20), le16(0x0800), le16(0), le16(0), le16(0x0021),
      le32(crc), le32(data.length), le32(data.length), le16(name.length), le16(0), name, data,
    );
    locals.push(local);
    const central = cat(
      le32(0x02014b50), le16(20), le16(20), le16(0x0800), le16(0), le16(0), le16(0x0021),
      le32(crc), le32(data.length), le32(data.length), le16(name.length), le16(0), le16(0),
      le16(0), le16(0), le32(0), le32(offset), name,
    );
    centrals.push(central);
    offset += local.length;
  }
  const cd = cat(...centrals);
  const eocd = cat(
    le32(0x06054b50), le16(0), le16(0), le16(files.length), le16(files.length),
    le32(cd.length), le32(offset), le16(0),
  );
  return cat(...locals, cd, eocd);
}

// ---------------------------------------------------------------- encoder
let enc = null;
let cfg = null;
let chunks = [];
let decoderConfig = null;
let lastTimestamp = -1;
let reordered = false;

function fail(message, code = 'ENCODE_FAILED') {
  self.postMessage({ type: 'error', code, message: String(message || 'Encoding failed') });
}

async function init(msg) {
  chunks = []; decoderConfig = null; lastTimestamp = -1; reordered = false; cfg = null;
  if (typeof VideoEncoder === 'undefined') {
    fail('This browser cannot encode video in the page (WebCodecs is unavailable or the page is not HTTPS).', 'UNSUPPORTED');
    return;
  }
  const width = msg.width, height = msg.height, fps = msg.fps || 30, bitrate = msg.bitrate || 6000000;
  const candidates = ['avc1.640028', 'avc1.4d0028', 'avc1.42001f', 'avc1.64001f'];
  for (const codec of candidates) {
    try {
      const config = { codec, width, height, bitrate, framerate: fps, latencyMode: 'quality', avc: { format: 'avc' } };
      const sup = await VideoEncoder.isConfigSupported(config);
      if (sup && sup.supported) { cfg = config; break; }
    } catch (_) { /* try next */ }
  }
  if (!cfg) { fail('H.264 encoding is not supported in this browser.', 'UNSUPPORTED'); return; }
  enc = new VideoEncoder({
    output: (chunk, meta) => {
      if (chunk.timestamp < lastTimestamp) reordered = true;
      lastTimestamp = chunk.timestamp;
      const data = new Uint8Array(chunk.byteLength);
      chunk.copyTo(data);
      chunks.push({ data, type: chunk.type, timestamp: chunk.timestamp, duration: chunk.duration });
      const d = meta && meta.decoderConfig && meta.decoderConfig.description;
      if (d) {
        if (d instanceof ArrayBuffer) decoderConfig = new Uint8Array(d.slice(0));
        else decoderConfig = new Uint8Array(d.buffer.slice(d.byteOffset, d.byteOffset + d.byteLength));
      }
    },
    error: (e) => { fail(e && e.message ? e.message : e); },
  });
  enc.configure(cfg);
  self.postMessage({ type: 'ready', codec: cfg.codec, width, height, fps, bitrate });
}

function frame(msg) {
  const f = msg.frame;
  if (!enc) { try { f.close(); } catch (_) {} fail('Encoder is not ready'); return; }
  try {
    enc.encode(f, { keyFrame: !!msg.keyFrame });
  } catch (e) {
    try { f.close(); } catch (_) {}
    fail(e && e.message ? e.message : e);
    return;
  }
  f.close();
  self.postMessage({ type: 'ack', index: msg.index, queue: enc.encodeQueueSize });
}

async function finish(msg) {
  if (!enc || !cfg) { fail('Encoder is not ready'); return; }
  try { await enc.flush(); } catch (e) { fail(e && e.message ? e.message : e); return; }
  try { enc.close(); } catch (_) {}
  enc = null;
  try {
    const fps = cfg.framerate || 30;
    const duration = msg.duration || chunks.length / fps;
    const mp4 = muxMp4({ chunks, avcC: decoderConfig, width: cfg.width, height: cfg.height, fps, duration });
    const files = [{ name: 'video.mp4', data: mp4 }];
    if (msg.poster) files.push({ name: 'poster.jpg', data: new Uint8Array(msg.poster) });
    if (msg.info) files.push({ name: 'film-info.txt', data: str(msg.info) });
    const zip = makeZip(files);
    self.postMessage({
      type: 'done', video: mp4.buffer, zip: zip.buffer, bytes: mp4.length, zipBytes: zip.length,
      frames: chunks.length, codec: cfg.codec, duration, reordered,
    }, [mp4.buffer, zip.buffer]);
  } catch (e) {
    fail(e && e.message ? e.message : e);
  }
}

self.onmessage = (ev) => {
  const msg = ev.data;
  if (!msg || !msg.type) return;
  if (msg.type === 'init') init(msg).catch((e) => fail(e && e.message ? e.message : e));
  else if (msg.type === 'frame') frame(msg);
  else if (msg.type === 'finish') finish(msg).catch((e) => fail(e && e.message ? e.message : e));
  else if (msg.type === 'abort') { try { enc && enc.close(); } catch (_) {} enc = null; }
};
