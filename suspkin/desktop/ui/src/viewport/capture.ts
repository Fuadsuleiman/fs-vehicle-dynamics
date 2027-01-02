// Video of the 3D canvas at a fixed frame rate, independent of how fast the machine renders: each frame is drawn,
// then encoded with WebCodecs (VideoEncoder) under the timestamp i / fps, and the chunks are written into a WebM
// file by the small muxer below. Without WebCodecs (some desktop webviews) MediaRecorder on captureStream(0) with
// one requestFrame per drawn frame is the fallback; its timing then follows the wall clock.

// ------------------------------------------------------------------ minimal WebM (Matroska) writer
// Bytes are kept in typed arrays and joined once. Building them as lists of numbers passed to push(...) failed with
// "Maximum call stack size exceeded" as soon as one encoded frame was larger than a call can take arguments (about
// a hundred kilobytes: any key frame of a large window), and held the page for seconds on a long sweep.
type Bytes = ArrayLike<number>;
function cat(parts: Bytes[]): Uint8Array {
  let n = 0;
  for (const p of parts) n += p.length;
  const out = new Uint8Array(n);
  let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
}
function vint(n: number): number[] {               // EBML data size, 8 bytes (simple and always large enough)
  const b = [0x01];
  for (let i = 6; i >= 0; i--) b.push(Math.floor(n / Math.pow(256, i)) & 0xff);
  return b;
}
function uint(v: number): number[] {
  const out: number[] = [];
  do { out.unshift(v & 0xff); v = Math.floor(v / 256); } while (v > 0);
  return out;
}
/** One EBML element: its id, the size of its data, the data (given in parts). */
function el(id: number[], data: Bytes[]): Uint8Array {
  let n = 0;
  for (const d of data) n += d.length;
  return cat([id, vint(n), ...data.length > 64 ? [cat(data)] : data]);
}
function f64(v: number): Uint8Array {
  const b = new Uint8Array(8);
  new DataView(b.buffer).setFloat64(0, v);
  return b;
}
const str = (s: string) => new TextEncoder().encode(s);

export type EncodedFrame = { data: Uint8Array; key: boolean; timestampUs: number };

/** A WebM file of one video track (VP8 or VP9) from encoded frames with their timestamps (microseconds). */
export function webm(frames: EncodedFrame[], codec: 'V_VP8' | 'V_VP9', width: number, height: number, durationMs: number): Blob {
  const ebml = el([0x1a, 0x45, 0xdf, 0xa3], [
    el([0x42, 0x86], [[1]]), el([0x42, 0xf7], [[1]]), el([0x42, 0xf2], [[4]]), el([0x42, 0xf3], [[8]]),
    el([0x42, 0x82], [str('webm')]), el([0x42, 0x87], [[4]]), el([0x42, 0x85], [[2]])]);
  const info = el([0x15, 0x49, 0xa9, 0x66], [
    el([0x2a, 0xd7, 0xb1], [uint(1_000_000)]),                        // timecode scale: 1 ms
    el([0x44, 0x89], [f64(durationMs)]), el([0x4d, 0x80], [str('suspkin')]), el([0x57, 0x41], [str('suspkin')])]);
  const tracks = el([0x16, 0x54, 0xae, 0x6b], [el([0xae], [
    el([0xd7], [[1]]), el([0x73, 0xc5], [[1]]), el([0x83], [[1]]), el([0x86], [str(codec)]),
    el([0xe0], [el([0xb0], [uint(width)]), el([0xba], [uint(height)])])])]);
  const clusters: Uint8Array[] = [];
  let i = 0;
  while (i < frames.length) {
    const t0 = Math.round(frames[i].timestampUs / 1000);
    const blocks: Uint8Array[] = [];
    while (i < frames.length && Math.round(frames[i].timestampUs / 1000) - t0 < 30_000 && (blocks.length === 0 || !frames[i].key)) {
      const f = frames[i];
      const rel = Math.round(f.timestampUs / 1000) - t0;
      blocks.push(el([0xa3], [[0x81, (rel >> 8) & 0xff, rel & 0xff, f.key ? 0x80 : 0x00], f.data]));
      i++;
    }
    clusters.push(el([0x1f, 0x43, 0xb6, 0x75], [el([0xe7], [uint(t0)]), ...blocks]));
  }
  const segment = el([0x18, 0x53, 0x80, 0x67], [info, tracks, ...clusters]);
  return new Blob([ebml, segment], { type: 'video/webm' });
}

// ------------------------------------------------------------------ fixed-rate recorder
export type FixedRecorder = { frame: () => Promise<void>; finish: () => Promise<Blob>; method: string; frames: number };

/** A recorder of ``canvas`` at ``fps``: call ``frame()`` after each drawn frame; ``finish()`` gives the WebM. */
export async function fixedRateRecorder(canvas: HTMLCanvasElement, fps = 30): Promise<FixedRecorder> {
  const w = canvas.width - (canvas.width % 2), h = canvas.height - (canvas.height % 2);
  const VE = (window as any).VideoEncoder, VF = (window as any).VideoFrame;
  if (VE && VF) {
    for (const [codec, id] of [['vp8', 'V_VP8'], ['vp09.00.10.08', 'V_VP9']] as const) {
      const cfg = { codec, width: w, height: h, bitrate: 8_000_000, framerate: fps };
      const ok = await VE.isConfigSupported(cfg).then((r: any) => r.supported).catch(() => false);
      if (!ok) continue;
      const chunks: EncodedFrame[] = [];
      let err: any = null;
      const enc = new VE({
        output: (c: any) => { const d = new Uint8Array(c.byteLength); c.copyTo(d); chunks.push({ data: d, key: c.type === 'key', timestampUs: c.timestamp }); },
        error: (e: any) => { err = e; },
      });
      enc.configure(cfg);
      let n = 0;
      const rec: FixedRecorder = {
        method: `WebCodecs ${codec}`, frames: 0,
        async frame() {
          const f = new VF(canvas, { timestamp: Math.round(n * 1e6 / fps), duration: Math.round(1e6 / fps) });
          enc.encode(f, { keyFrame: n % (fps * 2) === 0 });
          f.close();
          n++; rec.frames = n;
          if (enc.encodeQueueSize > 4) await new Promise((r) => setTimeout(r, 0));
        },
        async finish() {
          await enc.flush();
          enc.close();
          if (err) throw err;
          return webm(chunks, id, w, h, n * 1000 / fps);
        },
      };
      return rec;
    }
  }
  // fallback: MediaRecorder, one requested frame per drawn frame (wall-clock timestamps)
  const stream = (canvas as any).captureStream(0) as MediaStream;
  const track = stream.getVideoTracks()[0] as any;
  const mime = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'].find((m) => MediaRecorder.isTypeSupported(m)) ?? 'video/webm';
  const mr = new MediaRecorder(stream, { mimeType: mime, videoBitsPerSecond: 8_000_000 });
  const parts: Blob[] = [];
  mr.ondataavailable = (e) => { if (e.data.size) parts.push(e.data); };
  const stopped = new Promise<void>((r) => { mr.onstop = () => r(); });
  mr.start();
  let n = 0;
  const rec: FixedRecorder = {
    method: 'MediaRecorder (wall-clock timing)', frames: 0,
    async frame() { track.requestFrame?.(); n++; rec.frames = n; await new Promise((r) => setTimeout(r, 1000 / fps)); },
    async finish() { mr.stop(); await stopped; stream.getTracks().forEach((t) => t.stop()); return new Blob(parts, { type: 'video/webm' }); },
  };
  return rec;
}
