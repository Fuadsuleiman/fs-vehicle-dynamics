// Trace a track from a picture (Simulation, Track): an event's course is often published only as a map. The
// picture is opened from this computer (it goes nowhere), two clicks on a known distance give its scale, and clicks
// along the middle of the track give the centreline in metres. The result is used as the Simulation's track or
// saved as a centreline CSV for the Lap time tab.
import { useEffect, useRef, useState } from 'preact/hooks';
import { api } from '../api';
import { ask, askPath, fullPath } from '../files';
import { Icon } from '../icons';
import { sim, simApi } from '../sim/simapi';
import { store, useStore } from '../store';
import '../trace.css';

type P = { x: number; y: number };                 // picture pixels

/** Length of a polyline of picture points, in pixels (closed: back to the first). */
export function pathLength(pts: P[], closed: boolean): number {
  let s = 0;
  for (let i = 1; i < pts.length; i++) s += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  if (closed && pts.length > 2) s += Math.hypot(pts[0].x - pts[pts.length - 1].x, pts[0].y - pts[pts.length - 1].y);
  return s;
}

/** The traced points in metres: from the first point, x to the right of the picture, y up. */
export function toMetres(pts: P[], mPerPx: number): number[][] {
  if (!pts.length) return [];
  const o = pts[0];
  return pts.map((p) => [Math.round((p.x - o.x) * mPerPx * 1000) / 1000, Math.round(-(p.y - o.y) * mPerPx * 1000) / 1000]);
}

export function TraceTrack() {
  const open = useStore((s) => s.traceDialog);
  const [img, setImg] = useState<{ url: string; w: number; h: number; name: string } | null>(null);
  const [mode, setMode] = useState<'scale' | 'trace'>('scale');
  const [ref, setRef] = useState<P[]>([]);            // the two ends of the known distance
  const [dist, setDist] = useState('');               // that distance, m
  const [pts, setPts] = useState<P[]>([]);
  const [closed, setClosed] = useState(true);
  const [width, setWidth] = useState('3.5');
  const [name, setName] = useState('');
  const [view, setView] = useState({ k: 1, x: 0, y: 0 });      // picture px -> screen px: s = p * k + (x, y)
  const [msg, setMsg] = useState('');
  const [err, setErr] = useState('');
  const host = useRef<HTMLDivElement>(null);
  const drag = useRef<{ x: number; y: number; vx: number; vy: number; moved: boolean; point: number | null } | null>(null);
  const fit = (w: number, h: number) => {
    const el = host.current;
    if (!el) return;
    const k = Math.min(el.clientWidth / w, el.clientHeight / h) * 0.96;
    setView({ k, x: (el.clientWidth - w * k) / 2, y: (el.clientHeight - h * k) / 2 });
  };
  useEffect(() => { if (open && img) fit(img.w, img.h); }, [open, img?.url]);
  useEffect(() => {
    if (!open) return;
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement;
      if (t && (t.tagName === 'INPUT' || t.tagName === 'SELECT')) return;
      if (e.key === 'Backspace' || ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z')) { e.preventDefault(); e.stopPropagation(); undo(); }
    };
    window.addEventListener('keydown', onKey, true);
    return () => window.removeEventListener('keydown', onKey, true);
  });
  if (!open) return null;
  const close = () => store.set({ traceDialog: false });
  const d = parseFloat(dist.replace(',', '.'));
  const refPx = ref.length === 2 ? Math.hypot(ref[1].x - ref[0].x, ref[1].y - ref[0].y) : 0;
  const mPerPx = refPx > 0 && isFinite(d) && d > 0 ? d / refPx : 0;
  const w = parseFloat(width.replace(',', '.'));
  const length = pathLength(pts, closed) * mPerPx;
  const ready = mPerPx > 0 && pts.length >= 3 && isFinite(w) && w >= 0.5 && w <= 60;
  const undo = () => { if (mode === 'scale') setRef((r) => r.slice(0, -1)); else setPts((p) => p.slice(0, -1)); };
  const load = (file: File | undefined) => {
    if (!file) return;
    setErr('');
    const rd = new FileReader();
    rd.onerror = () => setErr('The picture could not be read.');
    rd.onload = () => {
      const url = String(rd.result);
      const im = new Image();
      im.onerror = () => setErr('This file is not a picture the app can show (use a PNG or JPEG; a PDF page can be saved as a picture first).');
      im.onload = () => { setImg({ url, w: im.naturalWidth, h: im.naturalHeight, name: file.name }); setRef([]); setPts([]); setMode('scale'); setMsg('');
        if (!name) setName(file.name.replace(/\.[^.]+$/, '')); };
      im.src = url;
    };
    rd.readAsDataURL(file);
  };
  const toPic = (e: MouseEvent): P => {
    const r = host.current!.getBoundingClientRect();
    return { x: (e.clientX - r.left - view.x) / view.k, y: (e.clientY - r.top - view.y) / view.k };
  };
  const near = (p: P, list: P[]) => { const i = list.findIndex((q) => Math.hypot(q.x - p.x, q.y - p.y) * view.k < 9); return i < 0 ? null : i; };
  const down = (e: MouseEvent) => {
    if (!img) return;
    const p = toPic(e);
    drag.current = { x: e.clientX, y: e.clientY, vx: view.x, vy: view.y, moved: false, point: e.button === 0 ? near(p, mode === 'scale' ? ref : pts) : null };
  };
  const move = (e: MouseEvent) => {
    const g = drag.current;
    if (!g) return;
    if (Math.hypot(e.clientX - g.x, e.clientY - g.y) > 3) g.moved = true;
    if (!g.moved) return;
    if (g.point !== null) {                              // a point is dragged to a better place
      const p = toPic(e);
      if (mode === 'scale') setRef((r) => r.map((q, i) => (i === g.point ? p : q))); else setPts((r) => r.map((q, i) => (i === g.point ? p : q)));
    } else setView((v) => ({ ...v, x: g.vx + e.clientX - g.x, y: g.vy + e.clientY - g.y }));      // the picture is dragged
  };
  const up = (e: MouseEvent) => {
    const g = drag.current;
    drag.current = null;
    if (!g || g.moved || e.button !== 0 || !img) return;
    const p = toPic(e);
    if (p.x < 0 || p.y < 0 || p.x > img.w || p.y > img.h) return;
    if (mode === 'scale') setRef((r) => (r.length >= 2 ? [p] : [...r, p])); else setPts((r) => [...r, p]);
  };
  const wheel = (e: WheelEvent) => {
    if (!img) return;
    e.preventDefault();
    const r = host.current!.getBoundingClientRect();
    const cx = e.clientX - r.left, cy = e.clientY - r.top;
    setView((v) => { const k = Math.min(Math.max(v.k * (e.deltaY < 0 ? 1.15 : 1 / 1.15), 0.05), 40);
      return { k, x: cx - (cx - v.x) * (k / v.k), y: cy - (cy - v.y) * (k / v.k) }; });
  };
  const use = () => {
    const xy = toMetres(pts, mPerPx);
    if (closed) xy.push([...xy[0]]);
    sim.set({ drawing: xy });
    void simApi.track({ kind: 'points', xy, width_m: w, laps: 1, name: name || 'traced track' });
    store.set({ message: `Traced track in use: ${length.toFixed(0)} m, ${pts.length} points` });
    close();
  };
  const save = async () => {
    const path = await askPath('Save the traced track', 'Centreline file (.csv)', fullPath(`${(name || 'traced track').replace(/[^\w .-]+/g, '_')}.csv`), 'save', [{ name: 'CSV', extensions: ['csv'] }]);
    if (!path) return;
    setErr(''); setMsg('');
    const body = { path, xy: toMetres(pts, mPerPx), width_m: w, name: name || 'traced track', closed };
    try {
      let out: any;
      try { out = await api<any>('/api/sim/track_save', body); } catch (e: any) {
        if (!/already exist/.test(e.message) || !(await ask(e.message, 'Trace a track'))) throw e;
        out = await api<any>('/api/sim/track_save', { ...body, overwrite: true });
      }
      setMsg(`Saved: ${out.path} (${out.length_m.toFixed(0)} m${out.closed ? ', a closed course' : ''}). Lap time, CSV… opens it for the autocross or the endurance.`);
    } catch (e: any) { setErr(e.message || String(e)); }
  };
  const S = (p: P) => `${(p.x * view.k + view.x).toFixed(1)},${(p.y * view.k + view.y).toFixed(1)}`;
  const sx = (p: P) => p.x * view.k + view.x, sy = (p: P) => p.y * view.k + view.y;
  return <div class="stepwiz tracer" role="dialog" aria-modal="true" aria-label="Trace a track from a picture" data-testid="trace"
    onKeyDown={(e) => { if (e.key === 'Escape' && !document.querySelector('.backdrop')) { e.stopPropagation(); close(); } }}>
    <div class="sw-head">
      <span class="sw-title"><Icon name="route" size={15} />Trace a track from a picture</span>
      <span class="muted small tr-file">{img ? `${img.name}, ${img.w} × ${img.h} px` : 'The picture stays on this computer'}</span>
      <span class="sw-file" />
      <button class="btn" data-testid="trace-close" onClick={close}>Close</button>
    </div>
    <div class="sw-body">
      <section class="panel tr-side" aria-label="Steps">
        <div class="phead">Three steps</div>
        <div class="tr-steps">
          <div class="tr-step">
            <h3>1. The picture</h3>
            <p class="muted small">The course map of your event: a PNG or JPEG. From a PDF handbook, save the page as a picture first.</p>
            <label class="btn tr-pick"><Icon name="photo" size={14} />{img ? 'Another picture…' : 'Open a picture…'}
              <input type="file" accept="image/png,image/jpeg,image/webp,image/bmp,image/gif" data-testid="trace-file" onChange={(e) => load((e.target as HTMLInputElement).files?.[0])} /></label>
          </div>
          <div class={'tr-step' + (mode === 'scale' && img ? ' on' : '')}>
            <h3>2. Its scale</h3>
            <p class="muted small">Click the two ends of something whose length you know: a scale bar, a straight between two marked gates, the width of a pit lane.</p>
            <div class="tr-row"><button class="btn" aria-pressed={mode === 'scale'} disabled={!img} data-testid="trace-mode-scale" onClick={() => setMode('scale')}>Mark the distance</button>
              <label>is <input class="field num" data-testid="trace-distance" value={dist} placeholder="metres" inputMode="decimal" onInput={(e) => setDist((e.target as HTMLInputElement).value)} /> m</label></div>
            <div class="small" data-testid="trace-scale">{ref.length < 2 ? `${ref.length} of 2 ends marked` : mPerPx > 0 ? `1 pixel is ${(mPerPx * 1000).toFixed(1)} mm; the picture is ${(img!.w * mPerPx).toFixed(0)} m wide` : 'Type the distance in metres'}</div>
          </div>
          <div class={'tr-step' + (mode === 'trace' ? ' on' : '')}>
            <h3>3. The track</h3>
            <p class="muted small">Click along the middle of the track in the direction it is driven, closer together in the corners. Drag a point to move it; Backspace takes the last one back.</p>
            <div class="tr-row"><button class="btn" aria-pressed={mode === 'trace'} disabled={!img || mPerPx <= 0} data-testid="trace-mode-trace" onClick={() => setMode('trace')}>Trace the centreline</button>
              <button class="btn" disabled={!pts.length} data-testid="trace-undo" onClick={() => setPts((p) => p.slice(0, -1))}>Undo a point</button>
              <button class="btn link" disabled={!pts.length} onClick={() => setPts([])}>clear</button></div>
            <label class="chk"><input type="checkbox" checked={closed} data-testid="trace-closed" onChange={(e) => setClosed((e.target as HTMLInputElement).checked)} />A closed course: the last point joins the first</label>
            <div class="tr-row"><label>Track width <input class="field num" data-testid="trace-width" value={width} inputMode="decimal" onInput={(e) => setWidth((e.target as HTMLInputElement).value)} /> m</label>
              <label>Name <input class="field" data-testid="trace-name" value={name} placeholder="FS UK sprint 2027" onInput={(e) => setName((e.target as HTMLInputElement).value)} /></label></div>
            <div class="small num" data-testid="trace-length">{pts.length} points{mPerPx > 0 && pts.length > 1 ? `, ${length.toFixed(0)} m${closed ? ' around' : ' long'}` : ''}</div>
          </div>
          {err && <div class="err" role="alert" data-testid="trace-error">{err}</div>}
          {msg && <div class="small tr-msg" role="status" data-testid="trace-message">{msg}</div>}
          <div class="tr-actions">
            <button class="btn primary" disabled={!ready} data-testid="trace-use" onClick={use}><Icon name="check" size={14} />Use it in the Simulation</button>
            <button class="btn" disabled={!ready} data-testid="trace-save" onClick={() => void save()}><Icon name="device-floppy" size={14} />Save as CSV…</button>
          </div>
          <p class="muted small">A traced track is as good as the picture, its scale and your clicks. Check the length against the one the event states.</p>
        </div>
      </section>
      <section class="panel tr-view" aria-label="The picture">
        <div class="tr-host" ref={host} data-testid="trace-canvas" onMouseDown={down} onMouseMove={move} onMouseUp={up} onMouseLeave={() => { drag.current = null; }} onWheel={wheel}
          onContextMenu={(e) => e.preventDefault()}>
          {!img && <div class="invite"><span class="invite-icon"><Icon name="photo" size={22} stroke={1.5} /></span>
            <h3>Open the picture of a course map</h3><p>Then mark a known distance on it and click along the track.</p></div>}
          {img && <img src={img.url} alt="" draggable={false} style={{ transform: `translate(${view.x}px, ${view.y}px) scale(${view.k})`, width: `${img.w}px`, height: `${img.h}px` }} />}
          {img && <svg class="tr-over" aria-hidden="true">
            {ref.length === 2 && <line x1={sx(ref[0])} y1={sy(ref[0])} x2={sx(ref[1])} y2={sy(ref[1])} class="tr-ref" />}
            {ref.map((p) => <circle cx={sx(p)} cy={sy(p)} r={5} class="tr-refpt" />)}
            {ref.length === 2 && mPerPx > 0 && <text x={(sx(ref[0]) + sx(ref[1])) / 2} y={(sy(ref[0]) + sy(ref[1])) / 2 + 18} text-anchor="middle" class="tr-reflabel">{d} m</text>}
            {pts.length > 1 && <polyline points={[...pts, ...(closed && pts.length > 2 ? [pts[0]] : [])].map(S).join(' ')} class="tr-line" />}
            {pts.map((p, i) => <circle cx={sx(p)} cy={sy(p)} r={i === 0 ? 6 : 4} class={'tr-pt' + (i === 0 ? ' first' : '')} />)}
          </svg>}
        </div>
        {img && <div class="tr-foot small muted"><span>Wheel: zoom. Drag: move the picture.</span>
          <button class="btn link" onClick={() => fit(img.w, img.h)}>Fit</button></div>}
      </section>
    </div>
  </div>;
}
