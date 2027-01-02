// A small SVG line chart for the result panels (Steering, Setup lab, Quick lap): a few series over a numeric x,
// theme colours from the CSS variables, an optional cursor line. Deliberately plain: axes, ticks, lines, a legend.
import type { JSX } from 'preact';

export type Series = { name: string; color: string; xs: number[]; ys: (number | null)[]; dash?: boolean; width?: number; dots?: boolean };

function ticks(lo: number, hi: number, n: number): number[] {
  if (!(hi > lo)) return [lo];
  const raw = (hi - lo) / Math.max(n, 1);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * p).find((s) => s >= raw) ?? raw;
  const out: number[] = [];
  for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + step * 1e-9; v += step) out.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  return out;
}

const tickText = (v: number, step: number) => {
  const d = step >= 1 ? 0 : step >= 0.1 ? 1 : step >= 0.01 ? 2 : 3;
  return v.toFixed(d);
};

export function Chart(p: { series: Series[]; width: number; height: number; xLabel: string; yLabel: string; title?: string;
  cursor?: number | null; xMin?: number; xMax?: number; yMin?: number; yMax?: number; zero?: boolean; testid?: string;
  legend?: boolean; equal?: boolean }): JSX.Element {
  const W = p.width, H = p.height;
  const m = { l: 44, r: 10, t: p.title ? 18 : 8, b: 30 };
  const pts = p.series.flatMap((s) => s.xs.map((x, i) => [x, s.ys[i]] as [number, number | null]).filter((q) => q[1] !== null && isFinite(q[1] as number) && isFinite(q[0])));
  let x0 = p.xMin ?? Math.min(...pts.map((q) => q[0])), x1 = p.xMax ?? Math.max(...pts.map((q) => q[0]));
  let y0 = p.yMin ?? Math.min(...pts.map((q) => q[1] as number)), y1 = p.yMax ?? Math.max(...pts.map((q) => q[1] as number));
  if (!pts.length) { x0 = 0; x1 = 1; y0 = 0; y1 = 1; }
  if (p.zero) { y0 = Math.min(y0, 0); y1 = Math.max(y1, 0); }
  if (!(x1 > x0)) { x1 = x0 + 1; }
  if (!(y1 > y0)) { const c = y0; y0 = c - 1; y1 = c + 1; }
  const padY = (y1 - y0) * 0.06;
  if (p.yMin === undefined) y0 -= padY;
  if (p.yMax === undefined) y1 += padY;
  const iw = W - m.l - m.r, ih = H - m.t - m.b;
  if (p.equal) {                                       // one scale on both axes (a g-g diagram)
    const s = Math.max((x1 - x0) / iw, (y1 - y0) / ih);
    const cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
    x0 = cx - 0.5 * s * iw; x1 = cx + 0.5 * s * iw; y0 = cy - 0.5 * s * ih; y1 = cy + 0.5 * s * ih;
  }
  const X = (x: number) => m.l + (x - x0) / (x1 - x0) * iw;
  const Y = (y: number) => m.t + ih - (y - y0) / (y1 - y0) * ih;
  const xt = ticks(x0, x1, Math.max(2, Math.floor(iw / 60))), yt = ticks(y0, y1, Math.max(2, Math.floor(ih / 26)));
  const xs = xt.length > 1 ? xt[1] - xt[0] : 1, ys = yt.length > 1 ? yt[1] - yt[0] : 1;
  const path = (s: Series) => {
    let d = '', pen = false;
    s.xs.forEach((x, i) => {
      const y = s.ys[i];
      if (y === null || !isFinite(y) || !isFinite(x)) { pen = false; return; }
      d += `${pen ? 'L' : 'M'}${X(x).toFixed(1)},${Y(y).toFixed(1)}`;
      pen = true;
    });
    return d;
  };
  return <svg class="chart" width={W} height={H} viewBox={`0 0 ${W} ${H}`} role="img" aria-label={p.title ?? `${p.yLabel} against ${p.xLabel}`} data-testid={p.testid}>
    {p.title && <text x={m.l} y={12} class="ct">{p.title}</text>}
    {yt.map((v) => <g><line x1={m.l} x2={W - m.r} y1={Y(v)} y2={Y(v)} class={v === 0 ? 'cz' : 'cg'} /><text x={m.l - 5} y={Y(v) + 3.5} class="cl" text-anchor="end">{tickText(v, ys)}</text></g>)}
    {xt.map((v) => <g><line x1={X(v)} x2={X(v)} y1={m.t} y2={m.t + ih} class={v === 0 && p.equal ? 'cz' : 'cg'} /><text x={X(v)} y={m.t + ih + 13} class="cl" text-anchor="middle">{tickText(v, xs)}</text></g>)}
    <rect x={m.l} y={m.t} width={iw} height={ih} class="cf" />
    {p.series.map((s) => s.dots
      ? <g fill={s.color}>{s.xs.map((x, i) => { const y = s.ys[i]; return y === null || !isFinite(y) || !isFinite(x) ? null : <circle cx={X(x).toFixed(1)} cy={Y(y).toFixed(1)} r={s.width ?? 1.2} />; })}</g>
      : <path d={path(s)} fill="none" stroke={s.color} stroke-width={s.width ?? 1.8} stroke-dasharray={s.dash ? '5 4' : undefined} stroke-linejoin="round" />)}
    {p.cursor !== undefined && p.cursor !== null && isFinite(p.cursor) && p.cursor >= x0 && p.cursor <= x1 &&
      <line x1={X(p.cursor)} x2={X(p.cursor)} y1={m.t} y2={m.t + ih} class="cc" />}
    <text x={m.l + iw / 2} y={H - 3} class="ca" text-anchor="middle">{p.xLabel}</text>
    <text x={11} y={m.t + ih / 2} class="ca" text-anchor="middle" transform={`rotate(-90 11 ${m.t + ih / 2})`}>{p.yLabel}</text>
    {p.legend !== false && p.series.length > 1 && <g>{p.series.filter((s) => s.name).map((s, i) => <g transform={`translate(${m.l + 8 + i * Math.min(150, (iw - 10) / Math.max(1, p.series.filter((q) => q.name).length))}, ${m.t + 9})`}>
      <line x1={0} x2={16} y1={0} y2={0} stroke={s.color} stroke-width={2} stroke-dasharray={s.dash ? '5 4' : undefined} /><text x={20} y={3.5} class="cl">{s.name}</text></g>)}</g>}
  </svg>;
}
