import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { useEffect, useRef } from 'preact/hooks';
import { useCmp } from '../compare';
import { kin, type Table } from '../kin';
import { AXLE_OF, store, useStore, fmt } from '../store';

const PLOTS = [
  { key: 'camber_deg', title: 'Camber', unit: 'deg', color: '--link-lower', d: 3 },
  { key: 'toe_deg', title: 'Toe, positive in', unit: 'deg', color: '--link-tierod', d: 3 },
  { key: 'krc_z_mm', title: 'Roll-centre height', unit: 'mm', color: '--roll-centre', d: 2 },
  { key: 'motion_ratio', title: 'Motion ratio', unit: '-', color: '--link-rod', d: 4 },
] as const;

// uPlot 1.6.31 draws axis text in canvas pixels: scale the font by the device pixel ratio
const FONT = () => `${(10.5 * devicePixelRatio).toFixed(1)}px "Source Sans 3", "Segoe UI", sans-serif`;
const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

/** Camber, toe, roll-centre height and motion ratio against bump for the active corner (engine sweep rows), with
 *  a cursor that follows the drag. */
export function Plots() {
  const hosts = useRef<(HTMLDivElement | null)[]>([]);
  const vals = useRef<(HTMLDivElement | null)[]>([]);
  const plots = useRef<(uPlot | null)[]>([]);
  const model = useStore((s) => s.model);
  const active = useStore((s) => s.active);
  const rack = useStore((s) => s.rack);
  const ready = useStore((s) => s.tablesReady);
  const theme = useStore((s) => s.theme);
  const systemDark = useStore((s) => s.systemDark);
  const cmpDiff = useCmp((s) => s.diff);

  const tables = (): { t: Table | undefined; rc: Table | undefined } => {
    if (!model) return { t: undefined, rc: undefined };
    const ax = AXLE_OF[active];
    return { t: kin.peek('bump', ax, kin.templateRack(active)), rc: kin.peek('bump', ax, 0) };
  };

  const cursor = () => {
    const s = store.get();
    const b = s.bump[s.active];
    const ro = s.readouts[s.active] ?? {};
    plots.current.forEach((u, i) => {
      if (!u) return;
      (u as any)._cur = { x: b, y: ro[PLOTS[i].key] };
      u.redraw(false, false);
      const el = vals.current[i];
      if (el) el.textContent = `${fmt(b, 2)} mm, ${fmt(ro[PLOTS[i].key] as number, PLOTS[i].d)}${PLOTS[i].unit === '-' ? '' : ' ' + PLOTS[i].unit}`;
    });
  };

  useEffect(() => {
    plots.current.forEach((u) => u?.destroy());
    plots.current = [];
    const { t, rc } = tables();
    if (!t) return;
    const xs = Array.from(t.x);
    const grid = css('--border-subtle'), axisC = css('--text-2'), acc = css('--accent'), surf = css('--surface');
    PLOTS.forEach((p, i) => {
      const host = hosts.current[i];
      if (!host) return;
      const src = p.key === 'krc_z_mm' ? rc : t;
      const ys = src ? Array.from(src.cols[p.key] ?? [], (v) => (isFinite(v) ? v : null)) : xs.map(() => null);
      const xx = src ? Array.from(src.x) : xs;
      // the compared design (B): its engine bump sweep at rack 0, on A's x grid (linear between its rows)
      const cb = cmpDiff?.curves.b[AXLE_OF[active]];
      const bx = cb?.bump_mm ?? [], by = cb?.[p.key] ?? [];
      const yb = cb ? xx.map((x) => {
        for (let k = 0; k + 1 < bx.length; k++) {
          const x0 = bx[k], x1 = bx[k + 1], y0 = by[k], y1 = by[k + 1];
          if (x0 === null || x1 === null || y0 === null || y1 === null || y0 === undefined || y1 === undefined) continue;
          if (x >= x0 - 1e-9 && x <= x1 + 1e-9) return y0 + (y1 - y0) * (x - x0) / ((x1 - x0) || 1);
        }
        return null;
      }) : null;
      const w = Math.max(120, host.clientWidth), h = Math.max(90, host.clientHeight);
      const u = new uPlot({
        width: w, height: h, legend: { show: false }, cursor: { show: false },
        scales: { x: { time: false } },
        axes: [
          { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, splits: (u: uPlot) => { const a = u.scales.x.min ?? -30, b = u.scales.x.max ?? 30; return [a, a / 2, 0, b / 2, b]; }, label: 'Bump (mm)', labelSize: 14, size: 34, font: FONT(), labelFont: FONT() },
          { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, label: p.unit === '-' ? '' : p.unit, labelSize: 14, size: 48, font: FONT(), labelFont: FONT() },
        ],
        series: [{}, { stroke: css(p.color), width: 1.8, spanGaps: false, points: { show: false } },
          ...(yb ? [{ stroke: css('--compare'), width: 1.6, dash: [6, 4], spanGaps: false, points: { show: false } }] : [])],
        hooks: {
          draw: [(u) => {
            const c = (u as any)._cur as { x: number; y: number | null } | undefined;
            if (!c || !isFinite(c.x)) return;
            const ctx = u.ctx, dpr = devicePixelRatio;
            const X = u.valToPos(c.x, 'x', true);
            ctx.save();
            ctx.strokeStyle = acc; ctx.lineWidth = dpr; ctx.setLineDash([3 * dpr, 2 * dpr]);
            ctx.beginPath(); ctx.moveTo(X, u.bbox.top); ctx.lineTo(X, u.bbox.top + u.bbox.height); ctx.stroke();
            if (c.y !== null && c.y !== undefined && isFinite(c.y)) {
              const Y = u.valToPos(c.y, 'y', true);
              ctx.setLineDash([]); ctx.fillStyle = surf; ctx.lineWidth = 1.4 * dpr;
              ctx.fillRect(X - 3 * dpr, Y - 3 * dpr, 6 * dpr, 6 * dpr); ctx.strokeRect(X - 3 * dpr, Y - 3 * dpr, 6 * dpr, 6 * dpr);
            }
            ctx.restore();
          }],
        },
      }, (yb ? [xx, ys, yb] : [xx, ys]) as any, host);
      plots.current[i] = u;
    });
    cursor();
    const ro = new ResizeObserver(() => plots.current.forEach((u, i) => { const hst = hosts.current[i]; if (u && hst) u.setSize({ width: Math.max(120, hst.clientWidth), height: Math.max(90, hst.clientHeight) }); }));
    hosts.current.forEach((h) => h && ro.observe(h));
    return () => ro.disconnect();
  }, [model, active, rack, ready, theme, systemDark, cmpDiff]);

  useEffect(() => {
    kin.cursorListeners.add(cursor);
    return () => { kin.cursorListeners.delete(cursor); };
  }, []);
  useEffect(() => { cursor(); });

  const { t, rc } = tables();
  return <div class="plots" data-testid="plots">
    {PLOTS.map((p, i) => <div class="plot">
      <div class="pt">{p.title}{p.key === 'krc_z_mm' && rack !== 0 ? ', at rack 0' : ''}{p.key === 'toe_deg' && model?.axles[AXLE_OF[active]]?.assumed
        ? (model.axles[AXLE_OF[active]].assumed!.state === 'assumed'
          ? <span class="muted" data-testid="plot-toe-assumed" title={`Steering assumed (not designed yet): bump steer zero by construction, not measured. ${model.axles[AXLE_OF[active]].assumed!.note}`}> (assumed)</span>
          : <span class="vwarn" data-testid="plot-toe-assumed" title={model.axles[AXLE_OF[active]].assumed!.note}> (assumed steering moved: measured)</span>) : ''}
        {cmpDiff && <span class="cmplegend" data-testid={`plot-legend-${p.key}`}><span class="sw a" />A {cmpDiff.a.name}<span class="sw b" />B {cmpDiff.b.name}{rack !== 0 ? ', at rack 0' : ''}</span>}</div>
      <div class="pv num" ref={(el) => { vals.current[i] = el; }} data-testid={`plot-value-${p.key}`} />
      <div class="host" ref={(el) => { hosts.current[i] = el; }} />
      {!t && i === 0 && <div class="empty" style={{ position: 'absolute', top: '30px' }}>{model ? 'Precomputing the bump sweep…' : ''}</div>}
      {p.key === 'krc_z_mm' && !rc && t && <div class="empty" style={{ position: 'absolute', top: '30px' }}>Needs the rack 0 sweep</div>}
    </div>)}
  </div>;
}
