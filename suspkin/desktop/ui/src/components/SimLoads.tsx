// Loads view of the Simulation tab: the link and pickup loads over the selected run (peak table, the member channels
// against time, the FEA and rainflow exports) and the force colouring of the replay's links. Data: sim/loadsapi.ts.
import uPlot from 'uplot';
import type { ComponentChildren } from 'preact';
import { useEffect, useRef, useState } from 'preact/hooks';
import { fmt, useStore } from '../store';
import { forceGradient } from '../viewport/forces';
import { colourLinks, forceScale, loads, loadsApi, valueAt, type LoadsState, type Peak, type PeakRow } from '../sim/loadsapi';
import { sim } from '../sim/simapi';
import { replayApi, useSim } from './Simulation';

export function useLoads<T>(sel: (s: LoadsState) => T): T {
  const [v, setV] = useState(() => sel(loads.get()));
  useEffect(() => { const l = () => { const n = sel(loads.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = loads.sub(l); l(); return un; }, []);
  return v;
}

const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const FONT = () => `${(10.5 * devicePixelRatio).toFixed(1)}px "Source Sans 3", "Segoe UI", sans-serif`;
const CORNERS = ['FL', 'FR', 'RL', 'RR'];
const sci = (v: number | null | undefined) => (v === null || v === undefined || !isFinite(v) ? '-' : v.toExponential(1));
/** member -> (colour token, dashed) for the plot; the link-family colours of DESIGN.md */
const STYLE: Record<string, [string, boolean]> = {
  lower_wishbone_front_leg: ['--link-lower', false], lower_wishbone_rear_leg: ['--link-lower', true],
  upper_wishbone_front_leg: ['--link-upper', false], upper_wishbone_rear_leg: ['--link-upper', true],
  tie_rod: ['--link-tierod', false], toe_link: ['--link-tierod', false], pushrod: ['--link-rod', false], pullrod: ['--link-rod', false],
  spring_damper: ['--link-rod', true], arb_drop_link: ['--roll-centre', false],
};

// keep the replay's links coloured as the replay moves, when the loads or the run change (wired once, on first
// render: this module and Simulation.tsx import each other)
let wired = false;
let lastReplay: any = null;
function wire() {
  if (wired) return;
  wired = true;
  replayApi.listeners.add((t) => colourLinks(replayApi.view, t));
  loads.sub(() => colourLinks(replayApi.view, sim.get().t));
  sim.sub(() => { const r = sim.get().replay; if (r !== lastReplay) { lastReplay = r; queueMicrotask(() => colourLinks(replayApi.view, sim.get().t)); } });
}

/** The bottom area: the channel plots or the Loads view, by a segmented switch. */
export function BottomViews(p: { plots: ComponentChildren }) {
  const view = useLoads((s) => s.view);
  wire();
  return <div class="bviews">
    <div class="seg bvswitch" role="tablist" aria-label="Bottom view">
      <button class="btn" role="tab" aria-pressed={view === 'channels'} aria-selected={view === 'channels'} data-testid="sim-view-channels"
        onClick={() => loads.set({ view: 'channels' })}>Channels</button>
      <button class="btn" role="tab" aria-pressed={view === 'loads'} aria-selected={view === 'loads'} data-testid="sim-view-loads"
        onClick={() => loads.set({ view: 'loads' })}>Loads</button>
    </div>
    {view === 'channels' ? p.plots : <LoadsView />}
  </div>;
}

function PeakCell(p: { pk: Peak | null | undefined; testid: string }) {
  const pk = p.pk;
  if (!pk) return <td class="num muted">-</td>;
  return <td class="num">
    <button class="linkbtn pk" data-testid={p.testid} title={`${pk.load_case}. Jump the replay to ${fmt(pk.t, 2)} s`}
      onClick={() => { sim.set({ playing: false }); replayApi.setT(pk.t); }}>
      <span class="v">{fmt(pk.value_N, 0)}</span><span class="at">{fmt(pk.t, 2)} s, {fmt(pk.distance_m, 1)} m</span>
    </button>
    <div class="lc small muted" title={pk.load_case}>{pk.load_case}{pk.near_toggle ? ', near toggle' : ''}</div>
  </td>;
}

function MemberPlot(p: { rows: PeakRow[] }) {
  const host = useRef<HTMLDivElement>(null);
  const val = useRef<HTMLDivElement>(null);
  const plot = useRef<uPlot | null>(null);
  const T = useLoads((s) => s.t);
  const ch = useLoads((s) => s.ch);
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  const keys = p.rows.map((r) => r.channel).filter((k) => ch[k]);
  const draw = () => {
    const u = plot.current;
    if (!u) return;
    (u as any)._cur = sim.get().t;
    u.redraw(false, false);
    if (val.current) val.current.textContent = keys.map((k) => fmt(valueAt(k, sim.get().t), 0)).join(', ') + ' N';
  };
  useEffect(() => {
    plot.current?.destroy();
    plot.current = null;
    const h = host.current;
    if (!h || !T.length || !keys.length) return;
    const grid = css('--border-subtle'), axisC = css('--text-2'), acc = css('--accent');
    const series: any[] = [{}];
    for (const r of p.rows) {
      if (!ch[r.channel]) continue;
      const [c, dash] = STYLE[r.item] ?? ['--text-muted', false];
      series.push({ stroke: css(c), width: 1.5, dash: dash ? [5, 3] : undefined, points: { show: false }, label: r.label });
    }
    const u = new uPlot({
      width: Math.max(200, h.clientWidth), height: Math.max(90, h.clientHeight), legend: { show: false }, cursor: { show: false },
      scales: { x: { time: false } },
      axes: [{ stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, size: 28, font: FONT() },
        { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, size: 50, font: FONT() }],
      series,
      hooks: { draw: [(uu) => {
        const x = (uu as any)._cur as number;
        if (x === undefined || !isFinite(x)) return;
        const ctx = uu.ctx, X = uu.valToPos(x, 'x', true), dpr = devicePixelRatio;
        ctx.save(); ctx.strokeStyle = acc; ctx.lineWidth = dpr; ctx.setLineDash([3 * dpr, 2 * dpr]);
        ctx.beginPath(); ctx.moveTo(X, uu.bbox.top); ctx.lineTo(X, uu.bbox.top + uu.bbox.height); ctx.stroke(); ctx.restore();
      }] },
    }, [T, ...keys.map((k) => ch[k])] as any, h);
    u.over.addEventListener('click', (e: MouseEvent) => { sim.set({ playing: false }); replayApi.setT(u.posToVal(e.offsetX, 'x')); });
    plot.current = u;
    draw();
    const ro = new ResizeObserver(() => u.setSize({ width: Math.max(200, h.clientWidth), height: Math.max(90, h.clientHeight) }));
    ro.observe(h);
    return () => { ro.disconnect(); u.destroy(); plot.current = null; };
  }, [T, ch, keys.join(','), theme, sysDark]);
  useEffect(() => { replayApi.listeners.add(draw); return () => { replayApi.listeners.delete(draw); }; });
  return <div class="lplot" data-testid="loads-plot">
    <div class="lkey small">{p.rows.filter((r) => ch[r.channel]).map((r) => { const [c, dash] = STYLE[r.item] ?? ['--text-muted', false];
      return <span><span class={'sw' + (dash ? ' dash' : '')} style={{ borderColor: `var(${c})` }} />{r.label}</span>; })}</div>
    <div class="pv num" ref={val} />
    <div class="host" ref={host} />
  </div>;
}

function LoadsView() {
  const doc = useLoads((s) => s.doc);
  const corner = useLoads((s) => s.corner);
  const busy = useLoads((s) => s.loading);
  const err = useLoads((s) => s.error);
  const colour = useLoads((s) => s.colour);
  const selected = useSim((s) => s.selected);
  const theme = useStore((s) => s.theme);
  useEffect(() => { colourLinks(replayApi.view, sim.get().t); }, [theme]);
  const head = <div class="phead">Link loads{doc?.available ? <span class="muted small" style={{ fontWeight: 400 }}>
    tension +, N; exact engine solves at the peaks</span> : null}</div>;
  if (!selected) return <section class="panel simloads" data-testid="sim-loads">{head}<div class="empty">No run selected.</div></section>;
  if (busy || !doc) return <section class="panel simloads" data-testid="sim-loads">{head}<div class="empty">{err || 'Loading the link loads…'}</div></section>;
  if (!doc.available) return <section class="panel simloads" data-testid="sim-loads">{head}<div class="empty" data-testid="sim-loads-missing">{doc.message}</div></section>;
  const rows = doc.peaks.filter((r) => r.corner === corner);
  const members = rows.filter((r) => r.kind === 'member');
  const pickups = rows.filter((r) => r.kind === 'pickup');
  const c = doc.checks ?? {};
  return <section class="panel simloads" data-testid="sim-loads">
    {head}
    <div class="ltools">
      <div class="seg" role="group" aria-label="Corner">{CORNERS.map((cn) =>
        <button class="btn" aria-pressed={cn === corner} data-testid={`loads-corner-${cn}`} onClick={() => loads.set({ corner: cn })}>{cn}</button>)}</div>
      <label class="small"><input type="checkbox" checked={colour} data-testid="loads-colour" onChange={(e) => loads.set({ colour: (e.target as HTMLInputElement).checked })} /> Colour links by force</label>
      <span class="grow" />
      <button class="btn" data-testid="loads-export-fea" title={`The ${doc.instants.length} peak instants as FEA load cases, in the loads CSV format`}
        onClick={() => void loadsApi.download('fea')}>FEA load cases</button>
      <button class="btn" data-testid="loads-export-rainflow" title="Rainflow cycle histograms per member (ASTM E1049)"
        onClick={() => void loadsApi.download('rainflow')}>Rainflow histograms</button>
    </div>
    <div class="lbody">
      <div class="ltable simscroll">
        <table class="dtable ptable" data-testid="loads-peaks">
          <thead><tr><th>Member</th><th>Max tension</th><th>Max compression</th></tr></thead>
          <tbody>
            {members.map((r) => <tr data-testid="loads-peak-row"><td>{r.label}</td>
              <PeakCell pk={r.tension} testid={`peak-${r.item}-tension`} /><PeakCell pk={r.compression} testid={`peak-${r.item}-compression`} /></tr>)}
            <tr class="sec"><td colSpan={3}>Chassis pickups (largest force)</td></tr>
            {pickups.map((r) => <tr><td>{r.label}</td><PeakCell pk={r.magnitude} testid={`peak-${r.item}-magnitude`} /><td /></tr>)}
          </tbody>
        </table>
        <div class="small muted lchecks" data-testid="loads-checks">Upright equilibrium closes to {sci(c.upright_force_residual_max)} (force) and
          {' '}{sci(c.upright_moment_residual_max)} (moment) at every sample; the spring member matches the model's spring, damper and stop force
          to {fmt(100 * (c.spring_closure_error_max ?? 0), 3)} %; channels within {fmt(100 * (c.interp_error_max ?? 0), 3)} % of the exact solves.</div>
      </div>
      <MemberPlot rows={members} />
    </div>
  </section>;
}

/** Force ramp legend over the replay while the links are coloured by force. */
export function LoadsLegend() {
  const doc = useLoads((s) => s.doc);
  const colour = useLoads((s) => s.colour);
  const n = useLoads((s) => s.t.length);
  const replay = useSim((s) => s.replay);
  if (!colour || !doc?.available || !n || !replay) return null;
  const S = forceScale();
  return <div class="legend force-legend simforce" data-testid="sim-force-legend">
    <div style={{ fontWeight: 600 }}>Axial force in the links</div>
    <div class="ramp" style={{ background: forceGradient() }} />
    <div class="ticks num"><span>-{S.toFixed(0)}</span><span>0</span><span>+{S.toFixed(0)}</span></div>
    <div class="ticks"><span>Compression</span><span>N</span><span>Tension</span></div>
  </div>;
}
