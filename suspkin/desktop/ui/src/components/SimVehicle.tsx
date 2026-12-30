// Simulation workspace, vehicle-model extensions (suspkin/dynamics/ext.py): the per-link stiffness editor of the
// compliance, the road features of a track, the 4-post rig's inputs, the setup sweep, and the rig's frequency
// responses. Simulation.tsx mounts these; the engine does the work.
import uPlot from 'uplot';
import { useEffect, useRef, useState } from 'preact/hooks';
import { fmt, useStore } from '../store';
import { sim, simApi, type RunData, type SetupDesc } from '../sim/simapi';
import { useSim } from './Simulation';

const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const FONT = () => `${(10.5 * devicePixelRatio).toFixed(1)}px "Source Sans 3", "Segoe UI", sans-serif`;
const CORNER_COLORS: Record<string, string> = { FL: '--link-lower', FR: '--link-upper', RL: '--link-tierod', RR: '--roll-centre' };
const CORNERS = ['FL', 'FR', 'RL', 'RR'];

function NumIn(p: { value: any; placeholder?: string; label: string; testid?: string; onCommit: (v: number | null) => void; width?: number }) {
  const [v, setV] = useState<string | null>(null);
  const shown = p.value === null || p.value === undefined ? '' : String(p.value);
  return <input class="gin num" style={p.width ? { width: `${p.width}px` } : undefined} aria-label={p.label} placeholder={p.placeholder}
    data-testid={p.testid} value={v ?? shown} onFocus={() => setV(shown)} onInput={(e) => setV((e.target as HTMLInputElement).value)}
    onBlur={(e) => {
      if (v === null) return;
      const raw = (e.target as HTMLInputElement).value.trim();
      setV(null);
      if (raw === shown) return;
      if (raw === '') { p.onCommit(null); return; }
      const x = parseFloat(raw);
      if (isFinite(x)) p.onCommit(x);
    }}
    onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur(); }} />;
}

// ------------------------------------------------------------------ per-link stiffness (compliance)

/** Each link of the axle's corner with its end (rod ends, or the wishbone leg's inboard bearing or bush) and its own
 *  axial rate: blank uses the axle value above. */
export function LinkStiffness(p: { setup: SetupDesc }) {
  const links = (p.setup as any).links as Record<string, { name: string; label: string; end: string; values: Record<string, number> }[]> | undefined;
  if (!links) return null;
  const axleVal = (ax: string, end: string) => {
    const k = end === 'rod ends' ? 'rod_end_radial_N_per_mm' : 'inboard_bearing_radial_N_per_mm';
    return p.setup.fields.find((f) => f.key === `compliance.${ax}.${k}`)?.value;
  };
  return <div class="linkstiff span3" data-testid="sim-link-stiffness">
    <div class="small muted">Per link (blank: the axle value above). The end is the link's rod ends, or a wishbone leg's chassis-side bearing or bush; axial is the link's own EA/L.</div>
    {(['front', 'rear'] as const).map((ax) => (links[ax]?.length ? <table class="ltab">
      <thead><tr><th>{ax === 'front' ? 'Front' : 'Rear'} link</th><th>End, radial (N/mm)</th><th>Axial (N/mm)</th></tr></thead>
      <tbody>{links[ax].map((l) => {
        const endKey = l.end === 'rod ends' ? 'rod_end_radial_N_per_mm' : 'inboard_bearing_radial_N_per_mm';
        return <tr>
          <td title={`${l.label}: ${l.end}`}>{l.label}<span class="muted small"> ({l.end})</span></td>
          <td><NumIn value={l.values?.[endKey]} placeholder={String(axleVal(ax, l.end) ?? '')} label={`${l.label} end stiffness`}
            testid={`sim-link-${ax}-${l.name}-end`} onCommit={(v) => void simApi.change(`compliance.${ax}.links.${l.name}.${endKey}`, v)} /></td>
          <td><NumIn value={l.values?.axial_N_per_mm} placeholder="tube" label={`${l.label} axial stiffness`}
            onCommit={(v) => void simApi.change(`compliance.${ax}.links.${l.name}.axial_N_per_mm`, v)} /></td>
        </tr>;
      })}</tbody></table> : null))}
  </div>;
}

// ------------------------------------------------------------------ road features of a track

type FeatureDef = { key: string; label: string; unit: string; def: number | string; options?: string[] };
const FEATURES: Record<string, { label: string; params: FeatureDef[] }> = {
  bump: { label: 'Bump', params: [{ key: 'at_m', label: 'at', unit: 'm', def: 30 }, { key: 'height_mm', label: 'height', unit: 'mm', def: 30 },
    { key: 'length_m', label: 'length', unit: 'm', def: 0.5 }, { key: 'side', label: 'side', unit: '', def: 'left', options: ['left', 'right', 'both'] }] },
  kerb: { label: 'Kerb', params: [{ key: 'at_m', label: 'at', unit: 'm', def: 45 }, { key: 'height_mm', label: 'height', unit: 'mm', def: 40 },
    { key: 'length_m', label: 'length', unit: 'm', def: 2 }, { key: 'from_l_m', label: 'from', unit: 'm left', def: 0.3 }, { key: 'to_l_m', label: 'to', unit: 'm left', def: 1.5 }] },
  camber: { label: 'Cambered road', params: [{ key: 'from_m', label: 'from', unit: 'm', def: 20 }, { key: 'to_m', label: 'to', unit: 'm', def: 120 },
    { key: 'slope_pct', label: 'cross slope', unit: '% left up', def: 2 }, { key: 'ramp_m', label: 'ramp', unit: 'm', def: 5 }] },
  iso8608: { label: 'ISO 8608 roughness', params: [{ key: 'class', label: 'class', unit: '', def: 'C', options: ['A', 'B', 'C', 'D', 'E'] },
    { key: 'seed', label: 'seed', unit: '', def: 1 }, { key: 'from_m', label: 'from', unit: 'm', def: 0 }, { key: 'to_m', label: 'to', unit: 'm', def: 300 }] },
};

export function RoadEditor(p: { track: any }) {
  const feats: any[] = p.track.road ?? [];
  const geo = useSim((s) => s.trackGeo);
  const set = (f: any[]) => void simApi.track({ ...p.track, road: f });
  const add = (kind: string) => {
    const f: any = { kind };
    for (const d of FEATURES[kind].params) f[d.key] = d.def;
    set([...feats, f]);
  };
  return <div class="grid-sim roadedit" data-testid="sim-road">
    <div class="gh">Road surface<span class="muted small" style={{ fontWeight: 400 }}>{feats.length ? `${feats.length} feature${feats.length > 1 ? 's' : ''}` : 'flat'}</span></div>
    {feats.map((f, i) => <div class="gc span3 roadrow" data-testid="sim-road-feature">
      <div class="row2"><b>{FEATURES[f.kind]?.label ?? f.kind}</b><span style={{ flex: 1 }} />
        <button class="linkbtn small" aria-label={`Remove ${f.kind}`} onClick={() => set(feats.filter((_, j) => j !== i))}>Remove</button></div>
      <div class="roadparams">{(FEATURES[f.kind]?.params ?? []).map((d) => <label class="small">{d.label}
        {d.options ? <select class="gin" value={String(f[d.key] ?? d.def)} aria-label={`${f.kind} ${d.label}`}
          onChange={(e) => { const g = [...feats]; g[i] = { ...f, [d.key]: (e.target as HTMLSelectElement).value }; set(g); }}>
          {d.options.map((o) => <option value={o}>{o}</option>)}</select>
          : <NumIn value={f[d.key]} label={`${f.kind} ${d.label}`} width={58} testid={`sim-road-${i}-${d.key}`}
            onCommit={(v) => { const g = [...feats]; g[i] = { ...f, [d.key]: v ?? d.def }; set(g); }} />}
        <span class="muted">{d.unit}</span></label>)}</div>
    </div>)}
    <div class="gc span3 row2 small">{Object.entries(FEATURES).map(([k, v]) =>
      <button class="btn" data-testid={`sim-road-add-${k}`} onClick={() => add(k)}>Add {k === 'iso8608' ? 'ISO 8608 roughness' : v.label.toLowerCase()}</button>)}</div>
    {feats.length > 0 && geo?.surface && <div class="gc span3 small muted" data-testid="sim-road-info">
      Surface {fmt(Math.min(...geo.surface.z_mm.flat()), 1)} to {fmt(Math.max(...geo.surface.z_mm.flat()), 1)} mm along the track; drawn in the replay.</div>}
  </div>;
}

// ------------------------------------------------------------------ 4-post rig inputs

const RIG_NUM: Record<string, FeatureDef[]> = {
  sine_sweep: [{ key: 'amplitude_mm', label: 'Amplitude', unit: 'mm', def: 3 }, { key: 'f0_hz', label: 'From', unit: 'Hz', def: 0.5 },
    { key: 'f1_hz', label: 'To', unit: 'Hz', def: 25 }, { key: 'duration_s', label: 'Sweep time', unit: 's', def: 30 }],
  sine: [{ key: 'amplitude_mm', label: 'Amplitude', unit: 'mm', def: 3 }, { key: 'freq_hz', label: 'Frequency', unit: 'Hz', def: 2 },
    { key: 'duration_s', label: 'Duration', unit: 's', def: 6 }],
  step: [{ key: 'height_mm', label: 'Step height', unit: 'mm', def: 10 }, { key: 't0_s', label: 'At', unit: 's', def: 0.5 },
    { key: 'duration_s', label: 'Duration', unit: 's', def: 3 }],
  iso: [{ key: 'speed', label: 'Road speed', unit: 'm/s', def: 15 }, { key: 'seed', label: 'Seed', unit: '', def: 1 },
    { key: 'duration_s', label: 'Duration', unit: 's', def: 20 }],
};
export const RIG_DEFAULT = { kind: 'rig4', input: 'sine_sweep', pattern: 'heave', pads: 'fixed', amplitude_mm: 3, f0_hz: 0.5, f1_hz: 25, duration_s: 30 };

export function RigParams(p: { track: any }) {
  const t = p.track;
  const input = t.input ?? 'sine_sweep';
  const upd = (k: string, v: any) => void simApi.track({ ...t, [k]: v });
  const sel = (k: string, label: string, opts: [string, string][], tid?: string) => <>
    <div class="gc l">{label}</div>
    <div class="gc v span2"><select class="gin" value={String(t[k] ?? opts[0][0])} aria-label={label} data-testid={tid}
      onChange={(e) => upd(k, (e.target as HTMLSelectElement).value)}>{opts.map(([v, l]) => <option value={v}>{l}</option>)}</select></div>
  </>;
  return <>
    {sel('input', 'Post input', [['sine_sweep', 'Sine sweep'], ['step', 'Step'], ['sine', 'Single sine'], ['iso', 'ISO 8608 road']], 'sim-rig-input')}
    {input !== 'iso' && sel('pattern', 'Posts', [['heave', 'Heave (all in phase)'], ['pitch', 'Pitch (front against rear)'], ['roll', 'Roll (left against right)'],
      ['warp', 'Warp (diagonals)'], ['FL', 'Front left only'], ['FR', 'Front right only'], ['RL', 'Rear left only'], ['RR', 'Rear right only']], 'sim-rig-pattern')}
    {input === 'iso' && sel('iso_class', 'Road class', ['A', 'B', 'C', 'D', 'E'].map((c) => [c, `ISO 8608 class ${c}`] as [string, string]))}
    {(RIG_NUM[input] ?? []).map((d) => <>
      <div class="gc l">{d.label}</div>
      <div class="gc v"><NumIn value={t[d.key] ?? d.def} label={d.label} testid={`sim-rig-${d.key}`} onCommit={(v) => upd(d.key, v ?? d.def)} /></div>
      <div class="gc u">{d.unit}</div>
    </>)}
    {sel('pads', 'Tyre pads', [['fixed', 'Fixed (tyre friction)'], ['floating', 'Floating (no horizontal force)']])}
    <div class="gc span3 small muted">The car stands on four posts with the brakes held; the posts move the road under each wheel. Outputs: tyre-load variation, heave, pitch, roll and their frequency responses against the post input.</div>
  </>;
}

// ------------------------------------------------------------------ setup sweep

/** Sweep values: "a, b, c" or "a to b in n steps" (both ends included). */
export function sweepValues(text: string): number[] | null {
  const m = /^\s*(-?[\d.]+)\s*(?:to|\.\.)\s*(-?[\d.]+)\s*(?:in\s*(\d+)\s*steps?)?\s*$/i.exec(text);
  if (m) {
    const a = Number(m[1]), b = Number(m[2]), n = Number(m[3] ?? 5);
    if (!isFinite(a) || !isFinite(b) || !(n >= 2)) return null;
    return Array.from({ length: n }, (_, i) => Math.round((a + (b - a) * i / (n - 1)) * 1e6) / 1e6);
  }
  const xs = text.split(/[,;]+/).map((x) => x.trim()).filter(Boolean).map(Number);
  return xs.length && xs.every(isFinite) ? xs : null;
}

const SWEEP_KPIS: [string, string, string][] = [['time_s', 'Time', 's'], ['understeer_gradient_deg_per_g', 'Understeer gradient', 'deg/g'],
  ['ay_peak_g', 'Peak lateral acceleration', 'g'], ['roll_gradient_deg_per_g', 'Roll gradient', 'deg/g'], ['lltd_front', 'Front lateral load transfer share', '-'],
  ['v_max_kmh', 'Top speed', 'km/h'], ['ax_peak_g', 'Peak longitudinal acceleration', 'g']];

export function SweepPanel() {
  const setup = useSim((s) => s.setup);
  const job = useSim((s) => s.job);
  const res = useSim((s) => s.sweepResult);
  const [key, setKey] = useState('compliance.enabled');
  const [vals, setVals] = useState('off, on');
  if (!setup) return null;
  const alignFields = ((setup as any).sweep_fields ?? []) as SetupDesc['fields'];
  const fields = [...alignFields, ...setup.fields.filter((f) => f.kind === 'number' || f.kind === 'bool' || f.kind === 'select')];
  const f = fields.find((x) => x.key === key);
  const parse = (): any[] | null => {
    const parts = vals.split(/[,;]+/).map((x) => x.trim()).filter(Boolean);
    if (!parts.length) return null;
    if (f?.kind === 'bool') return parts.map((x) => /^(on|true|yes|1|compliant)$/i.test(x));
    if (f?.kind === 'select') return parts;
    return sweepValues(vals);
  };
  const groups = [...new Set(fields.map((x) => x.group))];
  return <div class="grid-sim" data-testid="sim-sweep">
    <div class="gh">Sweep</div>
    <div class="gc l">Setup value</div>
    <div class="gc v span2"><select class="gin" value={key} aria-label="Sweep setup value" data-testid="sim-sweep-key"
      onChange={(e) => { const k = (e.target as HTMLSelectElement).value; setKey(k); const g = fields.find((x) => x.key === k);
        setVals(g?.kind === 'bool' ? 'off, on' : g?.kind === 'select' ? (g.options ?? []).join(', ') : g?.group === 'Alignment' && typeof g.value === 'number'
          ? `${fmt(g.value - 1, 2)} to ${fmt(g.value + 1, 2)} in 5 steps` : String(g?.value ?? '')); }}>
      {groups.map((gr) => <optgroup label={gr}>{fields.filter((x) => x.group === gr).map((x) => <option value={x.key}>{x.label}{x.unit ? ` (${x.unit})` : ''}</option>)}</optgroup>)}</select></div>
    <div class="gc l">Values</div>
    <div class="gc v span2"><input class="gin" value={vals} aria-label="Sweep values" data-testid="sim-sweep-values"
      onInput={(e) => setVals((e.target as HTMLInputElement).value)} /></div>
    <div class="gc span3 row2">
      <button class="btn" data-testid="sim-sweep-run" disabled={!!job} onClick={() => { const v = parse(); if (!v) { sim.set({ error: 'Sweep: give the values separated by commas, or "a to b in n steps"' }); return; } void simApi.sweep(key, v); }}>Run sweep</button>
      <span class="small muted">{f?.kind === 'bool' ? 'off, on: rigid against compliant for the compliance switch' : f?.group === 'Alignment'
        ? (f.key.endsWith('_deg') || f.key.endsWith('_height_mm') ? 'each value is solved to its adjuster on both corners of the axle' : 'the adjuster on both corners of the axle')
        : 'values, or "a to b in n steps"; one run per value, then compared'}</span>
    </div>
    {res && res.runs.length >= 2 && <SweepPlot />}
  </div>;
}

/** A KPI of the last sweep against the swept value. */
function SweepPlot() {
  const res = useSim((s) => s.sweepResult)!;
  const [kpi, setKpi] = useState('time_s');
  const host = useRef<HTMLDivElement>(null);
  const have = SWEEP_KPIS.filter(([k]) => res.runs.some((r) => typeof r.summary?.[k] === 'number'));
  const k = have.find((x) => x[0] === kpi) ?? have[0];
  const xs = res.values.slice(0, res.runs.length).map(Number);
  const ys = res.runs.map((r) => (k && typeof r.summary?.[k[0]] === 'number' ? r.summary[k[0]] : null));
  usePlot(host, () => {
    if (!host.current || !k || xs.length < 2) return null;
    const order = xs.map((_, i) => i).sort((a, b) => xs[a] - xs[b]);
    const c = css('--accent');
    return new uPlot({ width: Math.max(160, host.current.clientWidth), height: 150, ...axes(false, false), legend: { show: false },
      cursor: { points: { size: 6 } }, series: [{ label: res.label }, { label: k[1], stroke: c, width: 1.5, points: { show: true, size: 6, fill: c } }] },
    [order.map((i) => xs[i]), order.map((i) => ys[i])] as any, host.current);
  }, [res, k?.[0]]);
  if (!k) return null;
  return <>
    <div class="gc l">Result</div>
    <div class="gc v span2"><select class="gin" value={k[0]} aria-label="Sweep result to plot" data-testid="sim-sweep-kpi" onChange={(e) => setKpi((e.target as HTMLSelectElement).value)}>
      {have.map(([kk, l, u]) => <option value={kk}>{l}{u !== '-' ? ` (${u})` : ''}</option>)}</select></div>
    <div class="gc span3"><div class="small muted">{k[1]} against {res.label}{res.unit ? ` (${res.unit})` : ''}</div>
      <div ref={host} data-testid="sim-sweep-plot" style={{ height: '150px' }} /></div>
  </>;
}

// ------------------------------------------------------------------ rig results: frequency responses and histories

function usePlot(host: { current: HTMLDivElement | null }, build: () => uPlot | null, deps: any[]) {
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  useEffect(() => {
    const u = build();
    if (!u || !host.current) return;
    const ro = new ResizeObserver(() => { const h = host.current; if (h) u.setSize({ width: Math.max(160, h.clientWidth), height: Math.max(80, h.clientHeight) }); });
    ro.observe(host.current);
    return () => { ro.disconnect(); u.destroy(); };
  }, [...deps, theme, sysDark]);
}

function axes(logx: boolean, logy: boolean) {
  const grid = css('--border-subtle'), axisC = css('--text-2');
  const ax = { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, font: FONT(), labelFont: FONT() };
  return { scales: { x: { time: false, distr: logx ? 3 : 1 }, y: { distr: logy ? 3 : 1 } }, axes: [{ ...ax, size: 28 }, { ...ax, size: 46 }] };
}

/** A response against frequency (log axis). ``linearY``: a linear value axis that may go below zero (a phase). */
export function FrfPlot(p: { title: string; f: number[]; series: { label: string; y: number[]; color: string; dash?: number[] }[]; unit: string; testid?: string; linearY?: boolean }) {
  const host = useRef<HTMLDivElement>(null);
  usePlot(host, () => {
    if (!host.current || !p.f.length) return null;
    const a: any = axes(true, !p.linearY);
    a.scales.x.range = () => [p.f[0], p.f[p.f.length - 1]];
    return new uPlot({ width: Math.max(160, host.current.clientWidth), height: Math.max(80, host.current.clientHeight), legend: { show: false },
      cursor: { show: false }, ...a, series: [{}, ...p.series.map((s) => ({ stroke: css(s.color), width: 1.5, dash: s.dash, label: s.label, points: { show: false } }))],
    } as any, [p.f, ...p.series.map((s) => s.y.map((v) => (p.linearY ? (isFinite(v) ? v : null) : v > 0 ? v : null)))] as any, host.current);
  }, [p.f, p.series.map((s) => s.label).join(), p.series.map((s) => s.y.length ? s.y[s.y.length - 1] : 0).join()]);
  return <div class="splot rigplot" data-testid={p.testid}>
    <div class="pt">{p.title}<span class="muted small" style={{ fontWeight: 400 }}> ({p.unit}, against frequency in Hz)</span></div>
    <div class="cmpkey small">{p.series.map((s) => <span><span class="sw" style={{ background: `var(${s.color})` }} />{s.label}</span>)}</div>
    <div class="host" ref={host} />
  </div>;
}

function TimePlot(p: { title: string; t: number[]; series: { label: string; y: number[]; color: string }[]; unit: string }) {
  const host = useRef<HTMLDivElement>(null);
  usePlot(host, () => {
    if (!host.current || !p.t.length) return null;
    const a = axes(false, false);
    return new uPlot({ width: Math.max(160, host.current.clientWidth), height: Math.max(80, host.current.clientHeight), legend: { show: false },
      cursor: { show: false }, ...a, series: [{}, ...p.series.map((s) => ({ stroke: css(s.color), width: 1.3, points: { show: false } }))],
    } as any, [p.t, ...p.series.map((s) => s.y)] as any, host.current);
  }, [p.t, p.series.map((s) => s.label).join()]);
  return <div class="splot rigplot">
    <div class="pt">{p.title}<span class="muted small" style={{ fontWeight: 400 }}> ({p.unit}, against time in s)</span></div>
    <div class="cmpkey small">{p.series.map((s) => <span><span class="sw" style={{ background: `var(${s.color})` }} />{s.label}</span>)}</div>
    <div class="host" ref={host} />
  </div>;
}

/** One of a manoeuvre's numbers (dynamics.manoeuvres): engine-made label, value, unit and digits. */
export type ManKpi = { id: string; label: string; value: number | null; unit: string; digits: number; note?: string };
export type Manoeuvre = { kind: string; label: string; kpis: ManKpi[]; notes: string[]; frf?: any; fields?: Record<string, number> };

/** The steering frequency response of a run: gain and phase of yaw rate, lateral acceleration, body slip and roll
 *  against frequency, each gain over its own value at the lowest frequency so the four share one axis. */
export function ManoeuvrePlots(p: { d: RunData; onChannels: () => void }) {
  const m: Manoeuvre = p.d.summary?.manoeuvre;
  const frf = m?.frf;
  const keys: [string, string][] = [['yaw_rate', '--accent'], ['ay', '--roll-centre'], ['roll', '--link-rod']];
  const have = keys.filter(([k]) => frf?.[k]);
  // each gain over its own value at the lowest frequencies, so the three share one axis
  const rel = (g: number[]) => { const g0 = (g[0] + g[1] + g[2]) / 3; return g.map((v) => (g0 > 0 ? v / g0 : NaN)); };
  return <section class="panel simplots" aria-label="Manoeuvre results" data-testid="sim-man-plots">
    <div class="phead"><span>{p.d.name}</span>
      <button class="btn link" style={{ marginLeft: 'auto' }} data-testid="sim-man-channels" onClick={p.onChannels}>Show the channels</button></div>
    <div class="plotstack">
      <FrfPlot title="Gain over the steady gain" unit="ratio" f={frf.f_Hz} linearY testid="sim-man-gain"
        series={have.map(([k, c]) => ({ label: frf[k].label, y: rel(frf[k].gain), color: c }))} />
      <FrfPlot title="Phase against the front road-wheel angle" unit="deg, a lag is negative" f={frf.f_Hz} linearY testid="sim-man-phase"
        series={have.map(([k, c]) => ({ label: frf[k].label, y: frf[k].phase_deg, color: c }))} />
      {frf.beta && <FrfPlot title="Body slip angle gain" unit={frf.beta.unit} f={frf.f_Hz} linearY
        series={[{ label: frf.beta.label, y: frf.beta.gain, color: '--link-upper' }]} />}
      <FrfPlot title="Coherence" unit="1 = the response is the steering's" f={frf.f_Hz} linearY
        series={have.slice(0, 2).map(([k, c]) => ({ label: frf[k].label, y: frf[k].coherence, color: c }))} />
    </div>
  </section>;
}

/** A manoeuvre's numbers in the run summary: what was driven, the values, and what they say. */
export function ManoeuvreSummary(p: { m?: Manoeuvre }) {
  const m = p.m;
  if (!m) return null;
  return <>
    <div class="gh" data-testid="sim-man-head">{m.label}</div>
    {m.kpis.map((k) => <>
      <div class="gc l" title={k.note}>{k.label}</div>
      <div class="gc v num" data-testid={`sim-man-${k.id}`} title={k.note}>{k.value === null || k.value === undefined ? 'not available' : fmt(k.value, k.digits)}</div>
      <div class="gc u">{k.value === null || k.value === undefined ? '' : k.unit}</div>
      {k.note && (k.value === null || /^(cones|room|yaw_ratio_1s|yaw_bandwidth)$/.test(k.id)) && <div class="gc span3 small muted mannote">{k.note}</div>}
    </>)}
    {m.notes.map((n) => <div class="gc span3 small" data-testid="sim-man-note">{n}</div>)}
  </>;
}

/** The 4-post rig's results: frequency responses (when the input has a spectrum) and the time histories. */
export function RigPlots(p: { d: RunData }) {
  const d = p.d;
  const c = d.channels;
  const frf = d.summary?.frf;
  const t = c.time ?? [];
  return <section class="panel simplots" aria-label="Rig results" data-testid="sim-rig-plots">
    <div class="phead">4-post rig<span class="muted small" style={{ fontWeight: 400 }}>{d.name}</span></div>
    <div class="plotstack">
      {frf && <>
        <FrfPlot title="Body over the wheel per post displacement" unit="mm/mm" f={frf.f_hz} testid="sim-rig-frf"
          series={CORNERS.map((k) => ({ label: k, y: frf[`body_z_${k}`].mag, color: CORNER_COLORS[k] }))} />
        <FrfPlot title="Tyre-load variation per post displacement" unit="N/mm" f={frf.f_hz}
          series={CORNERS.map((k) => ({ label: k, y: frf[`dFz_${k}`].mag, color: CORNER_COLORS[k] }))} />
        <FrfPlot title="Heave, pitch and roll per post displacement" unit="mm/mm, deg/mm" f={frf.f_hz}
          series={[{ label: 'heave', y: frf.heave.mag, color: '--accent' }, { label: 'pitch', y: frf.pitch.mag, color: '--link-upper' },
            { label: 'roll', y: frf.roll.mag, color: '--roll-centre' }]} />
      </>}
      <TimePlot title="Posts and body" unit="mm" t={t} series={[{ label: 'post FL', y: c.post_FL, color: '--text-muted' },
        { label: 'post RL', y: c.post_RL, color: '--link-rod' }, { label: 'heave', y: c.heave, color: '--accent' }].filter((s) => s.y)} />
      <TimePlot title="Tyre-load variation" unit="N" t={t} series={CORNERS.map((k) => ({ label: k, y: c[`dFz_${k}`], color: CORNER_COLORS[k] })).filter((s) => s.y)} />
      <TimePlot title="Pitch and roll" unit="deg" t={t} series={[{ label: 'pitch', y: c.pitch, color: '--link-upper' }, { label: 'roll', y: c.roll, color: '--roll-centre' }].filter((s) => s.y)} />
    </div>
  </section>;
}

/** Result rows of a rig run (RMS tyre-load variation, resonances). */
export function RigSummary(p: { s: any }) {
  const s = p.s ?? {};
  const rows: [string, any, string, number][] = [
    ['RMS tyre-load variation FL', s.dFz_rms_FL_N, 'N', 0], ['RMS tyre-load variation RL', s.dFz_rms_RL_N, 'N', 0],
    ['Min tyre load', Math.min(...CORNERS.map((k) => s[`Fz_min_${k}_N`] ?? Infinity)), 'N', 0],
    ['RMS heave', s.heave_rms, 'mm', 2], ['RMS pitch', s.pitch_rms, 'deg', 3], ['RMS roll', s.roll_rms, 'deg', 3],
    ['Body resonance (FL)', s.body_resonance_FL_hz, 'Hz', 2], ['Wheel hop (FL)', s.wheel_hop_FL_hz, 'Hz', 1],
  ];
  return <>{rows.filter((r) => r[1] !== null && r[1] !== undefined && isFinite(r[1])).map((r) =>
    <><div class="gc l">{r[0]}</div><div class="gc v num" data-testid={`sim-rig-kpi-${r[0].split(' ').join('-').toLowerCase()}`}>{fmt(r[1], r[3])}</div><div class="gc u">{r[2]}</div></>)}</>;
}

/** Extension KPIs of a track run (steering torque, compliance). */
export function ExtSummary(p: { s: any }) {
  const s = p.s ?? {};
  const rows: [string, any, string, number][] = [['Peak steering-wheel torque', s.steering_torque_max_Nm, 'N m', 2],
    ['Peak rack force', s.rack_force_max_N, 'N', 0], ['Peak compliance steer', s.compliance_steer_max_deg, 'deg', 3],
    ['Peak chassis twist', s.chassis_twist_max_deg, 'deg', 3]];
  return <>{rows.filter((r) => r[1] !== null && r[1] !== undefined && (r[0].startsWith('Peak s') || r[0].startsWith('Peak r') || r[1] > 0)).map((r) =>
    <><div class="gc l">{r[0]}</div><div class="gc v num" data-testid={`sim-ext-kpi-${r[0].split(' ')[1]}`}>{fmt(r[1], r[3])}</div><div class="gc u">{r[2]}</div></>)}</>;
}
