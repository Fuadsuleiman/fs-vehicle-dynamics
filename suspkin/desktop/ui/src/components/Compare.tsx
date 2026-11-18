// Compare designs: the dialog that opens design B, and the bottom panel with the hardpoint, result and checker
// differences (every number from the engine, suspkin/app/compare.py). A is the open car with its edits; B is the
// reference, so every delta is A − B.
import { useState } from 'preact/hooks';
import { cmp, cmpApi, useCmp, type CmpDiff } from '../compare';
import { ask, askPath, fullPath, useFiles } from '../files';
import { Icon } from '../icons';
import { fmt, store, useStore } from '../store';

const AXLE = { front: 'Front', rear: 'Rear' } as Record<string, string>;
const POINT: Record<string, string> = {
  LF: 'Lower wishbone, front', LR: 'Lower wishbone, rear', UF: 'Upper wishbone, front', UR: 'Upper wishbone, rear',
  LBJ: 'Lower ball joint', UBJ: 'Upper ball joint', TRO: 'Tie rod, outer', TRI: 'Tie rod, inner', WC: 'Wheel centre',
  SP: 'Spin axis point', CP: 'Contact patch', PO: 'Pushrod, outer', PI: 'Pushrod, inner', RA1: 'Rocker axis 1',
  RA2: 'Rocker axis 2', RD: 'Rocker, damper end', DC: 'Damper, chassis end',
};


export function CompareDialog() {
  const open = useStore((s) => s.compareDialog);
  const ex = useStore((s) => s.examples);
  const recent = useFiles((f) => f.recent);
  const busy = useCmp((s) => s.busy);
  const err = useCmp((s) => s.error);
  const [path, setPath] = useState('');
  const setups = useStore((s) => (s.model as any)?.alignment?.setups as string[] | undefined) ?? [];
  const active = useStore((s) => (s.model as any)?.alignment?.active as string | undefined) ?? '';
  if (!open) return null;
  const close = () => store.set({ compareDialog: false });
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) close(); }}>
    <div class="dialog" role="dialog" aria-label="Compare with">
      <div class="phead">Compare with…<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <div class="muted small">The open car is A (with its unsaved edits); the design you pick is B, the reference. Every difference is A − B.</div>
        {setups.length > 1 && <div class="cmprecent" data-testid="cmp-setups">
          <div class="muted small">Another alignment setup of this car (A is the active setup, {active})</div>
          <div class="ex">{setups.filter((n) => n !== active).map((n) => <button class="btn" disabled={busy} data-testid={`cmp-setup-${n}`} onClick={() => void cmpApi.open({ setup: n })}>{n}</button>)}</div>
        </div>}
        <div class="ex">{Object.entries(ex).map(([k, v]) => <button class="btn" disabled={busy} data-testid={`cmp-example-${k}`} onClick={() => void cmpApi.open({ example: k })}>{v.name}</button>)}</div>
        {recent.filter((r) => r.kind === 'project').length > 0 && <div class="cmprecent">
          <div class="muted small">Saved versions and recent files</div>
          {recent.filter((r) => r.kind === 'project').map((r) => <button class="linkbtn small" title={r.path} disabled={busy} onClick={() => void cmpApi.open({ path: r.path })}>{r.name}: {r.path}</button>)}
        </div>}
        <label>Project file<input class="field" value={path} placeholder="/path/to/project.yaml" data-testid="cmp-path" onInput={(e) => setPath((e.target as HTMLInputElement).value)} /></label>
        <div class="row" style={{ padding: 0, border: 0 }}>
          <button class="btn" disabled={busy} onClick={async () => { const p = await askPath('Compare with', 'Project file', path, 'open'); if (p) { setPath(p); void cmpApi.open({ path: p }); } }}>Browse…</button>
          <button class="btn primary" disabled={busy || !path} data-testid="cmp-open" onClick={() => void cmpApi.open({ path })}>Compare</button></div>
        {busy && <div class="muted">Opening and comparing the designs…</div>}
        {err && <div class="err">{err}</div>}
      </div>
    </div>
  </div>;
}

function num(v: number | null | undefined, d: number) { return v === null || v === undefined ? '-' : fmt(v, d); }
function signed(v: number | null | undefined, d: number) {
  if (v === null || v === undefined) return '-';
  if (Math.abs(v) < 0.5 * 10 ** -d) return fmt(0, d);
  const t = fmt(v, d);
  return v > 0 && !t.startsWith('+') ? '+' + t : t;
}

function vec(v: number | number[] | null | undefined, d: number) { return Array.isArray(v) ? v.map((x) => fmt(x, d)).join(', ') : num(v, d); }

function Hardpoints(p: { d: CmpDiff }) {
  const only = useCmp((s) => s.changedOnly);
  const rows = p.d.hardpoints.filter((r) => !only || r.changed);
  return <div class="cmpsec">
    <div class="cmptools"><label><input type="checkbox" checked={only} data-testid="cmp-changed-only" onChange={(e) => cmp.set({ changedOnly: (e.target as HTMLInputElement).checked })} />Changed points only</label>
      <span class="muted small">{p.d.hardpoints.filter((r) => r.changed).length} of {p.d.hardpoints.length} points differ; left corner, body frame (axle origin offsets added), mm</span></div>
    {(p.d.layout ?? []).length > 0 && <table class="cmptab" data-testid="cmp-layout"><thead><tr><th>Axle</th><th>Layout</th><th>A</th><th>B</th><th>A − B</th></tr></thead>
      <tbody>{(p.d.layout ?? []).map((r) => <tr class={r.changed ? 'chg' : ''} data-testid={`cmp-layout-${r.axle}-${r.key}`}>
        <td>{r.axle === 'vehicle' ? 'Car' : AXLE[r.axle]}</td><td>{r.label}</td>
        <td class="num">{vec(r.a, 1)}</td><td class="num">{vec(r.b, 1)}</td><td class="num">{Array.isArray(r.d) ? r.d.map((x) => signed(x, 2)).join(', ') : signed(r.d, 2)}</td></tr>)}</tbody></table>}
    <table class="cmptab" data-testid="cmp-hardpoints"><thead><tr><th>Axle</th><th>Point</th><th>dx</th><th>dy</th><th>dz</th><th>Distance</th><th>B (x, y, z)</th></tr></thead>
      <tbody>{rows.map((r) => <tr class={r.changed ? 'chg' : ''}>
        <td>{AXLE[r.axle]}</td><td title={r.key}>{POINT[r.key] ?? r.key}</td>
        {r.d ? r.d.map((x) => <td class="num">{signed(x, 2)}</td>) : <td colSpan={3} class="muted">{r.only === 'a' ? 'only in A' : 'only in B'}</td>}
        <td class="num">{num(r.dist, 2)}</td><td class="num muted">{r.b ? r.b.map((x) => fmt(x, 1)).join(', ') : '-'}</td></tr>)}
        {!rows.length && <tr><td colSpan={7} class="muted">No hardpoint differs.</td></tr>}</tbody></table>
  </div>;
}

function Results(p: { d: CmpDiff }) {
  const r = p.d.results;
  const unit = (u: string) => (u === '-' ? '' : ` ${u}`);
  return <div class="cmpsec">
    <div class="cmph">At design</div>
    <table class="cmptab" data-testid="cmp-results-design"><thead><tr><th>Axle</th><th>Result</th><th>A</th><th>B</th><th>A − B</th></tr></thead>
      <tbody>{r.design.map((x) => <tr class={x.d !== null && Math.abs(x.d) > 0.5 * 10 ** -x.decimals ? 'chg' : ''}>
        <td>{AXLE[x.axle]}</td><td>{x.label}{(x as any).assumed?.length ? <span class="muted" title="Steering assumed in the STEP import (not designed yet): not measured" data-testid="cmp-assumed"> (assumed in {(x as any).assumed.map((n: string) => n.toUpperCase()).join(' and ')})</span> : null}</td><td class="num">{num(x.a, x.decimals)}{unit(x.unit)}</td><td class="num">{num(x.b, x.decimals)}{unit(x.unit)}</td>
        <td class="num">{signed(x.d, x.decimals)}</td></tr>)}</tbody></table>
    <div class="cmph">Over the design travel of A, {(r as any).travel_by_axle ? `front bump ${fmt((r as any).travel_by_axle.front[0], 1)} to ${fmt((r as any).travel_by_axle.front[1], 1)} mm, rear ${fmt((r as any).travel_by_axle.rear[0], 1)} to ${fmt((r as any).travel_by_axle.rear[1], 1)} mm` : `bump ${fmt(r.travel_mm[0], 0)} to ${fmt(r.travel_mm[1], 0)} mm`}</div>
    <table class="cmptab" data-testid="cmp-results-travel"><thead><tr><th>Axle</th><th>Result</th><th>Change, A</th><th>Change, B</th><th>A − B</th><th>Largest A − B</th></tr></thead>
      <tbody>{r.travel.map((x) => <tr class={x.d_max !== null && Math.abs(x.d_max) > 0.5 * 10 ** -x.decimals ? 'chg' : ''}>
        <td>{AXLE[x.axle]}</td><td>{x.label}{(x as any).assumed?.length ? <span class="muted"> (assumed in {(x as any).assumed.map((n: string) => n.toUpperCase()).join(' and ')})</span> : null}</td><td class="num">{signed(x.a_change, x.decimals)}{unit(x.unit)}</td><td class="num">{signed(x.b_change, x.decimals)}{unit(x.unit)}</td>
        <td class="num">{signed(x.d_change, x.decimals)}</td><td class="num">{signed(x.d_max, x.decimals)}</td></tr>)}</tbody></table>
  </div>;
}

function Finding(p: { f: any; side?: string }) {
  return <div class={`cmpf sev-${p.f.severity}`}><span class="sevdot" />{p.f.title}<span class="muted"> ({p.f.where?.corner}{p.side ? `, ${p.side}` : ''})</span></div>;
}

function Checks(p: { d: CmpDiff }) {
  const c = p.d.checks;
  if (!c) return <div class="cmpsec muted">The checker was not run.</div>;
  return <div class="cmpsec cmpchecks" data-testid="cmp-checks">
    <div><div class="cmph">Fixed ({c.fixed.length})</div><div class="muted small">In B, not in A</div>{c.fixed.map((x) => <Finding f={x.b} />)}</div>
    <div><div class="cmph">New ({c.new.length})</div><div class="muted small">In A, not in B</div>{c.new.map((x) => <Finding f={x.a} />)}</div>
    <div><div class="cmph">Unchanged ({c.unchanged.length})</div><div class="muted small">In both</div>{c.unchanged.map((x) => <Finding f={x.a} side={x.a.severity !== x.b.severity ? `was ${x.b.severity} in B` : ''} />)}</div>
  </div>;
}

export function ComparePanel() {
  const d = useCmp((s) => s.diff);
  const m = useCmp((s) => s.model);
  const busy = useCmp((s) => s.busy);
  const err = useCmp((s) => s.error);
  const [tab, setTab] = useState<'hardpoints' | 'results' | 'checks'>('hardpoints');
  if (!m) return <div class="empty">No design to compare with. File, Compare with… opens one.</div>;
  return <div class="cmppanel" data-testid="compare-panel">
    <div class="cmptools">
      <span class="cmplegend"><span class="sw a" />A {d?.a.name ?? ''}{d?.a.edited ? ' (edited)' : ''}<span class="sw b" />B {m.name}</span>
      <span class="seg">{(['hardpoints', 'results', 'checks'] as const).map((t) => <button class={tab === t ? 'on' : ''} aria-pressed={tab === t} data-testid={`cmp-tab-${t}`} onClick={() => setTab(t)}>
        {t === 'hardpoints' ? 'Hardpoints' : t === 'results' ? 'Results' : 'Checks'}</button>)}</span>
      <button class="btn" disabled={busy} onClick={() => void cmpApi.refresh()}>{busy ? 'Comparing…' : 'Refresh'}</button>
      <button class="btn" data-testid="cmp-close" onClick={() => void cmpApi.close()}>Close comparison</button>
    </div>
    {err && <div class="err">{err}</div>}
    {d && ((d as any).asymmetry?.a || (d as any).asymmetry?.b || (d as any).checks_refused) && <div class="small asymnote" data-testid="cmp-asym">
      {(d as any).asymmetry?.a && <div>A: {(d as any).asymmetry.a}.</div>}{(d as any).asymmetry?.b && <div>B: {(d as any).asymmetry.b}.</div>}
      {(d as any).checks_refused && <div>Checks not compared: {(d as any).checks_refused}</div>}</div>}
    {!d ? <div class="empty">{busy ? 'Comparing the designs…' : ''}</div>
      : tab === 'hardpoints' ? <Hardpoints d={d} /> : tab === 'results' ? <Results d={d} /> : <Checks d={d} />}
  </div>;
}

/** File, Export report: the PDF and the workbook of the open design, written by the engine. */
export function ReportDialog() {
  const open = useStore((s) => s.reportDialog);
  const name = useStore((s) => s.model?.name ?? 'car');
  const preset = useStore((s) => s.preset);
  const comparing = useCmp((s) => !!s.model);
  const [path, setPath] = useState('');
  const [withCmp, setWithCmp] = useState(true);
  const [withSim, setWithSim] = useState(true);
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<any>(null);
  const [err, setErr] = useState('');
  if (!open) return null;
  const close = () => { store.set({ reportDialog: false }); setRes(null); setErr(''); };
  const go = async (p: string) => {
    setBusy(true); setErr(''); setRes(null);
    try {
      const { sim } = await import('../sim/simapi');
      const ss = sim.get();
      const runs = ss.compareIds.length ? ss.compareIds : ss.selected ? [ss.selected] : [];
      const { api } = await import('../api');
      const body = { path: p, preset, compare: comparing && withCmp, simulation: withSim, runs: withSim ? runs : [] };
      try { setRes(await api('/api/report', body)); }
      catch (e: any) {
        // a report already there is replaced only when the user says so (as Save as and the STEP export)
        if (!/^already exist/.test(e.message)) throw e;
        if (!(await ask(e.message, 'Export report'))) return;
        setRes(await api('/api/report', { ...body, overwrite: true }));
      }
    } catch (e: any) { setErr(e.message); } finally { setBusy(false); }
  };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget && !busy) close(); }}>
    <div class="dialog" role="dialog" aria-label="Export report">
      <div class="phead">Export report<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <div class="muted small">A PDF and an Excel workbook of the open design: topology, hardpoints, static values, curves over bump, roll and steer, the checker findings, assumed values, the engine version and a hash of the inputs.</div>
        <label class="chk"><input type="checkbox" checked={comparing && withCmp} disabled={!comparing} onChange={(e) => setWithCmp((e.target as HTMLInputElement).checked)} />
          Comparison with {comparing ? cmp.get().model?.name : 'another design (File, Compare with… first)'}</label>
        <label class="chk"><input type="checkbox" checked={withSim} data-testid="report-sim" onChange={(e) => setWithSim((e.target as HTMLInputElement).checked)} />
          Simulation: the setup, and the selected or compared runs</label>
        <label>File<input class="field" value={path} placeholder={`/path/to/${name.replace(/[^\w.-]+/g, '_')} report`} data-testid="report-path" onInput={(e) => setPath((e.target as HTMLInputElement).value)} /></label>
        <div class="row" style={{ padding: 0, border: 0 }}>
          <button class="btn" disabled={busy} onClick={async () => { const p = await askPath('Export report', 'Report file (PDF; the .xlsx is written beside it)', fullPath(`${name.replace(/[^\w.-]+/g, '_')} report.pdf`), 'save', [{ name: 'PDF', extensions: ['pdf'] }]); if (p) { setPath(p); void go(p); } }}>Browse…</button>
          <button class="btn primary" disabled={busy || !path} data-testid="report-go" onClick={() => void go(path)}>{busy ? 'Writing…' : 'Export'}</button></div>
        {busy && <div class="muted">Computing the curves and the checker, then writing the PDF and the workbook…</div>}
        {res && <div class="small" data-testid="report-done">Written:<div class="num">{res.pdf}</div><div class="num">{res.xlsx}</div></div>}
        {err && <div class="err">{err}</div>}
      </div>
    </div>
  </div>;
}
