// The hardpoint workbook (docs/hardpoint_workbook.md): File, New hardpoint workbook… writes the Excel template for the
// car's layout (a picture of every point beside its symbol); File, Import hardpoint workbook… reads a filled one (or the
// team's old sheet) in three steps: 1 the workbook, 2 the hardpoints of every corner (with the corner diagram and
// "Skip: not designed yet", as the STEP import), 3 the checks and Save, the same check-and-save step as the STEP
// import's: every problem with its fix, its workbook cell and a Go to, and the found and missing summary.
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { store } from '../store';
import { ask, askPath, dirOf, files, fullPath } from '../files';
import { CORNER_LABEL, named, plainName, spellOut } from '../stepimport';
import { useWb, wb, wbApi, XLSX_FILTERS, type WbIssue, type WbOptions, type WbRow } from '../workbook';
import { CornerDiagram } from './CornerDiagram';

const STEPS: { n: 1 | 2 | 3; label: string }[] = [{ n: 1, label: 'Workbook' }, { n: 2, label: 'Hardpoints' }, { n: 3, label: 'Check and save' }];
const isToe = (top: any) => (typeof top?.steering === 'string' ? top.steering : top?.steering?.type) === 'fixed_toe_link';
const n2 = (v: number | null | undefined) => (v === null || v === undefined || !isFinite(v) ? '-' : v.toFixed(2));

/** File, New hardpoint workbook… and File, Import hardpoint workbook…; shown while asked for. */
export function Workbook() {
  const open = useWb((w) => w.open);
  const nw = useWb((w) => w.newOpen);
  return <>{nw && <NewWorkbook />}{open && <WorkbookWizard />}</>;
}

// ================================================================================================ new workbook
export function AxleChoice(p: { ax: 'front' | 'rear'; o: WbOptions; v: any; set: (v: any) => void }) {
  const t = p.o.topologies.find((x) => x.value === p.v.topology);
  const steers = ['double_wishbone', 'macpherson', 'multilink'].includes(p.v.topology);
  return <fieldset class="wb-axle" data-testid={`wb-new-${p.ax}`}>
    <legend>{p.ax === 'front' ? 'Front axle' : 'Rear axle'}</legend>
    <label>Suspension<select value={p.v.topology} data-testid={`wb-new-${p.ax}-topology`} onChange={(e) => p.set({ ...p.v, topology: (e.target as HTMLSelectElement).value })}>
      {p.o.topologies.map((x) => <option value={x.value}>{x.label}{x.pictures ? '' : ' (no pictures)'}</option>)}</select></label>
    {p.v.topology === 'double_wishbone' && <label>Spring and damper<select value={p.v.layout} data-testid={`wb-new-${p.ax}-layout`}
      onChange={(e) => p.set({ ...p.v, layout: (e.target as HTMLSelectElement).value })}>{p.o.layouts.map((x) => <option value={x.value}>{x.label}</option>)}</select></label>}
    {steers && <label>Steering<select value={p.v.steering} data-testid={`wb-new-${p.ax}-steering`}
      onChange={(e) => p.set({ ...p.v, steering: (e.target as HTMLSelectElement).value })}>{p.o.steering.map((x) => <option value={x.value}>{x.label}</option>)}</select></label>}
    {p.v.topology === 'multilink' && <label>Layout<select value={p.v.variant ?? 'five_link'} onChange={(e) => p.set({ ...p.v, variant: (e.target as HTMLSelectElement).value })}>
      {p.o.variants.map((x) => <option value={x}>{x.replace('_', ' ')}</option>)}</select></label>}
    {t && !t.pictures && <div class="muted small">Names and where to measure, without pictures (the pictures are drawn for the double wishbone).</div>}
  </fieldset>;
}

function NewWorkbook() {
  const [o, setO] = useState<WbOptions | null>(null);
  const [front, setFront] = useState<any>(null);
  const [rear, setRear] = useState<any>(null);
  const [units, setUnits] = useState('mm');
  const [fwd, setFwd] = useState('+X');
  const [up, setUp] = useState('+Z');
  const [mirror, setMirror] = useState(true);
  const [err, setErr] = useState('');
  const [busy, setBusy] = useState(false);
  const root = useRef<HTMLDivElement>(null);
  useEffect(() => {
    wbApi.options().then((x) => { setO(x); setFront({ ...x.defaults.front }); setRear({ ...x.defaults.rear }); })
      .catch((e) => setErr(e.message));
  }, []);
  // focus inside the dialog at once (Escape closes it while the choices load), then on the first choice
  useLayoutEffect(() => { (root.current?.querySelector<HTMLElement>('select, button.primary') ?? root.current)?.focus(); }, [o]);
  const close = () => wb.set({ newOpen: false });
  const create = async () => {
    const p = await askPath('New hardpoint workbook', 'Workbook to write (.xlsx)', fullPath('hardpoint_workbook.xlsx'), 'save', XLSX_FILTERS);
    if (!p) return;
    setBusy(true); setErr('');
    const body = { path: p, front, rear, units, forward: fwd, up, mirror };
    try {
      let out: any;
      try { out = await wbApi.template(body); } catch (e: any) {
        if (!/already exist/.test(e.message) || !(await ask(e.message, 'New hardpoint workbook'))) throw e;
        out = await wbApi.template({ ...body, overwrite: true });
      }
      store.set({ message: `Hardpoint workbook written: ${out.path}. Fill the yellow cells in Excel, then File, Import hardpoint workbook…` });
      close();
    } catch (e: any) { setErr(e.message || String(e)); } finally { setBusy(false); }
  };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) close(); }} onKeyDown={(e) => { if (e.key === 'Escape') { e.stopPropagation(); close(); } }}>
    <div class="dialog wb-new" role="dialog" aria-modal="true" aria-label="New hardpoint workbook" data-testid="wb-new-dialog" ref={root} tabIndex={-1}>
      <div class="phead"><Icon name="table-plus" size={15} />New hardpoint workbook<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <p class="sw-intro small">An Excel workbook made for suspkin: a picture of every hardpoint beside its symbol, where to measure it, your CAD's
          units and axes, live checks and the car data. Fill it in, then File, Import hardpoint workbook…</p>
        {!o ? <div class="muted">{err || 'Loading the choices…'}</div> : <>
          <div class="wb-axles"><AxleChoice ax="front" o={o} v={front} set={setFront} /><AxleChoice ax="rear" o={o} v={rear} set={setRear} /></div>
          <div class="sw-axes small">
            <label>Units<select value={units} data-testid="wb-new-units" onChange={(e) => setUnits((e.target as HTMLSelectElement).value)}>{o.units.map((u) => <option value={u}>{u}</option>)}</select></label>
            <label>CAD forward<select value={fwd} data-testid="wb-new-forward" onChange={(e) => setFwd((e.target as HTMLSelectElement).value)}>{o.axes.map((u) => <option value={u}>{u}</option>)}</select></label>
            <label>CAD up<select value={up} data-testid="wb-new-up" onChange={(e) => setUp((e.target as HTMLSelectElement).value)}>{o.axes.map((u) => <option value={u}>{u}</option>)}</select></label>
          </div>
          <label class="chk"><input type="checkbox" checked={mirror} data-testid="wb-new-mirror" onChange={(e) => setMirror((e.target as HTMLInputElement).checked)} />The right side mirrors the left (fill FL and RL only)</label>
          <div class="muted small">All of these can be changed on the workbook's Setup sheet later; the pictures follow the layout chosen here.</div>
          {fwd[1] === up[1] && <div class="err">Choose two different axes for forward and up.</div>}
        </>}
        {err && o && <div class="err" role="alert" data-testid="wb-new-error">{err}</div>}
      </div>
      <div class="row"><button class="btn" onClick={close}>Cancel</button>
        <button class="btn primary" data-testid="wb-new-create" disabled={!o || busy || fwd[1] === up[1]} onClick={() => void create()}>
          <Icon name="file-spreadsheet" size={14} />{busy ? 'Writing…' : 'Create workbook…'}</button></div>
    </div>
  </div>;
}

// ================================================================================================ import wizard
function WorkbookWizard() {
  const w = useWb((x) => x);
  const st = w.st;
  const root = useRef<HTMLDivElement>(null);
  const canGo = (n: number) => n === 1 || st.loaded;
  useLayoutEffect(() => {
    const back = document.activeElement as HTMLElement | null;
    root.current?.querySelector<HTMLElement>('[data-autofocus], input, button.primary')?.focus();
    return () => { back?.focus?.(); };
  }, []);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key !== 'Escape' || files.get().pathDialog || !wb.get().open) return;
      e.stopPropagation();
      wbApi.close();
    };
    window.addEventListener('keydown', onKey, true);
    return () => window.removeEventListener('keydown', onKey, true);
  }, []);
  return <div class="stepwiz" ref={root} role="dialog" aria-modal="true" aria-label="Import hardpoint workbook" data-testid="workbook-wizard">
    <div class="sw-head">
      <span class="sw-title"><Icon name="table-import" size={16} />Import hardpoint workbook</span>
      <div class="ptabs sw-steps" role="tablist" aria-label="Import steps">
        {STEPS.map((s) => <button role="tab" aria-selected={w.step === s.n} disabled={!canGo(s.n)} data-testid={`wb-step-${s.n}`}
          onClick={() => wb.set({ step: s.n })}>{s.n} {s.label}</button>)}
      </div>
      <span class="sw-file muted" title={st.path}>{st.path ? st.path.split(/[\\/]/).pop() : ''}</span>
      <button class="iconbtn" aria-label="Close the workbook import" data-testid="wb-close" onClick={() => wbApi.close()}><Icon name="x" size={14} /></button>
    </div>
    <div class="sw-body">
      <section class="panel sw-side" aria-label={STEPS[w.step - 1].label}>
        {w.step === 1 && <StepWorkbook />}
        {w.step === 2 && <StepPoints />}
        {w.step === 3 && <StepSave />}
      </section>
      <section class="panel sw-view" aria-label="Corner diagram"><Diagram /></section>
    </div>
    <div class="sw-foot">
      <span class="sw-status" role="status" data-testid="wb-status">{w.busy}</span>
      {w.error && <span class="err sw-err" role="alert" data-testid="wb-error" title={w.error}>{w.error}</span>}
      <button class="btn" disabled={!!w.busy || !st.loaded} data-testid="wb-reload" title="After fixing the workbook in Excel and saving it"
        onClick={() => void wbApi.reload()}><Icon name="refresh" size={14} />Read again</button>
      <button class="btn" disabled={w.step === 1 || !!w.busy} data-testid="wb-back" onClick={() => wb.set({ step: (w.step - 1) as any })}><Icon name="arrow-left" size={14} />Back</button>
      {w.step < 3 && <button class="btn primary" data-testid="wb-next" disabled={!!w.busy || !canGo(w.step + 1)}
        onClick={() => wb.set({ step: (w.step + 1) as any })}>Next<Icon name="arrow-right" size={14} /></button>}
    </div>
  </div>;
}

function setupValue(st: any, key: string) { return (st.setup ?? []).find((x: any) => x.key === key)?.value; }

function StepWorkbook() {
  const w = useWb((x) => x);
  const st = w.st;
  const [path, setPath] = useState(st.path ?? '');
  const read = async (p: string) => { const s = await wbApi.load(p); if (s && s.summary && s.summary.missing === 0 && !(s.problems ?? []).some((i) => i.severity === 'error')) wb.set({ step: 3 }); else if (s) wb.set({ step: 2 }); };
  const setupIssues = (st.problems ?? []).filter((i) => i.goto.step === 1);
  return <div class="sw-scroll">
    <p class="sw-intro">Read a filled suspkin hardpoint workbook (File, New hardpoint workbook… makes one), or the team's old suspension input sheet:
      the file tells which it is. Nothing is changed in the workbook; fix a problem in Excel, save it, and click Read again.</p>
    <div class="sw-lab"><span>Workbook</span><div class="atools">
      <input class="field" value={path} placeholder="C:\cars\hardpoint_workbook.xlsx" data-testid="wb-path" data-autofocus
        onInput={(e) => setPath((e.target as HTMLInputElement).value)} onKeyDown={(e) => { if (e.key === 'Enter' && path.trim()) void read(path.trim()); }} />
      <button type="button" class="btn" data-testid="wb-browse" onClick={async () => {
        const v = await askPath('Import hardpoint workbook', 'Hardpoint workbook (.xlsx)', path, 'open', XLSX_FILTERS); if (v) { setPath(v); void read(v); } }}>Browse…</button>
    </div></div>
    <div class="actions"><button class={`btn${st.loaded ? '' : ' primary'}`} disabled={!path.trim() || !!w.busy} data-testid="wb-read" onClick={() => void read(path.trim())}>Read the workbook</button></div>
    {st.loaded && <div class="grid2 sw-grid" data-testid="wb-info">
      <span class="gc l">Format</span><span class="gc" data-testid="wb-kind">{st.kind === 'team' ? "The team's old suspension input sheet" : 'suspkin hardpoint workbook'}</span>
      <span class="gc l">Car</span><span class="gc">{st.car}</span>
      {st.kind === 'suspkin' && <>
        <span class="gc l">Units and axes</span><span class="gc">{String(setupValue(st, 'units') ?? '?')}, CAD forward {String(setupValue(st, 'forward') ?? '?')}, up {String(setupValue(st, 'up') ?? '?')}</span>
        <span class="gc l">Right side</span><span class="gc">{String(setupValue(st, 'mirror')).toLowerCase() === 'yes' ? 'mirrors the left' : 'typed'}</span></>}
      {(['front', 'rear'] as const).map((ax) => <><span class="gc l">{ax === 'front' ? 'Front' : 'Rear'}</span><span class="gc">{layoutWords(st.topology?.[ax])}</span></>)}
      <span class="gc l">Points</span><span class="gc" data-testid="wb-found">{st.summary?.found ?? 0} given, {st.summary?.missing ?? 0} missing{st.summary?.assumed ? `, ${st.summary.assumed} assumed` : ''}{st.summary?.skipped ? `, ${st.summary.skipped} skipped` : ''}</span>
    </div>}
    {setupIssues.length > 0 && <><div class="subhead">On the Setup sheet</div><ul class="sw-issues small" data-testid="wb-setup-issues">{setupIssues.map((i) => <IssueRow i={i} />)}</ul></>}
  </div>;
}

function layoutWords(t: any): string {
  if (!t) return '-';
  const s = String(t.suspension ?? '').replace(/_/g, ' ');
  if (t.suspension !== 'double_wishbone') return s[0]?.toUpperCase() + s.slice(1);
  const rod = t.rod?.type && t.rod.type !== 'none' ? `${t.rod.type === 'pullrod' ? 'pullrod' : 'pushrod'} on the ${String(t.rod.attach).replace('_', ' ')}` : 'direct-acting damper';
  const dmp = t.damper?.attach && t.damper.attach !== 'rocker' && t.damper.attach !== 'none' ? `, damper on the ${String(t.damper.attach).replace('_', ' ')}` : t.damper?.attach === 'none' ? ', no damper' : '';
  return `Double wishbone, ${rod}${dmp}, ${isToe(t) ? 'toe link (fixed, no steering)' : 'steering rack'}`;
}

function rowStatus(r: WbRow) {
  if (r.status === 'missing') return r.reason && !/^not in the workbook/.test(r.reason) ? 'To fix' : 'Missing';
  if (r.how === 'assumed') return 'Assumed';
  if (r.status === 'skipped') return r.how === 'mirror' ? 'Mirrored' : 'Skipped';
  return 'Given';
}
function RowIcon(p: { r: WbRow }) {
  const r = p.r;
  if (r.status === 'missing') return <Icon name="circle-x" size={14} class="sev-critical" />;
  if (r.how === 'assumed' || r.status === 'skipped') return <Icon name="circle-dashed" size={14} />;
  return <Icon name="circle-check" size={14} class="sev-ok" />;
}

function StepPoints() {
  const w = useWb((x) => x);
  const st = w.st;
  const corners = Object.keys(st.corners ?? {});
  const cs = st.corners?.[w.corner];
  const top = cs ? st.topology?.[cs.axle] : undefined;
  const rows = cs?.rows ?? [];
  const sel = rows.find((r) => r.key === w.key) ?? null;
  const missing = corners.flatMap((c) => st.corners![c].rows.filter((r) => r.status === 'missing').map((r) => [c, r] as const));
  const steerOnly = (['front', 'rear'] as const).filter((ax) => {
    const m = missing.filter(([c]) => st.corners![c].axle === ax);
    return m.length > 0 && m.every(([, r]) => r.skip === 'steering' && !/partial|not a number|formula/.test(r.reason));
  });
  return <div class="sw-points">
    <div class="ptabs sw-corners" role="tablist" aria-label="Corners">
      {corners.map((c) => { const k = st.corners![c]; const d = k.rows.filter((r) => r.status === 'confirmed').length;
        return <button role="tab" aria-selected={w.corner === c} data-testid={`wb-corner-${c}`} onClick={() => wb.set({ corner: c, key: null })}>
          {c} <span class="muted small">&nbsp;{k.mirrored ? 'mirrored' : `${d}/${k.rows.length}`}</span></button>; })}
    </div>
    <div class="atools"><span class="small" data-testid="wb-summary">{st.summary?.found ?? 0} given, {st.summary?.missing ?? 0} missing or to fix{st.summary?.assumed ? `, ${st.summary.assumed} assumed` : ''}{st.summary?.skipped ? `, ${st.summary.skipped} skipped` : ''}</span>
      {missing.length === 0 && <button class="btn primary" data-testid="wb-to-check" disabled={!!w.busy} onClick={() => wb.set({ step: 3 })}>Check and save<Icon name="arrow-right" size={14} /></button>}
    </div>
    {missing.length > 0 && <div class="sw-note warn small" data-testid="wb-missing"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>Not in the workbook or to fix:{' '}
      {corners.filter((c) => missing.some(([k]) => k === c)).map((c) => `${c} ${missing.filter(([k]) => k === c).map(([, r]) => r.key).join(', ')}`).join('; ')}.
      Type them in Excel (the cell is in each row), save, and click Read again.{' '}
      <button class="btn tbtn" data-testid="wb-missing-next" onClick={() => wb.set({ corner: missing[0][0], key: missing[0][1].key })}>Go to {missing[0][0]} {plainName(missing[0][1].key, st.topology?.[st.corners![missing[0][0]].axle])}</button>
      {steerOnly.map((ax) => <> <button class="btn tbtn" data-testid={`wb-skip-steering-${ax}`} disabled={!!w.busy}
        onClick={() => { const m = missing.find(([c]) => st.corners![c].axle === ax)!; void wbApi.skip(m[0], m[1].key); }}>
        Skip the {isToe(st.topology?.[ax]) ? `${ax} toe links (fixed, no steering)` : `${ax} steering`}: not designed yet</button></>)}</span></div>}
    {cs?.mirrored && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>This corner is the mirror image of the left one (Setup: Right side: mirror the left).
      Points typed here are used for the symmetry check only.</span></div>}
    <div class="sw-table">
      <table class="cmptab sw-rows" data-testid="wb-rows" aria-label={`Hardpoints of the ${CORNER_LABEL[w.corner] ?? w.corner} corner`}>
        <thead><tr><th>Status</th><th>Point</th><th>Cell</th><th class="num">x</th><th class="num">y</th><th class="num">z</th></tr></thead>
        <tbody>{rows.map((r) => <tr class={r.key === w.key ? 'sel' : ''} tabIndex={0} data-key={r.key} data-testid={`wb-row-${r.key}`} aria-selected={r.key === w.key}
          onClick={() => wb.set({ key: r.key })} onFocus={() => { if (wb.get().key !== r.key) wb.set({ key: r.key }); }}>
          <td class="st"><RowIcon r={r} /><span>{rowStatus(r)}</span></td>
          <td title={r.what}><b>{plainName(r.key, top)}</b> <span class="muted">{r.key}</span></td>
          <td class="muted small">{r.cell}</td>
          <td class="num">{n2(r.vehicle?.[0])}</td><td class="num">{n2(r.vehicle?.[1])}</td><td class="num">{n2(r.vehicle?.[2])}</td>
        </tr>)}</tbody>
      </table>
    </div>
    {sel ? <div class="sw-detail" data-testid="wb-detail">
      <div class="sw-dhead"><b>{plainName(sel.key, top)}</b><span class="muted">{sel.key}, {CORNER_LABEL[w.corner]}</span></div>
      <div class="small">{sel.what}</div>
      {sel.cell && <div class="small">In the workbook: <b data-testid="wb-detail-cell">{sel.cell}</b>{sel.note ? `, source note: ${sel.note}` : ''}</div>}
      {sel.reason && <div class={`sw-note small${sel.status === 'missing' ? ' warn' : ''}`}><Icon name={sel.status === 'missing' ? 'alert-triangle' : 'info-circle'} size={14} class={sel.status === 'missing' ? 'sev-warning' : ''} /><span>{sel.reason[0].toUpperCase() + sel.reason.slice(1)}.</span></div>}
      {sel.vehicle && <div class="small muted">Vehicle frame (x forward, y left, z up): {sel.vehicle.map((v) => v.toFixed(3)).join(', ')} mm</div>}
      <div class="actions">
        {sel.skip && sel.status === 'missing' && <button class="btn" data-testid="wb-skip" disabled={!!w.busy} onClick={() => void wbApi.skip(w.corner, sel.key)}>
          {sel.skip === 'steering' ? (isToe(top) ? 'Skip the toe links (fixed, no steering): not designed yet' : 'Skip the steering: not designed yet') : sel.skip === 'damper' ? 'Skip the damper: not designed yet' : 'Skip: mirror the left side'}</button>}
        {(sel.how === 'assumed' || (sel.status === 'skipped' && sel.how !== 'mirror') || (sel.how === 'mirror' && sel.skip === 'symmetry')) && <button class="btn" data-testid="wb-unskip" disabled={!!w.busy}
          onClick={() => void wbApi.skip(w.corner, sel.key, true)}>Put back</button>}
      </div>
    </div> : <div class="sw-detail muted">Select a hardpoint to see where it is in the workbook.</div>}
  </div>;
}

function IssueRow(p: { i: WbIssue }) {
  const i = p.i;
  const top = useWb((w) => (i.axle ? w.st.topology?.[i.axle] : i.goto.corner ? w.st.topology?.[i.goto.corner.startsWith('F') ? 'front' : 'rear'] : undefined));
  const row = useWb((w) => (i.goto.corner && i.goto.key ? w.st.corners?.[i.goto.corner]?.rows.find((r) => r.key === i.goto.key) : undefined));
  const busy = useWb((w) => w.busy);
  const err = i.severity === 'error';
  const where = i.goto.corner && i.goto.key ? `${i.goto.corner} ${named(i.goto.key)}` : i.goto.corner ?? (i.goto.step === 1 ? 'Setup' : 'the corner');
  return <li class="sw-issue" data-testid="wb-issue">
    <Icon name={err ? 'circle-x' : 'alert-triangle'} size={14} class={err ? 'sev-critical' : 'sev-warning'} />
    <span><span class={err ? 'vcrit' : ''}>{i.axle ? `${i.axle === 'front' ? 'Front' : 'Rear'}: ` : ''}{spellOut(i.text, top)}.</span> <span class="muted">{spellOut(i.fix, top)}</span>
      {' '}<button class={`btn tbtn${err ? ' fixbtn' : ''}`} data-testid="wb-issue-goto" onClick={() => wbApi.goTo(i.goto)}>{err ? 'Fix: go to' : 'Go to'} {where}</button>
      {err && row && row.skip && row.status === 'missing' && <> <button class="btn tbtn" data-testid="wb-issue-skip" disabled={!!busy}
        onClick={() => void wbApi.skip(i.goto.corner!, i.goto.key!)}>{row.skip === 'steering' ? (isToe(top) ? 'Skip the toe links (fixed, no steering): not designed yet' : 'Skip the steering: not designed yet') : 'Skip: not designed yet'}</button></>}</span></li>;
}

function StepSave() {
  const w = useWb((x) => x);
  const v = w.validation;
  const [more, setMore] = useState(false);
  useEffect(() => { if (!wb.get().validation) void wbApi.validate(); }, []);
  const issues: WbIssue[] = v?.issues ?? [];
  const errs = issues.filter((i) => i.severity === 'error');
  const notes = issues.filter((i) => i.severity !== 'error');
  const assumed: string[] = v?.assumed ?? [];
  const s = w.st.summary;
  const save = async () => {
    const stem = (w.st.car ?? 'car').replace(/[^\w.-]+/g, '_');
    const p = await askPath('Save the imported car', 'Project file (the front and rear hardpoint files are written beside it)', fullPath(`${stem}.yaml`, dirOf(w.st.path ?? '')), 'save');
    if (!p) return;
    try {
      let out: any;
      try { out = await wbApi.exportOpen(p); } catch (e: any) {
        if (!/already exist/.test(e.message) || !(await ask(e.message, 'Save the imported car'))) throw e;
        out = await wbApi.exportOpen(p, true);
      }
      const { kin } = await import('../kin');
      await kin.reload();
      const { rememberProject } = await import('../welcome');
      rememberProject({ path: out.path }, store.get().model!);
      store.set({ start: false, openDialog: false, tab: 'kinematics', message: `Imported ${out.path.split(/[\\/]/).pop()}: ${out.written.length} files written` });
      wbApi.close();
      if (((store.get().model as any)?.car_data?.missing ?? []).length) store.set({ carDataOffer: true });
    } catch (e: any) { wb.set({ error: e.message || String(e) }); }
  };
  return <div class="sw-scroll">
    <div class="subhead">Checks</div>
    {!v ? (w.busy ? <div class="muted">Running the checks…</div>
      : <div data-testid="wb-validation-failed"><div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>The checks did not finish{w.error ? `: ${w.error}` : ''}</span></div>
        <div class="actions"><button class="btn" onClick={() => void wbApi.validate()}><Icon name="refresh" size={14} />Run the checks again</button></div></div>)
      : <div data-testid="wb-validation">
        {v.ok ? <div class="sw-ok" data-testid="wb-ok"><Icon name="circle-check" size={15} class="sev-ok" />Every check passed: the corners assemble and move through bump and steer</div>
          : <div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>{v.errors.length} problem{v.errors.length === 1 ? '' : 's'} to fix before saving</span></div>}
        {errs.length > 0 && <ul class="sw-issues small" data-testid="wb-issues">{errs.map((i) => <IssueRow i={i} />)}</ul>}
      </div>}
    {assumed.length > 0 && <div class="sw-note small" data-testid="wb-assumed-line"><Icon name="info-circle" size={14} />
      <span><b>Assumed or skipped:</b> {assumed.join('; ')}.</span></div>}
    {s && <div class="sw-note small" data-testid="wb-found-line"><Icon name="circle-check" size={14} class="sev-ok" />
      <span>{s.found} point{s.found === 1 ? '' : 's'} read from the workbook{s.missing ? `, ${s.missing} missing or to fix` : ''}{s.assumed ? `, ${s.assumed} assumed` : ''}{s.skipped ? `, ${s.skipped} skipped` : ''}.{' '}
        {notes.length > 0 && <button class="btn tbtn" aria-expanded={more} data-testid="wb-more" onClick={() => setMore(!more)}>{more ? 'Hide' : `Show ${notes.length} note${notes.length === 1 ? '' : 's'}`}</button>}</span></div>}
    {more && <div class="sw-more" data-testid="wb-more-box">
      <ul class="sw-issues small" data-testid="wb-notes">{notes.map((i) => <IssueRow i={i} />)}</ul>
      {Object.entries<any>(v?.axles ?? {}).map(([ax, a]) => <div class="small sw-axcheck">
        <b>{ax === 'front' ? 'Front' : 'Rear'}</b> {a.kinematics?.bump_ok ?? ''}{a.kinematics?.rack_ok ? `; ${a.kinematics.rack_ok}` : ''}
        {a.kinematics?.design ? `; camber ${n2(a.kinematics.design.camber_deg)} deg, toe ${n2(a.kinematics.design.toe_deg)} deg at design` : ''}</div>)}
    </div>}
    <div class="actions sw-save">
      <button class="btn" onClick={() => void wbApi.validate()} disabled={!!w.busy}><Icon name="refresh" size={14} />Run the checks again</button>
      <button class="btn primary" data-testid="wb-save" disabled={!v?.ok || !!w.busy} onClick={() => void save()}><Icon name="device-floppy" size={14} />Save hardpoints and project…</button>
    </div>
  </div>;
}

function Diagram() {
  const w = useWb((x) => x);
  const st = w.st;
  const cs = st.corners?.[w.corner];
  const top = cs ? st.topology?.[cs.axle] : undefined;
  if (!st.loaded || !cs) return <div class="sw-empty muted">Read a workbook to see its corners: every hardpoint, where it is on the car, and which ones are missing.</div>;
  if (top?.suspension !== 'double_wishbone') return <div class="sw-empty muted">The corner diagram is drawn for a double wishbone; this axle is a {String(top?.suspension ?? '').replace(/_/g, ' ')}.</div>;
  return <div class="sw-dwrap"><CornerDiagram rows={cs.rows} selected={w.key} corner={w.corner} top={top} from="the workbook"
    onPick={(k) => { wb.set({ key: k }); if (w.step !== 2) wb.set({ step: 2 }); }} /></div>;
}
