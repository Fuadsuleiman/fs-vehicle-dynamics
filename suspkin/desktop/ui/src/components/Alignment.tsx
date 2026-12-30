// Alignment panel (Kinematics tab, bottom panel): per corner the static camber, toe, caster and ride height, and the
// adjusters that set them (camber shims, tie rod or toe link turns, push or pullrod turns, caster spacers). Typing an
// adjuster applies it; typing a value into a readout solves the adjuster that reaches it (suspkin/alignment). Corners
// follow their axle unless unlinked. Every change is undoable (Ctrl+Z) and saved in the project as a named setup.
import { useEffect, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { alignApi, useAlign, type AlignCorner } from '../align';
import { CORNERS, CORNER_NAME, fmt, store, useStore } from '../store';
import { ask, askPath, fullPath } from '../files';
import { RideHeights } from './Ground';

type Row = { key: string; label: string; unit: string; nd: number; kind: 'readout' | 'setting'; target?: string; when?: (c: AlignCorner, adj: any) => boolean };

const ROWS: Row[] = [
  { key: 'camber_deg', label: 'Camber', unit: 'deg', nd: 3, kind: 'readout', target: 'camber_shim_mm' },
  { key: 'toe_deg', label: 'Toe (in positive)', unit: 'deg', nd: 3, kind: 'readout', target: 'toe_turns' },
  { key: 'caster_deg', label: 'Caster', unit: 'deg', nd: 3, kind: 'readout', target: 'caster_mm' },
  { key: 'ride_height_mm', label: 'Ride height change', unit: 'mm', nd: 2, kind: 'readout', target: 'rod_turns' },
  { key: 'kpi_deg', label: 'KPI', unit: 'deg', nd: 3, kind: 'readout' },
  { key: 'camber_shim_mm', label: 'Camber shims', unit: 'mm', nd: 2, kind: 'setting' },
  { key: 'toe_turns', label: 'Tie rod or toe link', unit: 'turns', nd: 2, kind: 'setting' },
  { key: 'rod_turns', label: 'Push or pullrod', unit: 'turns', nd: 2, kind: 'setting', when: (_c, adj) => adj?.has_rod },
  { key: 'caster_mm', label: 'Caster spacers', unit: 'mm', nd: 2, kind: 'setting', when: (_c, adj) => !!adj?.caster },
];

/** What a readout row can be solved with on this axle ('' when it cannot be typed as a target). */
function targetOk(r: Row, adj: any): boolean {
  if (!r.target || !adj?.supported) return false;
  if (r.target === 'caster_mm') return !!adj.caster;
  if (r.target === 'rod_turns') return !!adj.has_rod;
  return true;
}

function Cell(p: { value: number | null | undefined; nd: number; label: string; testid: string; disabled: boolean; title: string;
  onCommit: (v: number) => void }) {
  const [v, setV] = useState<string | null>(null);
  const shown = fmt(p.value ?? null, p.nd);
  return <input class="gin num" aria-label={p.label} title={p.title} data-testid={p.testid} disabled={p.disabled}
    value={v ?? shown} onFocus={() => setV(shown)} onInput={(e) => setV((e.target as HTMLInputElement).value)} onBlur={() => setV(null)}
    onKeyDown={(e) => {
      if (e.key === 'Enter') {
        const t = (e.target as HTMLInputElement).value.trim();
        const x = parseFloat(t);
        if (t !== shown && isFinite(x)) p.onCommit(x);
        setV(null); (e.target as HTMLInputElement).blur();
      }
      if (e.key === 'Escape') { setV(null); (e.target as HTMLInputElement).blur(); }
    }} />;
}

export function AlignmentPanel() {
  const st = useAlign((s) => s.state);
  const busy = useAlign((s) => s.busy);
  const err = useAlign((s) => s.error);
  const solved = useAlign((s) => s.solved);
  const model = useStore((s) => s.model);
  const [adjOpen, setAdjOpen] = useState(false);
  useEffect(() => { if (model && !st) void alignApi.load(); }, [model?.generation]);
  if (!model) return <div class="empty">Open a car to set its alignment.</div>;
  if (!st) return <div class="empty">{err || 'Reading the alignment…'}</div>;
  const names = Object.keys(st.setups);
  const newSetup = async () => {
    const n = await askName('New setup', 'Name of the new setup (a copy of the current one)', '');
    if (n) await alignApi.act({ action: 'new', name: n }, true, `Setup ${n} created from ${st.active}`);
  };
  const rename = async () => {
    const n = await askName('Rename setup', `New name of ${st.active}`, st.active);
    if (n && n !== st.active) await alignApi.act({ action: 'rename', name: st.active, to: n });
  };
  const del = async () => {
    if (!(await ask(`Delete the setup ${st.active}? The geometry goes back to the setup that stays active.`, 'Delete setup'))) return;
    await alignApi.act({ action: 'delete', name: st.active });
  };
  return <div class="apanel" data-testid="align-panel">
    <div class="atools">
      <label>Setup <select value={st.active} aria-label="Named setup" data-testid="align-setup" disabled={busy}
        onChange={(e) => void alignApi.act({ action: 'select', name: (e.target as HTMLSelectElement).value })}>
        {names.map((n) => <option value={n}>{n}</option>)}</select></label>
      <button class="btn" data-testid="align-new" disabled={busy} onClick={() => void newSetup()}><Icon name="plus" size={14} />New</button>
      <button class="btn" disabled={busy || st.active === 'baseline'} title={st.active === 'baseline' ? 'The baseline is the CAD geometry' : ''} onClick={() => void rename()}>Rename</button>
      <button class="btn" disabled={busy || st.active === 'baseline'} title={st.active === 'baseline' ? 'The baseline is the CAD geometry' : ''} onClick={() => void del()}><Icon name="trash" size={14} />Delete</button>
      <button class="btn" data-testid="align-reset" disabled={busy} title="Every adjuster of this setup back to its CAD setting"
        onClick={() => void alignApi.act({ action: 'reset' }, true, `Setup ${st.active} reset to the CAD geometry`)}>Reset to baseline</button>
      <button class="btn" data-testid="align-sheet" onClick={() => store.set({ setupSheetDialog: true })}><Icon name="clipboard-list" size={14} />Setup sheet</button>
      <button class="btn" data-testid="align-cardata" onClick={() => store.set({ carData: {} })}><Icon name="forms" size={14} />Car data</button>
      <button class="btn" aria-pressed={adjOpen} data-testid="align-adjusters" onClick={() => setAdjOpen(!adjOpen)}><Icon name="tool" size={14} />Adjusters</button>
      <span class="muted" data-testid="align-status">{busy ? 'Solving…' : st.summary.label}</span>
    </div>
    {err && <div class="err" style={{ padding: '2px 8px' }} data-testid="align-error">{err}</div>}
    <RideHeights />
    {st.active === 'baseline' && <div class="small muted" style={{ padding: '2px 8px' }} data-testid="align-baseline-note">The baseline is the CAD geometry: the first change makes a new setup from it.</div>}
    {st.summary.unlinked_right.length > 0 && <div class="asym" data-testid="align-asym">
      <Icon name="alert-triangle" size={14} class={st.summary.symmetric ? 'sev-warning' : 'sev-critical'} />
      <span>{st.summary.notes.find((n) => /set on its own|Symmetric approximation/.test(n))}</span>
      <button class="btn" data-testid="align-symmetric" disabled={busy} onClick={() => void alignApi.act({ action: 'symmetric', accept: !st.summary.symmetric })}>
        {st.summary.symmetric ? 'Withdraw the approximation' : 'Use the left setting for both sides (symmetric approximation)'}</button>
    </div>}
    <div class="ascroll">
      {adjOpen && <Adjusters />}
      <table class="findings align" data-testid="align-table">
        <thead><tr><th>At the design pose</th>
          {CORNERS.map((c) => <th class="val"><span class="ch">{CORNER_NAME[c]}
            <button class="iconbtn tiny" data-testid={`align-link-${c}`} aria-pressed={!st.corners[c].linked}
              title={st.corners[c].linked ? 'Follows its axle (both sides together). Unlink to set this corner on its own' : 'Set on its own. Link to follow the axle again'}
              aria-label={st.corners[c].linked ? `Unlink ${CORNER_NAME[c]}` : `Link ${CORNER_NAME[c]}`} disabled={busy}
              onClick={() => void alignApi.act({ action: st.corners[c].linked ? 'unlink' : 'link', corner: c })}>
              <Icon name={st.corners[c].linked ? 'link' : 'unlink'} size={13} /></button></span></th>)}
          <th /></tr></thead>
        <tbody>
          {ROWS.map((r) => {
            const anyShown = CORNERS.some((c) => !r.when || r.when(st.corners[c], st.adjusters[st.corners[c].axle]));
            if (!anyShown) return null;
            return <tr>
              <td>{r.label}{r.kind === 'setting' && <span class="muted"> (change from CAD)</span>}</td>
              {CORNERS.map((c) => {
                const k = st.corners[c];
                const adj = st.adjusters[k.axle];
                if (r.when && !r.when(k, adj)) return <td class="muted">-</td>;
                if (r.kind === 'readout') {
                  const v = k.readouts?.[r.key as keyof typeof k.readouts];
                  const d = k.diff?.[r.key as keyof typeof k.diff];
                  const can = targetOk(r, adj);
                  return <td class="acell">
                    <Cell value={v} nd={r.nd} label={`${CORNER_NAME[c]} ${r.label} in ${r.unit}`} testid={`align-${c}-${r.key}`} disabled={busy || !can}
                      title={can ? `Type a target and press Enter: the ${r.target === 'camber_shim_mm' ? 'shims are' : r.target === 'toe_turns' ? 'tie rod turns are' : r.target === 'rod_turns' ? 'rod turns are' : 'spacers are'} solved` : ''}
                      onCommit={(x) => void alignApi.solve(c, r.key, x)} />
                    <span class="sub" data-testid={`align-${c}-${r.key}-diff`}>{d === null || d === undefined || Math.abs(d) < 0.5 * Math.pow(10, -r.nd) ? 'as CAD' : `${d > 0 ? '+' : ''}${fmt(d, r.nd)} vs CAD`}</span>
                  </td>;
                }
                const v = k.settings[r.key];
                return <td class="acell">
                  <Cell value={v} nd={r.nd} label={`${CORNER_NAME[c]} ${r.label} in ${r.unit}`} testid={`align-${c}-${r.key}`} disabled={busy || !adj?.supported}
                    title={`${r.label}: ${r.unit} from the CAD; Enter applies`} onCommit={(x) => void alignApi.set(c, r.key, x)} />
                  <span class="sub" data-testid={`align-${c}-${r.key}-garage`}>{k.garage[r.key] ?? ''}</span>
                </td>;
              })}
              <td class="muted">{r.unit}</td>
            </tr>;
          })}
        </tbody>
      </table>
      {solved && <div class="small" style={{ padding: '4px 8px' }} data-testid="align-solved">Solved: {Object.entries(solved.garage).map(([k, t]) => `${label(k)} ${t}`).join('; ')}</div>}
      {[...st.summary.notes, ...Object.values(st.corners).map((c) => c.error).filter(Boolean)].filter((v, i, a) => a.indexOf(v) === i).map((n) =>
        <div class="small muted" style={{ padding: '2px 8px' }}>{n}</div>)}
      <div class="small muted" style={{ padding: '2px 8px 6px' }}>Camber and caster relative to the body. The adjusters re-assemble the corner with the
        spring held at its CAD length, so a shim or a turn also moves the ride height a little. Shims are at the upper ball joint, on the wishbone side.</div>
    </div>
  </div>;
}

const label = (k: string) => ({ camber_shim_mm: 'camber shims', toe_turns: 'toe', rod_turns: 'rod', caster_mm: 'caster spacers' } as Record<string, string>)[k] ?? k;

/** The axles' adjuster declarations: shim thickness, CAD stack, thread pitches, caster spacers. */
function Adjusters() {
  const st = useAlign((s) => s.state)!;
  const busy = useAlign((s) => s.busy);
  // only the changed key goes to the engine, which merges it into the declaration (a declared range or axis stays);
  // null removes a key, or the caster spacers
  const put = (ax: 'front' | 'rear', name: string, key: string, v: any) => {
    const spec = name === 'caster' && key === 'on' ? { caster: v ? { spacer_mm: 2.0 } : null } : { [name]: { [key]: v === undefined ? null : v } };
    void alignApi.act({ action: 'adjusters', axle: ax, adjusters: spec }, true, `${ax} adjusters changed`);
  };
  const thread = (ax: 'front' | 'rear', name: 'toe_link' | 'rod', v: string, lab: string) =>
    <label>{lab}<select aria-label={`${ax} ${lab}`} data-testid={`adj-${ax}-${name}-thread`} disabled={busy} value={v ?? 'single'}
      onChange={(e) => put(ax, name, 'thread', (e.target as HTMLSelectElement).value)}>
      <option value="single">single rod end</option><option value="turnbuckle">turnbuckle (2x pitch per turn)</option></select></label>;
  const num = (ax: 'front' | 'rear', name: string, key: string, v: number | null, lab: string, allowEmpty = false) =>
    <label>{lab}<input class="field num" style={{ width: '58px' }} aria-label={`${ax} ${lab}`} data-testid={`adj-${ax}-${name}-${key}`} disabled={busy}
      value={v === null || v === undefined ? '' : String(v)} onChange={(e) => {
        const t = (e.target as HTMLInputElement).value.trim();
        if (t === '' && allowEmpty) { put(ax, name, key, undefined); return; }
        const x = parseFloat(t); if (isFinite(x) && x >= 0) put(ax, name, key, x);
      }} /></label>;
  return <div data-testid="align-adjusters-form">
    {(['front', 'rear'] as const).map((ax) => {
      const a = st.adjusters[ax];
      return <div class="atools">
        <b style={{ width: '40px' }}>{ax === 'front' ? 'Front' : 'Rear'}</b>
        {!a.supported ? <span class="muted">{a.reason}</span> : <>
          {num(ax, 'camber_shim', 'shim_mm', a.camber_shim.shim_mm, 'Shim mm')}
          {num(ax, 'camber_shim', 'stack_mm', a.camber_shim.stack_mm, 'CAD stack mm', true)}
          {num(ax, 'toe_link', 'pitch_mm', a.toe_link.pitch_mm, `${a.toe_link_kind === 'tie rod' ? 'Tie rod' : 'Toe link'} pitch mm`)}
          {thread(ax, 'toe_link', a.toe_link.thread, 'thread')}
          {a.has_rod && num(ax, 'rod', 'pitch_mm', a.rod.pitch_mm, `${a.rod_kind === 'pullrod' ? 'Pullrod' : 'Pushrod'} pitch mm`)}
          {a.has_rod && thread(ax, 'rod', a.rod.thread, 'thread')}
          <label class="chk"><input type="checkbox" checked={!!a.caster} data-testid={`adj-${ax}-caster`} disabled={busy}
            onChange={(e) => put(ax, 'caster', 'on', (e.target as HTMLInputElement).checked)} />Caster spacers</label>
          {a.caster && num(ax, 'caster', 'spacer_mm', a.caster.spacer_mm, 'Spacer mm')}
          <span class="muted small">Shim axis: {a.camber_shim.axis ? `[${a.camber_shim.axis.join(', ')}]` : 'the upper wishbone\'s outboard direction'}.
            One turn of a single rod end changes the link by the pitch, a turnbuckle by twice it.</span>
        </>}
      </div>;
    })}
  </div>;
}

/** A small name prompt (the PathDialog of Chrome is for paths). */
function askName(title: string, labelText: string, value: string): Promise<string | null> {
  return new Promise((resolve) => { nameAsk.set({ title, label: labelText, value, resolve }); });
}
type NameAsk = { title: string; label: string; value: string; resolve: (v: string | null) => void } | null;
const nameAsk = { s: null as NameAsk, ls: new Set<() => void>(), set(v: NameAsk) { this.s = v; this.ls.forEach((l) => l()); } };

export function NameDialog() {
  const [, force] = useState(0);
  useEffect(() => { const l = () => force((x) => x + 1); nameAsk.ls.add(l); return () => { nameAsk.ls.delete(l); }; }, []);
  const a = nameAsk.s;
  return a ? <NameForm a={a} /> : null;
}

/** The form of one question. It is made when the question is asked, so the field starts from the proposed name
 *  at once: setting it a frame later (in an effect) wiped what was typed in that frame. */
function NameForm({ a }: { a: NonNullable<NameAsk> }) {
  const [v, setV] = useState(a.value);
  const done = (x: string | null) => { nameAsk.set(null); a.resolve(x); };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) done(null); }}>
    <div class="dialog" role="dialog" aria-label={a.title} style={{ width: '380px' }}>
      <div class="phead">{a.title}</div>
      <div class="body"><label style={{ gridTemplateColumns: '1fr' }}>{a.label}
        <input class="field" value={v} data-testid="name-field" autoFocus onInput={(e) => setV((e.target as HTMLInputElement).value)}
          onKeyDown={(e) => { if (e.key === 'Enter' && v.trim()) done(v.trim()); if (e.key === 'Escape') done(null); }} /></label></div>
      <div class="row"><button class="btn" onClick={() => done(null)}>Cancel</button>
        <button class="btn primary" data-testid="name-ok" disabled={!v.trim()} onClick={() => done(v.trim())}>OK</button></div>
    </div>
  </div>;
}

/** Export the garage setup sheet (PDF and xlsx) of a named setup. */
export function SetupSheetDialog() {
  const open = useStore((s) => s.setupSheetDialog);
  const name = useStore((s) => s.model?.name ?? 'car');
  const st = useAlign((s) => s.state);
  const [setup, setSetup] = useState('');
  const [path, setPath] = useState('');
  const [busy, setBusy] = useState(false);
  const [res, setRes] = useState<any>(null);
  const [err, setErr] = useState('');
  useEffect(() => { if (open && st) setSetup(st.active); }, [open]);
  if (!open || !st) return null;
  const close = () => { store.set({ setupSheetDialog: false }); setRes(null); setErr(''); };
  const go = async (p: string) => {
    setBusy(true); setErr(''); setRes(null);
    const { api } = await import('../api');
    const body = { path: p, setup };
    try {
      try { setRes(await api('/api/setup_sheet', body)); }
      catch (e: any) {
        if (!/^already exist/.test(e.message)) throw e;
        if (!(await ask(e.message, 'Export setup sheet'))) return;
        setRes(await api('/api/setup_sheet', { ...body, overwrite: true }));
      }
    } catch (e: any) { setErr(e.message); } finally { setBusy(false); }
  };
  const base = `${name.replace(/[^\w.-]+/g, '_')} ${setup.replace(/[^\w.-]+/g, '_')} setup sheet`;
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget && !busy) close(); }}>
    <div class="dialog" role="dialog" aria-label="Export setup sheet" data-testid="sheet-dialog">
      <div class="phead">Export setup sheet<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <div class="muted small">A one-page PDF and a workbook for the garage: per corner the camber, toe, caster and ride height, the shim stack, the rod-end turns, the spring and the anti-roll bar of the setup.</div>
        <label>Setup<select value={setup} data-testid="sheet-setup" onChange={(e) => setSetup((e.target as HTMLSelectElement).value)}>
          {Object.keys(st.setups).map((n) => <option value={n}>{n}</option>)}</select></label>
        <label>File<input class="field" value={path} placeholder={`/path/to/${base}`} data-testid="sheet-path" onInput={(e) => setPath((e.target as HTMLInputElement).value)} /></label>
        <div class="row" style={{ padding: 0, border: 0 }}>
          <button class="btn" disabled={busy} onClick={async () => {
            const p = await askPath('Export setup sheet', 'Setup sheet (PDF; the .xlsx is written beside it)', fullPath(`${base}.pdf`), 'save', [{ name: 'PDF', extensions: ['pdf'] }]);
            if (p) { setPath(p); void go(p); }
          }}>Browse…</button>
          <button class="btn primary" disabled={busy || !path} data-testid="sheet-go" onClick={() => void go(path)}>{busy ? 'Writing…' : 'Export'}</button></div>
        {res && <div class="small" data-testid="sheet-done">Written:<div class="num">{res.pdf}</div><div class="num">{res.xlsx}</div></div>}
        {err && <div class="err">{err}</div>}
      </div>
    </div>
  </div>;
}

