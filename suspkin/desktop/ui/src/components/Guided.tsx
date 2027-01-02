// Guided entry (File, New car step by step…): the hardpoint workbook asked one value at a time. On the left the
// sheet, every row with what was typed; on the right the row in hand, with where to measure it, three fields in the
// team's own CAD frame, a reference drawing of the point and a drawing of the points typed so far. Next, Skip and
// Back move through the rows; a click on any row goes to it. The engine keeps the entry (server/guided.py).
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { ask, askPath, fullPath } from '../files';
import { guided, guidedApi, useGuided, type GCurrent, type GPicture, type GState, type GStep } from '../guided';
import { Icon } from '../icons';
import { store } from '../store';
import { XLSX_FILTERS } from '../workbook';
import { AxleChoice } from './WorkbookImport';
import '../guided.css';

const FAMILY: Record<string, string> = { lower: '--link-lower', upper: '--link-upper', tierod: '--link-tierod', rod: '--link-rod',
  upright: '--text-2', wheel: '--tyre-edge' };

/** What each CAD axis is on the car, from the axis that points forward and the one that points up. */
export function axesWords(forward: string, up: string): Record<string, string> | null {
  const vec = (c: string) => { const v = [0, 0, 0]; const i = 'XYZ'.indexOf(c[1]); if (i < 0) return null; v[i] = c[0] === '-' ? -1 : 1; return v; };
  const f = vec(forward), u = vec(up);
  if (!f || !u || forward[1] === up[1]) return null;
  const left = [u[1] * f[2] - u[2] * f[1], u[2] * f[0] - u[0] * f[2], u[0] * f[1] - u[1] * f[0]];     // up x forward
  const out: Record<string, string> = {};
  'XYZ'.split('').forEach((a, i) => {
    out[a] = f[i] ? (f[i] > 0 ? 'forward' : 'rearward') : u[i] ? (u[i] > 0 ? 'up' : 'down') : left[i] > 0 ? "to the car's left" : "to the car's right";
  });
  return out;
}

const shown = (v: any) => (v === null || v === undefined ? '' : typeof v === 'number' ? String(+v.toFixed(4)) : String(v));

// ================================================================================================ the first page
function GuidedStart() {
  const o = useGuided((s) => s.options);
  const busy = useGuided((s) => s.busy);
  const [front, setFront] = useState<any>(null);
  const [rear, setRear] = useState<any>(null);
  const [units, setUnits] = useState('mm');
  const [fwd, setFwd] = useState('+X');
  const [up, setUp] = useState('+Z');
  const [mirror, setMirror] = useState(true);
  useEffect(() => { if (o && !front) { setFront({ ...o.defaults.front }); setRear({ ...o.defaults.rear }); setUnits(o.defaults.units); setFwd(o.defaults.forward); setUp(o.defaults.up); } }, [o]);
  if (!o || !front || !rear) return <div class="gd-start"><div class="muted">Loading the choices…</div></div>;
  const words = axesWords(fwd, up);
  const w = o.waiting;
  return <div class="gd-start" data-testid="guided-start">
    <div class="gd-startcard">
      <h2>New car, step by step</h2>
      <p class="gd-lead">suspkin asks for one thing at a time: the car's name, each hardpoint as three numbers from your CAD, then the car's own numbers.
        Fill it, skip it, or go back. Everything you type is kept, so you can stop and go on another day.</p>
      {w && <div class="gd-waiting" data-testid="guided-waiting">
        <Icon name="history" size={16} />
        <div><b>{w.name || 'An entry without a name yet'}</b><div class="muted small">{w.done} of {w.total} filled, last touched {w.when}</div></div>
        <button class="btn primary" data-testid="guided-resume" disabled={!!busy} onClick={() => void guidedApi.start({ resume: true })}>Go on with it</button>
        <button class="btn" data-testid="guided-waiting-discard" disabled={!!busy}
          onClick={async () => { if (await ask(`Discard the unfinished entry${w.name ? ` of ${w.name}` : ''}? What was typed is lost.`, 'New car, step by step')) void guidedApi.discard(); }}>Discard</button>
      </div>}
      <h3>What the car has</h3>
      <div class="wb-axles"><AxleChoice ax="front" o={o} v={front} set={setFront} /><AxleChoice ax="rear" o={o} v={rear} set={setRear} /></div>
      <h3>Your CAD</h3>
      <div class="sw-axes small">
        <label>Units<select value={units} data-testid="guided-units" onChange={(e) => setUnits((e.target as HTMLSelectElement).value)}>{o.units.map((u) => <option value={u}>{u}</option>)}</select></label>
        <label>Axis pointing forward<select value={fwd} data-testid="guided-forward" onChange={(e) => setFwd((e.target as HTMLSelectElement).value)}>{o.axes.map((u) => <option value={u}>{u}</option>)}</select></label>
        <label>Axis pointing up<select value={up} data-testid="guided-up" onChange={(e) => setUp((e.target as HTMLSelectElement).value)}>{o.axes.map((u) => <option value={u}>{u}</option>)}</select></label>
      </div>
      {words ? <div class="gd-axes" data-testid="guided-axes">
        {'XYZ'.split('').map((a) => <span><b>{a}</b> points {words[a]}</span>)}
        <span class="muted">Type every coordinate exactly as your CAD shows it: suspkin turns it into its own frame.</span>
      </div> : <div class="err">Choose two different axes for forward and up.</div>}
      <label class="chk"><input type="checkbox" checked={mirror} data-testid="guided-mirror" onChange={(e) => setMirror((e.target as HTMLInputElement).checked)} />The right side mirrors the left (only the left corners are asked for)</label>
      <div class="gd-startrow">
        <button class="btn primary" data-testid="guided-begin" disabled={!!busy || !words}
          onClick={() => void guidedApi.start({ front, rear, units, forward: fwd, up, mirror })}><Icon name="arrow-right" size={14} />{w ? 'Start a new entry' : 'Start'}</button>
        <span class="muted small">{w ? 'A new entry replaces the unfinished one.' : 'At the end suspkin writes a hardpoint workbook of what you typed, checks it and opens the car.'}</span>
      </div>
    </div>
  </div>;
}

// ================================================================================================ the sheet
function StatusIcon(p: { s: GStep }) {
  const s = p.s;
  if (s.warnings.length) return <span class="gd-st warn" title={s.warnings.join(' ')}><Icon name="alert-triangle" size={13} /></span>;
  if (s.status === 'done') return <span class="gd-st done" title="Filled"><Icon name="check" size={13} /></span>;
  if (s.status === 'skipped') return <span class={'gd-st skip' + (s.required ? ' need' : '')} title={s.required ? 'Skipped, but the car needs it' : 'Skipped'}><Icon name="minus" size={13} /></span>;
  return <span class="gd-st todo" />;
}

function Sheet(p: { st: GState }) {
  const st = p.st;
  const host = useRef<HTMLDivElement>(null);
  useLayoutEffect(() => { host.current?.querySelector('tr[aria-current="true"]')?.scrollIntoView({ block: 'nearest' }); }, [st.at]);
  const steps = st.steps ?? [];
  return <section class="panel gd-sheet" aria-label="The sheet">
    <div class="phead"><span>{st.car || 'New car'}</span>
      <span class="muted small" style={{ fontWeight: 400 }} data-testid="guided-progress">{st.progress!.done} of {st.total} filled{st.progress!.skipped ? `, ${st.progress!.skipped} skipped` : ''}{st.progress!.warnings ? `, ${st.progress!.warnings} to look at` : ''}</span></div>
    <div class="gd-scroll" ref={host}>
      <table class="gd-table" data-testid="guided-sheet">
        <thead><tr><th /><th>What</th><th class="num">X</th><th class="num">Y</th><th class="num">Z</th></tr></thead>
        {(st.groups ?? []).map((g) => <tbody>
          <tr class="gd-group"><td colSpan={5}><button class="gd-grouphead" onClick={() => void guidedApi.goto(g.first)}>{g.name}
            <span class="muted">{g.done} of {g.total}</span></button></td></tr>
          {steps.slice(g.first, g.first + g.total).map((s) => {
            const xyz = Array.isArray(s.value) ? s.value : null;
            return <tr class={'gd-row ' + s.status} aria-current={s.n === st.at ? 'true' : undefined} data-testid={`guided-row-${s.id}`} onClick={() => void guidedApi.goto(s.n)}>
              <td><StatusIcon s={s} /></td>
              <td class="gd-what">{s.key && <span class="gd-key">{s.key}</span>}{s.label}{s.required && s.status !== 'done' && <span class="gd-req" title="The car needs this">needed</span>}</td>
              {xyz && s.status === 'done' ? xyz.map((v: number) => <td class="num">{shown(v)}</td>)
                : <td class="num gd-single" colSpan={3}>{s.status === 'skipped' ? <span class="muted">skipped</span> : s.status === 'done' ? `${shown(s.value)}${s.unit && s.kind === 'number' ? ' ' + s.unit : ''}` : ''}</td>}
            </tr>;
          })}
        </tbody>)}
        <tbody><tr class="gd-row gd-endrow" aria-current={st.at === st.total ? 'true' : undefined} data-testid="guided-row-end" onClick={() => void guidedApi.goto(st.total!)}>
          <td><span class="gd-st todo" /></td><td colSpan={4}><b>Finish</b>: write the workbook and check the car</td></tr></tbody>
      </table>
    </div>
  </section>;
}

// ================================================================================================ the drawings
type Pt = { xy: number[]; key: string; color: string; current: boolean; quiet?: boolean };
type Ln = { a: number[]; b: number[]; color: string; w: number; soft?: boolean };

/** One view, fitted to what it shows: lines, points with their symbols, the point in hand ringed. */
function Sketch(p: { title: string; pts: Pt[]; lines: Ln[]; empty?: string; testid?: string }) {
  const all = [...p.pts.map((q) => q.xy), ...p.lines.flatMap((l) => [l.a, l.b])];
  if (!all.length) return <div class="gd-sketch empty" data-testid={p.testid}><div class="gd-sktitle">{p.title}</div><div class="muted small">{p.empty}</div></div>;
  let x0 = Math.min(...all.map((q) => q[0])), x1 = Math.max(...all.map((q) => q[0])), y0 = Math.min(...all.map((q) => q[1])), y1 = Math.max(...all.map((q) => q[1]));
  const W = 250, H = 190, pad = 22;
  if (x1 - x0 < 20) { x0 -= 10; x1 += 10; }
  if (y1 - y0 < 20) { y0 -= 10; y1 += 10; }
  const k = Math.min((W - 2 * pad) / (x1 - x0), (H - 2 * pad) / (y1 - y0));
  const X = (x: number) => pad + (x - x0) * k + (W - 2 * pad - (x1 - x0) * k) / 2;
  const Y = (y: number) => pad + (y - y0) * k + (H - 2 * pad - (y1 - y0) * k) / 2;
  return <div class="gd-sketch" data-testid={p.testid}>
    <div class="gd-sktitle">{p.title}</div>
    <svg viewBox={`0 0 ${W} ${H}`} role="img" aria-label={p.title}>
      {p.lines.map((l) => <line x1={X(l.a[0])} y1={Y(l.a[1])} x2={X(l.b[0])} y2={Y(l.b[1])} stroke={`var(${l.color})`} stroke-width={Math.max(1.2, l.w * 0.8)}
        stroke-linecap="round" opacity={l.soft ? 0.35 : 1} />)}
      {p.pts.filter((q) => !q.current).map((q) => <g><circle cx={X(q.xy[0])} cy={Y(q.xy[1])} r={3} fill="var(--surface)" stroke={`var(${q.color})`} stroke-width={1.5} />
        {!q.quiet && <text x={X(q.xy[0]) + 5} y={Y(q.xy[1]) - 4} class="gd-sklabel">{q.key}</text>}</g>)}
      {p.pts.filter((q) => q.current).map((q) => <g data-current="true"><circle cx={X(q.xy[0])} cy={Y(q.xy[1])} r={9} class="gd-ring" />
        <circle cx={X(q.xy[0])} cy={Y(q.xy[1])} r={4} fill="var(--accent)" />
        <text x={X(q.xy[0]) + 11} y={Y(q.xy[1]) - 7} class="gd-sklabel cur">{q.key}</text></g>)}
    </svg>
  </div>;
}

function Pictures(p: { pic: GPicture; side?: string }) {
  const { reference: ref, own, key } = p.pic;
  const view = (v: 'front' | 'side') => {
    const title = v === 'front' ? 'From the front, the wheel on the right' : "From the car's left, the front to the left";
    // named in the reference: the point in hand and the other points of the parts it belongs to (the rest are dots)
    const mates = new Set(ref ? ref.members.filter((m) => m.keys.includes(key)).flatMap((m) => m.keys) : []);
    const refPts: Pt[] = ref ? Object.entries(ref.points).map(([k, q]) => ({ xy: q[v], key: k, color: '--text-3', current: k === key, quiet: !mates.has(k) })) : [];
    const refLines: Ln[] = ref ? ref.members.flatMap((m) => m.lines.map(([a, b]) => ({ a: a[v], b: b[v], color: FAMILY[m.family] ?? '--text-2', w: m.w, soft: m.soft }))) : [];
    const ownPts: Pt[] = Object.entries(own.points).map(([k, q]) => ({ xy: q[v], key: k, color: '--accent', current: k === key }));
    const ownLines: Ln[] = own.lines.map(([a, b]) => ({ a: own.points[a][v], b: own.points[b][v], color: '--text-2', w: 2 }));
    return { title, refPts, refLines, ownPts, ownLines };
  };
  const f = view('front'), s = view('side');
  return <div class="gd-pics">
    {ref && <div class="gd-picrow" data-testid="guided-reference">
      <div class="gd-pichead">Where it is<span class="muted small"> a typical corner, the point in hand ringed{p.side === 'right' ? '; drawn as the left corner, yours is its mirror image' : ''}</span></div>
      <div class="gd-two"><Sketch title={f.title} pts={f.refPts} lines={f.refLines} testid="guided-ref-front" /><Sketch title={s.title} pts={s.refPts} lines={s.refLines} testid="guided-ref-side" /></div>
    </div>}
    <div class="gd-picrow" data-testid="guided-own">
      <div class="gd-pichead">Your points so far<span class="muted small"> this corner, in the same two views: it should take the shape of the drawing above</span></div>
      <div class="gd-two"><Sketch title={f.title} pts={f.ownPts} lines={f.ownLines} empty="Your points appear here as you type them." testid="guided-own-front" />
        <Sketch title={s.title} pts={s.ownPts} lines={s.ownLines} empty="" testid="guided-own-side" /></div>
    </div>
  </div>;
}

// ================================================================================================ the row in hand
/** Three numbers out of a pasted or typed text ("12.5, -340; 88" or cells copied from a sheet or a CAD table). */
export function threeNumbers(text: string): string[] | null {
  const t = text.trim();
  // cells of a sheet (tabs, lines) or a list with semicolons first, so a decimal comma inside a cell survives;
  // then blanks; then plain commas
  for (const sep of [/[\t;\n\r]+/, /\s+/, /\s*,\s*/]) {
    const parts = t.split(sep).map((x) => x.trim().replace(/,$/, '')).filter(Boolean);
    if (parts.length === 3 && parts.every((x) => x !== '' && isFinite(Number(x.replace(',', '.'))))) return parts.map((x) => x.replace(',', '.'));
  }
  return null;
}

function Card(p: { st: GState; cur: GCurrent }) {
  const { st, cur } = p;
  const busy = useGuided((s) => s.busy);
  const err = useGuided((s) => s.error);
  const isXyz = cur.kind === 'point' || cur.kind === 'xyz';
  const init = () => (isXyz ? (Array.isArray(cur.value) && (cur.status === 'done' || cur.kind === 'xyz') ? cur.value.map(shown) : ['', '', '']) : [shown(cur.value)]);
  const [vals, setVals] = useState<string[]>(init);
  const first = useRef<HTMLInputElement | HTMLSelectElement>(null);
  // the card is made anew for each row (its key is the row), so the fields start from that row's own value
  useEffect(() => { guided.set({ error: '' }); }, []);
  useLayoutEffect(() => { first.current?.focus(); if (first.current instanceof HTMLInputElement) first.current.select(); }, []);
  const at = st.at!;
  const group = st.groups!.find((g) => at >= g.first && at < g.first + g.total)!;
  const blank = vals.every((v) => v.trim() === '');
  // a value that draws a warning is shown with it first; a second Next keeps it and goes on
  const [kept, setKept] = useState(false);
  const edit = (v: string[]) => { setVals(v); setKept(false); };
  const next = async () => {
    if (blank) { void guidedApi.set(cur.id, null); return; }
    // one call: the engine goes on to the next row unless this value draws a warning that was not yet shown
    const r = await guidedApi.set(cur.id, isXyz ? vals : vals[0], kept ? false : 'warned');
    if (!r) return;                                          // refused: the reason is shown under the fields
    if (r.at === at && (r.current?.warnings?.length ?? 0) > 0) setKept(true);
  };
  const skip = () => { void guidedApi.set(cur.id, null); };
  const back = () => { if (at > 0) void guidedApi.goto(at - 1); };
  const key = (e: KeyboardEvent) => {
    if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); void next(); }
    else if (e.key === 'Enter' && e.shiftKey) { e.preventDefault(); back(); }
  };
  const paste = (e: ClipboardEvent) => {
    const t = threeNumbers(e.clipboardData?.getData('text') ?? '');
    if (t && isXyz) { e.preventDefault(); edit(t); }
  };
  const axes = st.config!.axes;
  const warn = cur.warnings ?? [];
  return <section class="panel gd-card" aria-label="The row in hand" data-testid="guided-card">
    <div class="phead"><span>{cur.group}</span><span class="muted small" style={{ fontWeight: 400 }}>row {at - group.first + 1} of {group.total} here, {at + 1} of {st.total} in all</span></div>
    <div class={'gd-scroll gd-cardbody' + (cur.picture ? ' withpics' : '')}><div class="gd-split"><div class="gd-main">
      <div class="gd-title">{cur.key && <span class="gd-key big">{cur.key}</span>}<h2 data-testid="guided-label">{cur.label}</h2>
        <span class={'gd-need' + (cur.required ? ' yes' : '')}>{cur.required ? 'the car needs this' : 'optional'}</span></div>
      {cur.why && <p class="gd-why" data-testid="guided-why">{cur.why}</p>}
      <div class={'gd-fields' + (isXyz ? ' xyz' : '')} onKeyDown={key} onPaste={paste}>
        {isXyz ? 'XYZ'.split('').map((a, i) => <label><span class="gd-axis"><b>{a}</b><span class="muted">{axes[a]}</span></span>
          <input class="field num" inputMode="decimal" value={vals[i] ?? ''} data-testid={`guided-${a.toLowerCase()}`} ref={i === 0 ? (first as any) : undefined} aria-label={`${a}, ${axes[a]}, in ${st.config!.units}`}
            onInput={(e) => { const n = [...vals]; n[i] = (e.target as HTMLInputElement).value; edit(n); }} />
          <span class="gd-unit">{cur.unit}</span></label>)
          : cur.kind === 'choice' ? <label><span class="gd-axis"><b>{cur.label}</b></span>
            <select class="field" value={vals[0] ?? ''} data-testid="guided-value" ref={first as any} onChange={(e) => edit([(e.target as HTMLSelectElement).value])}>
              <option value="">not chosen</option>{cur.choices.map((c) => <option value={c}>{c}</option>)}</select></label>
            : <label><span class="gd-axis"><b>{cur.kind === 'number' ? 'Value' : 'Text'}</b></span>
              <input class={'field' + (cur.kind === 'number' ? ' num' : '')} inputMode={cur.kind === 'number' ? 'decimal' : undefined} value={vals[0] ?? ''} data-testid="guided-value" ref={first as any}
                onInput={(e) => edit([(e.target as HTMLInputElement).value])} />
              <span class="gd-unit">{cur.unit}</span></label>}
      </div>
      {isXyz && <div class="muted small gd-hint">In {st.config!.units_words}, as your CAD shows it. Three numbers copied from a table can be pasted into any of the fields.</div>}
      {err && <div class="err" role="alert" data-testid="guided-error">{err}</div>}
      {warn.map((w) => <div class="gd-warn" role="status" data-testid="guided-warning"><Icon name="alert-triangle" size={14} /><span>{w}</span></div>)}
      <div class="gd-actions">
        <button class="btn" data-testid="guided-back" disabled={at === 0 || !!busy} onClick={back}><Icon name="arrow-left" size={14} />Back</button>
        <span class="grow" />
        <button class="btn" data-testid="guided-skip" disabled={!!busy} onClick={skip} title={cur.required ? 'Leave it for later: the car needs it before it can be saved' : 'Leave it out'}>Skip</button>
        <button class="btn primary" data-testid="guided-next" disabled={!!busy} onClick={() => void next()}>{blank ? 'Skip and go on' : kept && warn.length ? 'Keep it and go on' : 'Next'}<Icon name="arrow-right" size={14} /></button>
      </div>
      <div class="muted small gd-keys"><kbd>Enter</kbd> next <kbd>Shift</kbd>+<kbd>Enter</kbd> back <kbd>Tab</kbd> next field</div>
      </div>
      {cur.picture && <Pictures pic={cur.picture} side={cur.side} />}
    </div></div>
  </section>;
}

function EndCard(p: { st: GState }) {
  const st = p.st;
  const busy = useGuided((s) => s.busy);
  const err = useGuided((s) => s.error);
  const steps = st.steps ?? [];
  const missing = steps.filter((s) => s.required && s.status !== 'done' && s.id !== 'origin' && s.id !== 'setup:origin_text');
  const warned = steps.filter((s) => s.warnings.length);
  const finish = async () => {
    const stem = (st.car || 'car').replace(/[^\w .-]+/g, '_').trim() || 'car';
    const path = await askPath('Write the hardpoint workbook', 'Workbook of what you typed (.xlsx)', fullPath(`${stem} hardpoints.xlsx`), 'save', XLSX_FILTERS);
    if (!path) return;
    let out = await guidedApi.finish(path);
    if (!out && /already exist/.test(guided.get().error) && await ask(guided.get().error, 'New car, step by step')) out = await guidedApi.finish(path, true);
    if (!out) return;
    guidedApi.close();
    const m = await import('../workbook');
    await m.wbApi.open();
    m.wb.set({ step: 3 });
    await m.wbApi.validate();
    store.set({ message: `Workbook written: ${out.path}. Check it and save the car.` });
  };
  return <section class="panel gd-card" aria-label="Finish" data-testid="guided-end">
    <div class="phead"><span>Finish</span></div>
    <div class="gd-scroll gd-cardbody">
      <div class="gd-title"><h2>{st.car ? `${st.car}: ` : ''}{st.progress!.done} of {st.total} filled</h2></div>
      <p class="gd-why">suspkin now writes a hardpoint workbook of what you typed (an Excel file you can keep and edit), runs the full checks on it and
        shows what they found. From there one press saves the hardpoint files and opens the car.</p>
      {missing.length > 0 && <div class="gd-list" data-testid="guided-missing">
        <div class="gd-listhead"><Icon name="alert-triangle" size={14} />{missing.length} thing{missing.length > 1 ? 's' : ''} the car needs {missing.length > 1 ? 'are' : 'is'} not filled yet</div>
        {missing.slice(0, 14).map((s) => <button class="gd-jump" onClick={() => void guidedApi.goto(s.n)}>{s.key && <span class="gd-key">{s.key}</span>}{s.label}<span class="muted">{s.group}</span></button>)}
        {missing.length > 14 && <div class="muted small">and {missing.length - 14} more</div>}
        <div class="muted small">You can still go on: the check names each one and lets you skip a tie rod or a damper that is not designed yet.</div>
      </div>}
      {warned.length > 0 && <div class="gd-list" data-testid="guided-warned">
        <div class="gd-listhead"><Icon name="alert-triangle" size={14} />{warned.length} row{warned.length > 1 ? 's' : ''} to look at again</div>
        {warned.slice(0, 10).map((s) => <button class="gd-jump" title={s.warnings.join(' ')} onClick={() => void guidedApi.goto(s.n)}>{s.key && <span class="gd-key">{s.key}</span>}{s.label}<span class="muted">{s.warnings[0]}</span></button>)}
      </div>}
      {missing.length === 0 && warned.length === 0 && <div class="gd-allgood" data-testid="guided-allgood"><Icon name="circle-check" size={16} />Everything the car needs is filled, and nothing looks out of place.</div>}
      {err && <div class="err" role="alert" data-testid="guided-error">{err}</div>}
      <div class="gd-actions">
        <button class="btn" data-testid="guided-back" disabled={!!busy} onClick={() => void guidedApi.goto(st.total! - 1)}><Icon name="arrow-left" size={14} />Back</button>
        <span class="grow" />
        <button class="btn primary" data-testid="guided-finish" disabled={!!busy || !st.can_finish} onClick={() => void finish()}>
          <Icon name="file-spreadsheet" size={14} />{busy || 'Write the workbook and check the car…'}</button>
      </div>
      {!st.can_finish && <div class="muted small">The car needs a name first (the first row).</div>}
    </div>
  </section>;
}

// ================================================================================================ the screen
export function Guided() {
  const open = useGuided((s) => s.open);
  const st = useGuided((s) => s.st);
  const err = useGuided((s) => s.error);
  const root = useRef<HTMLDivElement>(null);
  useEffect(() => {
    if (!open) return;
    const onKey = (e: KeyboardEvent) => { if (e.key === 'Escape' && !document.querySelector('.backdrop')) { e.stopPropagation(); guidedApi.close(); } };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [open]);
  if (!open) return null;
  const pct = st.active && st.total ? Math.round(((st.progress!.done + st.progress!.skipped) / st.total) * 100) : 0;
  return <div class="stepwiz guided" role="dialog" aria-modal="true" aria-label="New car, step by step" data-testid="guided" ref={root}>
    <div class="sw-head">
      <span class="sw-title"><Icon name="forms" size={15} />New car, step by step</span>
      {st.active && <span class="gd-bar" aria-hidden="true"><span style={{ width: `${pct}%` }} /></span>}
      {st.active && <span class="muted small gd-frame" data-testid="guided-frame">{st.config!.units}; X {st.config!.axes.X}, Y {st.config!.axes.Y}, Z {st.config!.axes.Z}</span>}
      <span class="sw-file" />
      {st.active && <button class="btn link" data-testid="guided-discard" onClick={async () => { if (await ask('Discard this entry? Everything typed in it is lost.', 'New car, step by step')) void guidedApi.discard(); }}>Discard the entry</button>}
      <button class="btn" data-testid="guided-close" title="What you typed is kept: File, New car step by step… goes on with it" onClick={() => guidedApi.close()}>{st.active ? 'Close and go on later' : 'Close'}</button>
    </div>
    {!st.active ? <>{err && <div class="err" role="alert" style={{ margin: '8px 12px' }}>{err}</div>}<GuidedStart /></>
      : <div class="sw-body gd-body">
        <Sheet st={st} />
        {st.current ? <Card key={`${st.current.id}@${st.at}`} st={st} cur={st.current} /> : <EndCard st={st} />}
      </div>}
  </div>;
}
