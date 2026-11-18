// Ground clearance panel (Kinematics tab, bottom panel; docs/clearance.md): the clearance points of the sprung mass,
// their static height with the driver, the worst case over the travel limits (point x condition, the minimum and the
// condition that sets it, each pose shown in 3D with the ground under it), the car under braking and cornering, and
// the FS Rules 2026 checks. Every number is the engine's (suspkin/server/ground.py).
import { useEffect, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { groundApi, heightLevel, pointLevel, useGround, type GPoint, type GState } from '../ground';
import { fmt, store, useStore } from '../store';

type Tab = 'points' | 'envelope' | 'loads' | 'checks';
const SHORT: Record<string, string> = {
  static: 'Static', dive: 'Dive', dive_rebound: 'Dive, rear rebound', squat: 'Squat', roll_right: 'Roll, right down',
  roll_left: 'Roll, left down', roll_dive_right: 'Roll + dive, right', roll_dive_left: 'Roll + dive, left',
  heave_bump: 'Full heave', heave_rebound: 'Full rebound', any: 'Any limits',
};
const SEV_TEXT = { error: 'error', warning: 'warning', ok: 'passed', info: 'note' };

function Num(p: { value: number | null | undefined; nd: number; label: string; testid: string; disabled?: boolean; placeholder?: string;
  onCommit: (v: number | null) => void; width?: string; onTriple?: (xyz: number[]) => void }) {
  const [v, setV] = useState<string | null>(null);
  const shown = p.value === null || p.value === undefined ? '' : fmt(p.value, p.nd);
  return <input class="gin num" style={{ width: p.width ?? '64px' }} aria-label={p.label} data-testid={p.testid} disabled={p.disabled}
    placeholder={p.placeholder ?? ''} value={v ?? shown} onFocus={() => setV(shown)} onInput={(e) => setV((e.target as HTMLInputElement).value)}
    onBlur={(e) => { commit((e.target as HTMLInputElement).value); setV(null); }}
    onKeyDown={(e) => {
      if (e.key === 'Enter') (e.target as HTMLInputElement).blur();
      if (e.key === 'Escape') { setV(shown); setTimeout(() => (e.target as HTMLInputElement).blur(), 0); }
    }} />;
  function commit(t: string) {
    // "x, y, z" pasted into one field (a CAD tool's copied coordinates) sets the three
    const parts = t.trim().split(/[\s;,]+/).filter(Boolean).map(Number);
    if (p.onTriple && parts.length === 3 && parts.every(isFinite)) { p.onTriple(parts); return; }
    const s = t.trim().replace(',', '.');
    if (s === shown) return;
    if (s === '') { p.onCommit(null); return; }
    const x = Number(s);
    if (isFinite(x)) p.onCommit(x);
  }
}

function Lvl(p: { v: number | null | undefined; margin: number; nd?: number; testid?: string; strong?: boolean }) {
  const lv = heightLevel(p.v, p.margin);
  return <td class={`val clr-${lv}${p.strong ? ' gmin' : ''}`} data-testid={p.testid} data-level={lv}>{p.v === null || p.v === undefined ? '-' : fmt(p.v, p.nd ?? 1)}</td>;
}

export function GroundPanel() {
  const st = useGround((s) => s.state);
  const busy = useGround((s) => s.busy);
  const err = useGround((s) => s.error);
  const view = useGround((s) => s.view);
  const tyre = useGround((s) => s.tyre);
  const picking = useGround((s) => s.picking);
  const model = useStore((s) => s.model);
  const cad = useStore((s) => s.cad);
  const [tab, setTab] = useState<Tab>('points');
  useEffect(() => { if (model && !st) void groundApi.load(); }, [model?.generation]);
  if (!model) return <div class="empty">Open a car to check its ground clearance.</div>;
  if (!st) return <div class="empty">{err || 'Reading the ground clearance…'}</div>;
  const nset = st.points.filter((p) => p.xyz).length;
  const ov = st.envelope?.overall;
  const errs = (st.envelope?.checks ?? []).filter((c) => c.severity === 'error').length;
  const warns = (st.envelope?.checks ?? []).filter((c) => c.severity === 'warning').length;
  return <div class="apanel" data-testid="ground-panel">
    <div class="atools">
      <div class="seg" role="group" aria-label="Ground clearance view">
        {([['points', 'Points'], ['envelope', 'Worst case'], ['loads', 'Braking and cornering'], ['checks', `Checks${st.envelope ? ` (${errs + warns})` : ''}`]] as [Tab, string][]).map(([k, t]) =>
          <button class="btn" aria-pressed={tab === k} data-testid={`ground-tab-${k}`} onClick={() => setTab(k)}>{t}</button>)}
      </div>
      <label>Margin <Num value={st.margin_mm} nd={1} label="Clearance margin in mm" testid="ground-margin" width="44px"
        onCommit={(v) => { if (v !== null && v >= 0) void groundApi.points({ margin_mm: v }, `Clearance margin ${v} mm`); }} /> mm</label>
      <label title="Each tyre deflects under its load (Car data: tyre vertical stiffness)"><input type="checkbox" checked={tyre} data-testid="ground-tyre"
        onChange={(e) => void groundApi.setTyre((e.target as HTMLInputElement).checked)} />Tyre deflection</label>
      <button class="btn" data-testid="ground-cardata" onClick={() => store.set({ carData: { focus: 'tyre_vertical_stiffness_N_per_mm' } })}><Icon name="forms" size={14} />Car data</button>
      {view && <button class="btn" data-testid="ground-back" onClick={() => groundApi.back()}><Icon name="arrow-back-up" size={14} />Back to the design pose</button>}
      <span class="muted" data-testid="ground-status">{busy ? 'Solving…' : view ? `Showing: ${view.label}` : ov ? `Lowest: ${ov.name} ${fmt(ov.mm, 1)} mm at ${ov.label.toLowerCase()}` : nset ? '' : 'No point set yet: enter the points below'}</span>
    </div>
    {err && <div class="err" style={{ padding: '2px 8px' }} data-testid="ground-error">{err}</div>}
    {picking && <div class="small" style={{ padding: '2px 8px' }} data-testid="ground-picking">{picking.lowest ? 'Click a CAD part: its lowest vertex becomes the point.' : 'Click a CAD vertex (it snaps to the nearest vertex).'} Esc stops.
      <button class="btn link" onClick={() => groundApi.stopPick()}>Stop</button></div>}
    <div class="ascroll">
      {tab === 'points' && <PointsTab st={st} busy={busy} cad={!!cad} />}
      {tab === 'envelope' && <EnvelopeTab st={st} busy={busy} view={view?.key ?? ''} />}
      {tab === 'loads' && <LoadsTab st={st} busy={busy} view={view?.key ?? ''} />}
      {tab === 'checks' && <ChecksTab st={st} />}
      <div class="small muted" style={{ padding: '2px 8px 6px' }} data-testid="ground-rules">{st.rules_note}</div>
    </div>
  </div>;
}

function PointsTab(p: { st: GState; busy: boolean; cad: boolean }) {
  const { st, busy } = p;
  const [name, setName] = useState('');
  // a point not set yet keeps its typed coordinates here until all three are given (never a half point on the ground)
  const [pend, setPend] = useState<Record<string, (number | null)[]>>({});
  const setXYZ = (pt: GPoint, i: number, v: number | null) => {
    if (!pt.xyz) {
      const cur = [...(pend[pt.id] ?? [null, null, null])];
      cur[i] = v;
      if (cur.every((x) => x !== null)) {
        setPend({ ...pend, [pt.id]: [null, null, null] });
        void groundApi.points({ points: [{ id: pt.id, xyz: cur }] }, `${pt.name} set`);
      } else setPend({ ...pend, [pt.id]: cur });
      return;
    }
    if (v === null) { void groundApi.points({ points: [{ id: pt.id, xyz: null }] }, `${pt.name} cleared`); return; }
    const xyz = [...pt.xyz];
    xyz[i] = v;
    void groundApi.points({ points: [{ id: pt.id, xyz }] }, `${pt.name} ${'xyz'[i]} ${v} mm`);
  };
  const triple = (pt: GPoint, xyz: number[]) => {
    setPend({ ...pend, [pt.id]: [null, null, null] });
    void groundApi.points({ points: [{ id: pt.id, xyz }] }, `${pt.name} set`);
  };
  return <>
    <table class="findings" data-testid="ground-points">
      <thead><tr><th>Clearance point (body, the car's frame)</th><th>Kind</th><th style={{ textAlign: 'right' }}>x (mm)</th>
        <th style={{ textAlign: 'right' }}>y (mm)</th><th style={{ textAlign: 'right' }}>z (mm)</th>
        <th style={{ textAlign: 'right' }}>Static (mm)</th><th style={{ textAlign: 'right' }}>Lowest (mm)</th><th>Source</th><th /></tr></thead>
      <tbody>{st.points.map((pt) => {
        const row = st.envelope?.rows.find((r) => r.point === pt.id);
        const lv = pointLevel(st, pt.id);
        return <tr data-testid="ground-point" data-point={pt.id} data-level={lv}>
          <td title={pt.where}><span class={`clr-dot clr-${lv === 'none' ? 'none' : lv}`} />{pt.default ? pt.name
            : <input class="gin" style={{ width: '200px', textAlign: 'left' }} aria-label={`Name of ${pt.name}`} value={pt.name}
                onChange={(e) => void groundApi.points({ points: [{ id: pt.id, name: (e.target as HTMLInputElement).value }] })} />}
            {pt.ride_height && <span class="muted"> ({pt.ride_height} ride height)</span>}</td>
          <td><select aria-label={`Kind of ${pt.name}`} data-testid={`ground-kind-${pt.id}`} value={pt.kind} disabled={busy}
            onChange={(e) => void groundApi.points({ points: [{ id: pt.id, kind: (e.target as HTMLSelectElement).value }] })}>
            {Object.entries(st.kinds).map(([k, t]) => <option value={k}>{t.split(' (')[0]}</option>)}</select></td>
          {[0, 1, 2].map((i) => <td class="acell"><Num value={pt.xyz ? pt.xyz[i] : pend[pt.id]?.[i] ?? null} nd={1} label={`${pt.name} ${'xyz'[i]} in mm`}
            testid={`ground-${pt.id}-${'xyz'[i]}`} disabled={busy} placeholder="not set" onCommit={(v) => setXYZ(pt, i, v)}
            onTriple={(xyz) => triple(pt, xyz)} /></td>)}
          <Lvl v={st.static[pt.id]} margin={st.margin_mm} testid={`ground-${pt.id}-static`} />
          <Lvl v={row?.min_mm} margin={st.margin_mm} testid={`ground-${pt.id}-min`} />
          <td class="muted" title={pt.source}>{pt.source ? pt.source.slice(0, 40) : pt.xyz ? '' : 'not set'}</td>
          <td style={{ display: 'flex', gap: '2px' }}>
            <button class="iconbtn" aria-label={`Pick ${pt.name} from a CAD vertex`} title={p.cad ? 'Pick from a CAD vertex (snaps to the nearest vertex)' : 'Load the CAD parts of a STEP car to pick from them'}
              data-testid={`ground-pick-${pt.id}`} disabled={!p.cad || busy} onClick={() => groundApi.startPick(pt.id, false)}><Icon name="crosshair" size={14} /></button>
            <button class="iconbtn" aria-label={`Lowest vertex of a CAD part for ${pt.name}`} title="The lowest vertex of the clicked CAD part"
              data-testid={`ground-lowest-${pt.id}`} disabled={!p.cad || busy} onClick={() => groundApi.startPick(pt.id, true)}><Icon name="arrows-vertical" size={14} /></button>
            <button class="iconbtn" aria-label={pt.default ? `Clear ${pt.name}` : `Remove ${pt.name}`} title={pt.default ? 'Clear the coordinates' : 'Remove the point'}
              data-testid={`ground-remove-${pt.id}`} disabled={busy || (pt.default && !pt.xyz)} onClick={() => void groundApi.points({ points: [{ id: pt.id, remove: true }] }, `${pt.name} ${pt.default ? 'cleared' : 'removed'}`)}><Icon name="x" size={13} /></button>
          </td>
        </tr>;
      })}</tbody>
    </table>
    <div class="atools">
      <input class="field" style={{ width: '220px' }} placeholder="Diffuser, jacking point, endplate corner…" aria-label="Name of a new clearance point"
        data-testid="ground-new-name" value={name} onInput={(e) => setName((e.target as HTMLInputElement).value)}
        onKeyDown={(e) => { if (e.key === 'Enter' && name.trim()) { void groundApi.points({ points: [{ name: name.trim(), kind: 'aero' }] }, `${name.trim()} added`); setName(''); } }} />
      <button class="btn" data-testid="ground-add" disabled={!name.trim() || busy}
        onClick={() => { void groundApi.points({ points: [{ name: name.trim(), kind: 'aero' }] }, `${name.trim()} added`); setName(''); }}><Icon name="plus" size={14} />Add point</button>
      <span class="muted">Body points in the car's frame (x forward, y left, z up from the static ground, origin on the front axle line, mm). Never hardpoints.</span>
    </div>
    {(st.notes ?? []).filter((n) => !n.startsWith('load cases')).map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
  </>;
}

function EnvelopeTab(p: { st: GState; busy: boolean; view: string }) {
  const { st } = p;
  const e = st.envelope;
  if (!e) return <div class="empty">Set a clearance point first: the worst case is computed for every point that is set.</div>;
  const conds = st.conditions;
  const ov = e.overall;
  return <>
    {(e.assumed?.length > 0 || Object.values(e.stop_missing ?? {}).some(Boolean)) && <div class="small" style={{ padding: '2px 8px', color: 'var(--warning-text)' }} data-testid="ground-assumed">
      <Icon name="alert-triangle" size={13} class="sev-warning" /> {e.assumed?.length ? `The tyre deflection rests on assumed car data (${e.assumed_text.replace(/^assumed: /, '')}): the minima are amber at least; the rigid-tyre column shows the spread. ` : ''}
      {Object.entries(e.stop_missing ?? {}).filter(([, v]) => v).map(([ax]) => `Approximate: the ${ax} bump stop load is not included at full bump (give its rate in Car data). `).join('')}
      <button class="btn link" onClick={() => store.set({ carData: { focus: 'spring_rate_front' } })}>Car data</button></div>}
    <table class="findings genv" data-testid="ground-envelope">
      <thead><tr><th>Point (mm above the ground)</th>
        {conds.map((c) => <th class="val" title={c.label}><span class="ch">{SHORT[c.id] ?? c.id}
          {c.id !== 'any' && <button class="iconbtn tiny" aria-label={`Show ${c.label} in 3D`} title={`Show ${c.label.toLowerCase()} in 3D, with the ground`}
            data-testid={`ground-show-${c.id}`} aria-pressed={p.view === c.id} disabled={p.busy} onClick={() => void groundApi.showPose({ condition: c.id })}><Icon name="eye" size={12} /></button>}</span></th>)}
        {st.tyre && <th class="val" title="The same worst case with rigid tyres: the spread the tyre deflection's car data makes">Lowest, rigid tyres</th>}
        <th class="val" title="At rest without the driver (FS Rules 2026 T8.2.4)">No driver</th>
        <th>Lowest, set by</th></tr></thead>
      <tbody>{e.rows.map((r) => <tr data-testid="ground-env-row" data-point={r.point}>
        <td>{r.name}</td>
        {conds.map((c) => <Lvl v={r.heights[c.id]} margin={st.margin_mm} testid={`ground-env-${r.point}-${c.id}`}
          strong={r.min_condition === c.id} />)}
        {st.tyre && <Lvl v={r.min_rigid_mm} margin={st.margin_mm} testid={`ground-env-${r.point}-rigid`} />}
        <td class="val" data-testid={`ground-env-${r.point}-nodriver`}>{r.no_driver === null || r.no_driver === undefined ? '-' : fmt(r.no_driver, 1)}</td>
        <td data-testid={`ground-env-${r.point}-by`}>{r.min_label}{r.min_condition === 'any' && r.combo ? `: ${r.combo}` : ''}
          {r.min_condition === 'any' && <button class="btn link" data-testid={`ground-show-any-${r.point}`} onClick={() => void groundApi.showPose({ condition: `any:${r.point}` })}>Show</button>}</td>
      </tr>)}</tbody>
    </table>
    {ov && <div class="atools" data-testid="ground-overall"><span class={`clr-dot clr-${heightLevel(ov.mm, st.margin_mm)}`} />
      <span>Lowest of all: <b>{ov.name}</b>, <b class={`clr-${heightLevel(ov.mm, st.margin_mm)}`}>{fmt(ov.mm, 1)} mm</b> at {ov.label.toLowerCase()}{ov.combo_text ? ` (${ov.combo_text})` : ''}</span></div>}
    <div class="small" style={{ padding: '0 8px' }} data-testid="ground-travel">Travel: {(['front', 'rear'] as const).map((ax) => {
      const t = e.travel[ax];
      return `${ax} ${fmt(t.bump_mm, 1)} mm bump (${t.bump_text}), ${fmt(t.rebound_mm, 1)} mm rebound (${t.rebound_text})`;
    }).join('; ')}.</div>
    {e.notes.map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
    <div class="small muted" style={{ padding: '2px 8px' }}>Each corner at its travel limit, solved exactly; the body rests on the ground under its four tyres (on three when the axles reach their limits at different roll angles).</div>
  </>;
}

function LoadsTab(p: { st: GState; busy: boolean; view: string }) {
  const { st } = p;
  const v = st.car_data.values, src = st.car_data.sources;
  const a = (k: string) => (src[k] === 'assumed' ? ' (assumed)' : '');
  if (!st.envelope) return <div class="empty">Set a clearance point first.</div>;
  return <>
    <div class="atools">
      <button class="btn" data-testid="ground-loads" disabled={p.busy} onClick={() => void groundApi.analyseLoads()}>{st.has_loads ? 'Solve again' : 'Solve braking and cornering'}</button>
      <span class="muted">{fmt(v.max_braking_g, 2)} g braking{a('max_braking_g')}, {fmt(v.max_lateral_g, 2)} g lateral{a('max_lateral_g')}; springs, anti-roll bars, the anti geometry{st.tyre ? ' and the tyres' : ''}. No downforce.</span>
    </div>
    {!st.has_loads && <div class="empty">The car's pose under its maximum braking and lateral acceleration (Car data): solve it to see the clearance there.</div>}
    {st.has_loads && <table class="findings" data-testid="ground-loads-table">
      <thead><tr><th>Load case</th><th class="val">Heave (mm)</th><th class="val">Roll (deg)</th><th class="val">Pitch (deg)</th>
        {st.envelope.rows.map((r) => <th class="val">{r.name}</th>)}<th /></tr></thead>
      <tbody>{(st.loads ?? []).map((l) => <tr data-testid="ground-load-row" data-case={l.case}>
        <td title={[...l.notes, l.message].filter(Boolean).join(' ')}>{l.label}{!l.ok && <span class="err"> {l.message}</span>}</td>
        <td class="val">{fmt(l.motion.heave_mm, 1)}</td><td class="val">{fmt(l.motion.roll_deg, 2)}</td><td class="val">{fmt(l.motion.pitch_deg, 2)}</td>
        {st.envelope!.rows.map((r) => <Lvl v={l.heights[r.point]} margin={st.margin_mm} testid={`ground-load-${l.case}-${r.point}`} />)}
        <td>{l.ok && <button class="iconbtn" aria-label={`Show ${l.label} in 3D`} aria-pressed={p.view === l.case} data-testid={`ground-show-load-${l.case}`}
          onClick={() => void groundApi.showPose({ case: l.case })}><Icon name="eye" size={13} /></button>}</td>
      </tr>)}</tbody>
    </table>}
    {st.has_loads && (st.loads ?? []).slice(0, 1).map((l) => <div class="small" style={{ padding: '2px 8px' }} data-testid="ground-load-line">
      {l.lines.map((t) => <div>{t[0].toUpperCase() + t.slice(1)}{l.assumed ? ` (${l.assumed})` : ''}.</div>)}</div>)}
    {st.has_loads && (st.loads ?? []).flatMap((l) => l.notes.map((n) => `${l.label}: ${n}`)).map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
    {(st.notes ?? []).filter((n) => n.startsWith('load cases')).map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n[0].toUpperCase() + n.slice(1)}</div>)}
  </>;
}

function ChecksTab(p: { st: GState }) {
  const cs = p.st.envelope?.checks ?? [];
  if (!cs.length) return <div class="empty">Set a clearance point first.</div>;
  const order = { error: 0, warning: 1, info: 2, ok: 3 };
  return <table class="findings" data-testid="ground-checks">
    <thead><tr><th>Status</th><th>Rule</th><th>Check</th></tr></thead>
    <tbody>{[...cs].sort((a, b) => order[a.severity] - order[b.severity]).map((c) => <tr data-testid="ground-check" data-severity={c.severity} data-rule={c.rule}>
      <td><span class={`clr-dot clr-${c.severity === 'error' ? 'bad' : c.severity === 'warning' ? 'near' : 'ok'}`} />{SEV_TEXT[c.severity]}</td>
      <td>{c.rule ? `FS Rules 2026 ${c.rule}` : ''}</td>
      <td class="desc">{c.text}</td>
    </tr>)}</tbody>
  </table>;
}

/** The Alignment panel's ride heights: the floor points' static height with the driver; typing a value solves the
 *  axle's push or pullrod turns. */
export function RideHeights() {
  const st = useGround((s) => s.state);
  const busy = useGround((s) => s.busy);
  const model = useStore((s) => s.model);
  useEffect(() => { if (model && !st) void groundApi.load(); }, [model?.generation]);
  if (!st) return null;
  return <div class="atools" data-testid="ride-heights">
    <span style={{ fontWeight: 600 }}>Ride height</span>
    {(['front', 'rear'] as const).map((ax) => {
      const r = st.ride_height[ax];
      return <label title={r.point ? `${r.name}: its height above the ground with the driver. Type a target and press Enter: the rod turns are solved` : `Set 'Floor at the ${ax} axle' in the Ground clearance tab`}>
        {ax === 'front' ? 'Front' : 'Rear'}
        <Num value={r.mm} nd={2} label={`${ax} ride height at the floor point in mm`} testid={`ride-height-${ax}`} disabled={busy || !r.point}
          placeholder="not set" width="70px" onCommit={(v) => { if (v !== null) void groundApi.target(ax, v); }} /> mm
        <span class="muted">{r.point ? `at ${r.name?.toLowerCase()}` : ''}</span></label>;
    })}
    <button class="btn link" data-testid="ride-heights-points" onClick={() => store.set({ bottom: 'ground' as any })}>Clearance points</button>
  </div>;
}
