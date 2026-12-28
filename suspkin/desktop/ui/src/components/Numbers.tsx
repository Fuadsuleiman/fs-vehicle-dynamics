// Car numbers and Steering: the bottom-panel tabs that answer "what is the car's …" without a hand calculation.
// Every value is the engine's (server/numbers.py, outputs/lock.py, design/steering.py); this file only shows it.
import { useEffect, useMemo, useRef, useState } from 'preact/hooks';
import { api } from '../api';
import { askPath, fullPath } from '../files';
import { Icon } from '../icons';
import { kin } from '../kin';
import { fmt, store, useStore, type Vec3 } from '../store';
import { Chart } from './Chart';
import '../lab/numbers.css';

type NRow = { id: string; label: string; value: number | string | null; unit: string; digits: number; note: string; source: string };
type NGroup = { id: string; title: string; rows: NRow[] };
type NData = { name: string; groups: NGroup[]; notes: string[]; generation: number };

const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const valueText = (r: NRow) => (r.value === null ? '' : typeof r.value === 'string' ? r.value : fmt(r.value, r.digits));
const rowText = (r: NRow) => (r.value === null ? `${r.label}: not available (${r.note})` : `${r.label}: ${valueText(r)}${r.unit ? ' ' + r.unit : ''}`);

export async function copy(text: string): Promise<boolean> {
  try { await navigator.clipboard.writeText(text); return true; } catch {
    // no clipboard permission (an embedded webview): the old selection path
    const ta = document.createElement('textarea');
    ta.value = text; ta.style.position = 'fixed'; ta.style.opacity = '0';
    document.body.appendChild(ta); ta.select();
    let ok = false;
    try { ok = document.execCommand('copy'); } catch { ok = false; }
    ta.remove();
    return ok;
  }
}

/** The data refetches when the car changes: its geometry generation (edits, alignment, car data all bump it). */
export function useEngine<T>(path: string): { data: T | null; error: string; busy: boolean; reload: () => void } {
  const gen = useStore((s) => s.model?.generation);
  const name = useStore((s) => s.model?.name);
  const [data, setData] = useState<T | null>(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const [tick, setTick] = useState(0);
  useEffect(() => {
    if (gen === undefined) { setData(null); return; }
    let live = true;
    setBusy(true);
    api<T>(path).then((d) => { if (live) { setData(d); setError(''); } })
      .catch((e) => { if (live) setError(e.message); })
      .finally(() => { if (live) setBusy(false); });
    return () => { live = false; };
  }, [gen, name, tick]);
  return { data, error, busy, reload: () => setTick((t) => t + 1) };
}

export function NumbersPanel() {
  const { data, error, busy, reload } = useEngine<NData>('/api/numbers');
  const [q, setQ] = useState('');
  const [said, setSaid] = useState('');
  const timer = useRef<any>(0);
  const say = (t: string) => { setSaid(t); clearTimeout(timer.current); timer.current = setTimeout(() => setSaid(''), 2200); };
  const groups = useMemo(() => {
    if (!data) return [];
    const words = q.toLowerCase().split(/\s+/).filter(Boolean);
    if (!words.length) return data.groups;
    return data.groups.map((g) => ({ ...g, rows: g.rows.filter((r) => words.every((w) => (g.title + ' ' + r.label + ' ' + r.unit).toLowerCase().includes(w))) }))
      .filter((g) => g.rows.length);
  }, [data, q]);
  if (!data && error) return <div class="empty err" data-testid="numbers-error">{error}</div>;
  if (!data) return <div class="empty">{busy ? 'Working out the car numbers…' : 'Open a car to see its numbers.'}</div>;
  const all = () => groups.map((g) => [g.title, ...g.rows.map((r) => '  ' + rowText(r))].join('\n')).join('\n\n');
  const save = async () => {
    const p = await askPath('Save the car numbers', 'CSV file', fullPath(`${data.name.replace(/[^\w.-]+/g, '_')}_numbers.csv`), 'save', [{ name: 'CSV', extensions: ['csv'] }]);
    if (!p) return;
    try { const r = await api<{ path: string }>('/api/numbers/save', { path: p, overwrite: true }); say(`Saved ${r.path}`); } catch (e: any) { say(e.message); }
  };
  return <div class="apanel" data-testid="numbers-panel">
    <div class="atools">
      <label><Icon name="search" size={13} /><input class="field" style={{ width: '200px' }} placeholder="Find a value, for example roll stiffness" aria-label="Find a value"
        data-testid="numbers-search" value={q} onInput={(e) => setQ((e.target as HTMLInputElement).value)} /></label>
      <button class="btn" data-testid="numbers-copy" onClick={async () => say((await copy(all())) ? 'Copied the table' : 'The clipboard is not available')}><Icon name="copy" size={13} />Copy all</button>
      <button class="btn" data-testid="numbers-save" onClick={save}><Icon name="download" size={13} />Save CSV…</button>
      <button class="btn" onClick={reload} disabled={busy}><Icon name="refresh" size={13} />Refresh</button>
      <button class="btn link" onClick={() => store.set({ carData: {} })}>Car data</button>
      <span class="muted" role="status" data-testid="numbers-said">{said || (busy ? 'Updating…' : 'Click a row to copy it. At ride height, straight ahead.')}</span>
    </div>
    <div class="ascroll">
      <div class="numcols">
        {groups.map((g) => <section class="numgroup" data-testid={`numbers-${g.id}`}>
          <h3>{g.title}</h3>
          {g.rows.map((r) => <button class={'numrow' + (r.value === null ? ' missing' : '')} data-testid={`num-${r.id}`} title={[r.note, r.source ? `Source: ${r.source}` : ''].filter(Boolean).join('\n')}
            onClick={async () => say((await copy(rowText(r))) ? `Copied: ${rowText(r)}` : 'The clipboard is not available')}>
            <span class="nl">{r.label}{r.source === 'assumed' && <span class="srctag assumed">assumed</span>}</span>
            {r.value === null ? <span class="nn">{r.note || 'not available'}</span>
              : <><span class="nv num" data-testid={`numv-${r.id}`}>{valueText(r)}</span><span class="nu">{r.unit}</span></>}
          </button>)}
        </section>)}
        {!groups.length && <div class="empty">No value matches "{q}".</div>}
      </div>
      {data.notes.length > 0 && !q && <div class="numnotes">{data.notes.map((n) => <div class="small muted">{n}</div>)}</div>}
    </div>
  </div>;
}

// ------------------------------------------------------------------------------------------------- steering

type LRow = { rack_mm: number; ok: boolean; inner_deg: number | null; outer_deg: number | null; ackermann_pct: number | null;
  radius_outer_m: number | null; radius_inner_m: number | null; circle_kerb_m: number | null; status: string };
type Lock = { available: boolean; reason?: string; rack_travel_mm: number; rack_source: string; wheelbase_mm: number; track_mm: number;
  steer_axis_track_mm: number; on_centre_deg_per_mm: number; steering_ratio: number | null; lock_to_lock_turns: number | null;
  full: LRow; rows: LRow[]; over_centre_rack_mm: number | null; over_centre_margin_mm: number | null; notes: string[]; ackermann_intent?: string | null };
type Side = { rack_mm: number; inner_deg: number; outer_deg: number; ackermann_pct: number; radius_outer_m: number; circle_kerb_m: number;
  on_centre_deg_per_mm: number; over_centre_rack_mm: number | null; over_centre_margin_mm: number | null };
type Design = { ok: boolean; message: string; target_pct: number; rack_travel_mm: number; keep: string; achieved_pct: number | null;
  tro_before: Vec3; tro_after: Vec3; tro_before_cad: Vec3; tro_after_cad: Vec3; tro_after_cad_right: Vec3; move_mm: Vec3; move_length_mm: number;
  bump_steer_before_deg_per_m: number; bump_steer_after_deg_per_m: number; arm_length_before_mm: number; arm_length_after_mm: number;
  arm_angle_before_deg: number; arm_angle_after_deg: number; before: Side; after: Partial<Side>; cad_axes: string; notes: string[];
  stated_rack_travel_mm: number | null; generation: number };

const KEEP: [string, string][] = [['ratio', 'the steering rate on centre'], ['inner', 'a chosen inner wheel angle at lock'],
  ['arm', 'the steering-arm length'], ['lateral', 'move the point sideways only']];
const xyz = (v: Vec3) => v.map((x) => x.toFixed(2)).join(', ');

export function SteeringPanel() {
  const { data: lock, error, busy } = useEngine<Lock>('/api/steering/lock');
  const gen = useStore((s) => s.model?.generation);
  const [target, setTarget] = useState('100');
  const [rack, setRack] = useState('');
  const [keep, setKeep] = useState('ratio');
  const [inner, setInner] = useState('27');
  const [bs, setBs] = useState(true);
  const [res, setRes] = useState<Design | null>(null);
  const [solving, setSolving] = useState(false);
  const [msg, setMsg] = useState('');
  useEffect(() => { if (lock?.available && !rack) setRack(String(lock.rack_travel_mm)); }, [lock?.rack_travel_mm]);
  if (!lock && error) return <div class="empty err">{error}</div>;
  if (!lock) return <div class="empty">{busy ? 'Solving the steering over the rack travel…' : 'Open a car to see its steering.'}</div>;
  if (!lock.available) return <div class="empty" data-testid="steering-none">Steering: {lock.reason}.</div>;
  const f = lock.full;
  const rows = lock.rows.filter((r) => r.ok);
  const xs = [0, ...rows.map((r) => r.rack_mm)];
  const solve = async () => {
    const t = parseFloat(target), r = parseFloat(rack), i = parseFloat(inner);
    if (!isFinite(t) || !isFinite(r)) { setMsg('Type the Ackermann target and the rack travel as numbers.'); return; }
    setSolving(true); setMsg(''); setRes(null);
    try {
      setRes(await api<Design>('/api/steering/design', { target_pct: t, rack_travel_mm: r, keep, inner_deg: keep === 'inner' ? i : null, keep_bump_steer: bs }));
    } catch (e: any) { setMsg(e.message); } finally { setSolving(false); }
  };
  const apply = async () => {
    if (!res) return;
    const ok = await kin.edit('front', 'TRO', res.tro_after);
    setMsg(ok ? 'The outer tie-rod point is moved (Ctrl+Z undoes it). Save the car to keep it.' : 'The edit was refused.');
    if (ok) setRes(null);
  };
  const stale = res && res.generation !== gen;
  return <div class="apanel" data-testid="steering-panel">
    <div class="steergrid">
      <div class="steercol">
        <table class="findings" data-testid="lock-table">
          <thead><tr><th style={{ textAlign: 'right' }}>Rack (mm)</th><th style={{ textAlign: 'right' }}>Inner (deg)</th><th style={{ textAlign: 'right' }}>Outer (deg)</th>
            <th style={{ textAlign: 'right' }}>Ackermann (%)</th><th style={{ textAlign: 'right' }}>Turning radius (m)</th></tr></thead>
          <tbody>{lock.rows.map((r) => <tr class={r.rack_mm === f.rack_mm ? 'sel' : ''}>
            <td class="val">{fmt(r.rack_mm, 1)}</td>
            {r.ok ? <><td class="val">{fmt(r.inner_deg, 2)}</td><td class="val">{fmt(r.outer_deg, 2)}</td><td class="val">{fmt(r.ackermann_pct, 1)}</td><td class="val">{fmt(r.radius_outer_m, 2)}</td></>
              : <td colSpan={4} class="muted">the linkage does not reach this rack travel</td>}
          </tr>)}</tbody>
        </table>
      </div>
      <div class="steercol mid">
        <div class="steerfacts" data-testid="lock-facts">
          <div><b>Full lock at {fmt(f.rack_mm, 1)} mm of rack{lock.rack_source === 'assumed' ? ' (assumed)' : ''}</b></div>
          <div>Inner <b data-testid="lock-inner">{fmt(f.inner_deg, 2)}°</b>, outer <b data-testid="lock-outer">{fmt(f.outer_deg, 2)}°</b>, Ackermann <b data-testid="lock-ack">{fmt(f.ackermann_pct, 1)} %</b></div>
          <div>Turning radius <b data-testid="lock-radius">{fmt(f.radius_outer_m, 2)} m</b> (outer front wheel), kerb to kerb circle {fmt(f.circle_kerb_m, 2)} m</div>
          <div>On centre {fmt(lock.on_centre_deg_per_mm, 3)} deg/mm{lock.steering_ratio !== null ? `, steering ratio ${fmt(lock.steering_ratio, 1)} : 1, ${fmt(lock.lock_to_lock_turns, 2)} turns lock to lock` : ''}</div>
          <div>{lock.over_centre_rack_mm === null ? 'The linkage does not go over centre within twice the rack travel.'
            : <span class={(lock.over_centre_margin_mm ?? 0) < 0.15 * lock.rack_travel_mm ? 'warnnote' : ''}>Over centre at {fmt(lock.over_centre_rack_mm, 1)} mm of rack: {fmt(lock.over_centre_margin_mm, 1)} mm of margin.</span>}</div>
          {lock.notes.map((n) => <div class="warnnote small">{n}</div>)}
          {lock.rack_source === 'assumed' && <button class="btn link" onClick={() => store.set({ carData: { focus: 'max_rack_travel_mm' } })}>Set the rack travel in Car data</button>}
        </div>
        <Chart width={284} height={150} xLabel="Rack travel (mm)" yLabel="deg" testid="lock-chart" zero
          series={[{ name: 'Inner', color: css('--link-lower'), xs, ys: [0, ...rows.map((r) => r.inner_deg)] }, { name: 'Outer', color: css('--link-tierod'), xs, ys: [0, ...rows.map((r) => r.outer_deg)] }]} />
      </div>
      <div class="steercol design" data-testid="ackermann-design">
        <div class="shead">Ackermann from a target</div>
        <div class="dform">
          <label>Ackermann at full lock <input class="field num" style={{ width: '56px' }} data-testid="ack-target" value={target} onInput={(e) => setTarget((e.target as HTMLInputElement).value)} /> %</label>
          <label>Rack travel each way <input class="field num" style={{ width: '56px' }} data-testid="ack-rack" value={rack} onInput={(e) => setRack((e.target as HTMLInputElement).value)} /> mm</label>
          <label>Keep <select class="field" data-testid="ack-keep" value={keep} onChange={(e) => setKeep((e.target as HTMLSelectElement).value)}>{KEEP.map(([k, l]) => <option value={k}>{l}</option>)}</select></label>
          {keep === 'inner' && <label>Inner angle at lock <input class="field num" style={{ width: '56px' }} data-testid="ack-inner" value={inner} onInput={(e) => setInner((e.target as HTMLInputElement).value)} /> deg</label>}
          <label><input type="checkbox" checked={bs} onChange={(e) => setBs((e.target as HTMLInputElement).checked)} /> keep the bump steer</label>
          <button class="btn primary" data-testid="ack-solve" disabled={solving} onClick={solve}>{solving ? 'Solving…' : 'Find the tie-rod point'}</button>
        </div>
        {msg && <div class="small" role="status" data-testid="ack-msg">{msg}</div>}
        {res && <div class="dres" data-testid="ack-result">
          <div class={res.ok ? '' : 'warnnote'}><b>{res.message}</b></div>
          {stale && <div class="warnnote small">The car has changed since this was solved: solve again before applying.</div>}
          <table class="findings dtab">
            <thead><tr><th>Outer tie-rod point (TRO)</th><th>X, Y, Z in CAD (mm)</th><th /></tr></thead>
            <tbody>
              <tr><td>Now, left</td><td class="num">{xyz(res.tro_before_cad)}</td><td /></tr>
              <tr class="sel"><td>New, left</td><td class="num" data-testid="ack-new-left">{xyz(res.tro_after_cad)}</td>
                <td><button class="iconbtn" aria-label="Copy the left point" title="Copy" onClick={() => void copy(xyz(res.tro_after_cad)).then(() => setMsg('Copied the left point'))}><Icon name="copy" size={13} /></button></td></tr>
              <tr class="sel"><td>New, right</td><td class="num">{xyz(res.tro_after_cad_right)}</td>
                <td><button class="iconbtn" aria-label="Copy the right point" title="Copy" onClick={() => void copy(xyz(res.tro_after_cad_right)).then(() => setMsg('Copied the right point'))}><Icon name="copy" size={13} /></button></td></tr>
            </tbody>
          </table>
          <div class="small muted">{res.cad_axes}. Moved {fmt(res.move_length_mm, 1)} mm: forward {fmt(res.move_mm[0], 1)}, left {fmt(res.move_mm[1], 1)}, up {fmt(res.move_mm[2], 1)} (car frame).</div>
          <table class="findings dtab">
            <thead><tr><th>At {fmt(res.rack_travel_mm, 1)} mm of rack</th><th style={{ textAlign: 'right' }}>Now</th><th style={{ textAlign: 'right' }}>New</th></tr></thead>
            <tbody>
              <tr><td>Ackermann (%)</td><td class="val">{fmt(res.before.ackermann_pct, 1)}</td><td class="val">{fmt(res.after.ackermann_pct, 1)}</td></tr>
              <tr><td>Inner, outer angle (deg)</td><td class="val">{fmt(res.before.inner_deg, 2)}, {fmt(res.before.outer_deg, 2)}</td><td class="val">{fmt(res.after.inner_deg, 2)}, {fmt(res.after.outer_deg, 2)}</td></tr>
              <tr><td>Turning radius (m)</td><td class="val">{fmt(res.before.radius_outer_m, 2)}</td><td class="val">{fmt(res.after.radius_outer_m, 2)}</td></tr>
              <tr><td>Steering rate on centre (deg/mm)</td><td class="val">{fmt(res.before.on_centre_deg_per_mm, 3)}</td><td class="val">{fmt(res.after.on_centre_deg_per_mm, 3)}</td></tr>
              <tr><td>Margin to over centre (mm)</td><td class="val">{res.before.over_centre_margin_mm === null ? 'ample' : fmt(res.before.over_centre_margin_mm, 1)}</td>
                <td class="val">{res.after.over_centre_margin_mm === null || res.after.over_centre_margin_mm === undefined ? 'ample' : fmt(res.after.over_centre_margin_mm, 1)}</td></tr>
              <tr><td>Bump steer (deg/m)</td><td class="val">{fmt(res.bump_steer_before_deg_per_m, 2)}</td><td class="val">{fmt(res.bump_steer_after_deg_per_m, 2)}</td></tr>
              <tr><td>Steering arm (mm, deg inward)</td><td class="val">{fmt(res.arm_length_before_mm, 1)}, {fmt(res.arm_angle_before_deg, 1)}</td><td class="val">{fmt(res.arm_length_after_mm, 1)}, {fmt(res.arm_angle_after_deg, 1)}</td></tr>
            </tbody>
          </table>
          {res.notes.map((n) => <div class="small muted">{n}</div>)}
          {res.stated_rack_travel_mm !== res.rack_travel_mm && <div class="small warnnote">This is solved for {fmt(res.rack_travel_mm, 1)} mm of rack; the car states {res.stated_rack_travel_mm === null ? 'none' : fmt(res.stated_rack_travel_mm, 1) + ' mm'}.
            <button class="btn link" onClick={() => store.set({ carData: { focus: 'max_rack_travel_mm' } })}>Set it in Car data</button></div>}
          <div class="row2"><button class="btn primary" data-testid="ack-apply" disabled={!res.ok || !!stale} onClick={apply}>Move the point on the car</button>
            <span class="small muted">One undo step. The CAD coordinates above are what to model.</span></div>
        </div>}
        {!res && !msg && <div class="small muted">Type the Ackermann you want at full lock. suspkin moves the outer tie-rod point on the upright, keeps the rack where it is, and shows the new point in your CAD coordinates.</div>}
      </div>
    </div>
  </div>;
}
