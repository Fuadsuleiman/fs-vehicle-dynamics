// Strength checks on the loads the engine already computes (suspkin/strength.py, docs/strength.md): safety factors of
// the links as pin-ended tubes over the load cases, and the solid and hollow sections of an anti-roll bar for a rate.
import { useEffect, useRef, useState } from 'preact/hooks';
import { api } from '../api';
import { useLab, type SideId } from '../lab/lab';
import { fmt, useStore } from '../store';
import '../lab/numbers.css';

type Mat = { id: string; label: string; E_MPa: number; G_MPa: number; yield_MPa: number };
type Tube = { od_mm: number; wall_mm: number; material: string };
type Row = { axle: 'front' | 'rear'; member: string; label: string; length_mm: number; tension_N: number; compression_N: number;
  tension_case: string; compression_case: string; tube: Tube & { yield_MPa: number }; example: boolean; buckling_method: string;
  sf_yield_tension: number | null; sf_yield_compression: number | null; sf_buckling: number | null; sf_min: number | null; governs: string; mass_g: number };
type Links = { ok: boolean; message?: string; rows: Row[]; notes: string[]; cases: { name: string; ax_g: number; ay_g: number; vertical_g: number }[] };
type Tubes = Record<string, Record<string, Tube>>;

let MATS: Mat[] | null = null;
async function materials(): Promise<Mat[]> {
  if (!MATS) MATS = (await api<{ materials: Mat[] }>('/api/strength/info')).materials;
  return MATS;
}
const sf = (v: number | null) => (v === null ? '' : v >= 100 ? '>100' : v.toFixed(v < 10 ? 2 : 1));
const sfClass = (v: number | null) => (v === null ? '' : v < 1 ? 'dbad' : v < 1.5 ? 'warnnote' : '');
const load = (name: string): Tubes => { try { return JSON.parse(localStorage.getItem('suspkin.tubes.' + name) ?? '{}'); } catch { return {}; } };
const save = (name: string, t: Tubes) => { try { localStorage.setItem('suspkin.tubes.' + name, JSON.stringify(t)); } catch { /* private mode: kept for this session only */ } };

/** The Forces tab's second view: every link's worst tension and compression over the load cases against its tube. */
export function LinkStrength() {
  const name = useStore((s) => s.model?.name ?? '');
  const gen = useStore((s) => s.model?.generation);
  const cases = useStore((s) => s.forceCases);
  const fc = useStore((s) => s.forceCase);
  const veh = useStore((s) => s.forceVehicle);
  const [tubes, setTubes] = useState<Tubes>(() => load(name));
  const [mats, setMats] = useState<Mat[]>([]);
  const [res, setRes] = useState<Links | null>(null);
  const [err, setErr] = useState('');
  const timer = useRef<number | undefined>(undefined);
  useEffect(() => { void materials().then(setMats); }, []);
  useEffect(() => { setTubes(load(name)); }, [name]);
  useEffect(() => {
    window.clearTimeout(timer.current);
    timer.current = window.setTimeout(() => {
      // the standard cases, with the accelerations of the one being edited in the Forces tab
      const list = cases.map((c) => (fc && fc.name === c.name ? fc : c)).map((c) => ({ name: c.name, ax_g: c.ax_g, ay_g: c.ay_g, vertical_g: c.vertical_g }));
      api<Links>('/api/strength/links', { cases: list.length ? list : undefined, tubes, vehicle: veh })
        .then((r) => { setRes(r); setErr(r.ok ? '' : (r.message ?? 'The link forces could not be computed.')); })
        .catch((e) => setErr(e.message));
    }, 250);
    return () => window.clearTimeout(timer.current);
  }, [gen, JSON.stringify(tubes), JSON.stringify(fc), cases.length]);
  const edit = (r: Row, patch: Partial<Tube>) => {
    const cur: Tube = tubes[r.axle]?.[r.member] ?? { od_mm: r.tube.od_mm, wall_mm: r.tube.wall_mm, material: r.tube.material };
    const next = { ...tubes, [r.axle]: { ...(tubes[r.axle] ?? {}), [r.member]: { ...cur, ...patch } } };
    setTubes(next); save(name, next);
  };
  const all = (r: Row) => {                         // this row's tube on every link of the axle
    const t: Tube = { od_mm: r.tube.od_mm, wall_mm: r.tube.wall_mm, material: r.tube.material };
    const next = { ...tubes, [r.axle]: Object.fromEntries((res?.rows ?? []).filter((x) => x.axle === r.axle).map((x) => [x.member, t])) };
    setTubes(next); save(name, next);
  };
  const numIn = (r: Row, k: 'od_mm' | 'wall_mm', id: string) => <input class="field num" style={{ width: '46px' }} data-testid={id} value={String(r.tube[k])}
    aria-label={`${r.label}: ${k === 'od_mm' ? 'outer diameter' : 'wall thickness'} in mm`}
    onChange={(e) => { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v) && v > 0) edit(r, { [k]: v }); }} />;
  if (err && !res?.ok) return <div class="empty err" data-testid="strength-error">{err}</div>;
  if (!res) return <div class="empty">Solving the four load cases…</div>;
  return <div class="ascroll" data-testid="strength-panel">
    {err && <div class="warnnote small" style={{ padding: '2px 8px' }} role="status">{err}</div>}
    <table class="findings dtab" data-testid="strength-table">
      <thead><tr><th>Link</th><th style={{ textAlign: 'right' }}>Length (mm)</th><th style={{ textAlign: 'right' }}>Most tension (N)</th><th style={{ textAlign: 'right' }}>Most compression (N)</th>
        <th>Tube: outer diameter x wall (mm), material</th><th style={{ textAlign: 'right' }}>Yield</th><th style={{ textAlign: 'right' }}>Buckling</th><th style={{ textAlign: 'right' }}>Lowest factor</th></tr></thead>
      <tbody>{res.rows.map((r) => <tr data-member={`${r.axle}-${r.member}`}>
        <td>{r.axle === 'front' ? 'Front' : 'Rear'} {r.label.replace(/ [A-Z0-9]+-[A-Z0-9]+$/, '')}{r.example && <span class="muted"> (example tube)</span>}</td>
        <td class="val">{fmt(r.length_mm, 0)}</td>
        <td class="val" title={r.tension_case}>{r.tension_N > 0 ? fmt(r.tension_N, 0) : ''}</td>
        <td class="val" title={r.compression_case}>{r.compression_N > 0 ? fmt(r.compression_N, 0) : ''}</td>
        <td><div style={{ display: 'flex', gap: '4px', alignItems: 'center' }}>
          {numIn(r, 'od_mm', 'tube-od')} x {numIn(r, 'wall_mm', 'tube-wall')}
          <select class="field" aria-label={`${r.label}: material`} value={r.tube.material} onChange={(e) => edit(r, { material: (e.target as HTMLSelectElement).value })}>
            {mats.map((m) => <option value={m.id}>{m.label}, {fmt(m.yield_MPa, 0)} MPa</option>)}</select>
          <button class="btn link" title="Use this tube for every link of this axle" onClick={() => all(r)}>all {r.axle}</button></div></td>
        <td class="val">{sf(r.sf_yield_tension !== null && r.sf_yield_compression !== null ? Math.min(r.sf_yield_tension, r.sf_yield_compression) : r.sf_yield_tension ?? r.sf_yield_compression)}</td>
        <td class="val" title={r.sf_buckling === null ? 'never in compression in these cases' : `${r.buckling_method} column`}>{sf(r.sf_buckling)}</td>
        <td class={'val ' + sfClass(r.sf_min)} data-testid="sf-min"><b>{sf(r.sf_min)}</b> <span class="muted">{r.governs}</span></td>
      </tr>)}</tbody>
    </table>
    <div class="small muted" style={{ padding: '2px 8px' }}>Cases: {res.cases.map((c) => `${c.name.replace(/_/g, ' ')} (${fmt(c.ax_g, 1)}, ${fmt(c.ay_g, 1)}, ${fmt(c.vertical_g, 1)} g)`).join('; ')}. Hover a force for the case and corner that give it. Tubes are kept on this computer for this car.</div>
    {res.notes.map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
  </div>;
}

type BarRow = { od_mm: number; id_mm: number; wall_mm: number; solid: boolean; mass_g: number; sf_shear: number | null; max_twist_deg: number; mass_saving_pct?: number; thin: boolean };
type Bar = { solid: BarRow; hollow: BarRow[]; notes: string[]; twist_deg: number | null; rate_Nm_per_deg: number };

/** Setup lab: the solid bar and the hollow sections that give the bar rate of a lab setup over an active length. */
export function BarSizer() {
  const result = useLab((s) => s.result);
  const [which, setWhich] = useState('b-1');
  const [len, setLen] = useState('400');
  const [mat, setMat] = useState('steel_42crmo4_qt');
  const [mats, setMats] = useState<Mat[]>([]);
  const [res, setRes] = useState<Bar | null>(null);
  const [msg, setMsg] = useState('');
  useEffect(() => { void materials().then(setMats); }, []);
  const [side, ax] = which.split('-') as [SideId, string];
  const r = result[side];
  const i = Number(ax);
  const rate = r?.kpi.arb_bar_Nm_per_deg?.[i] ?? 0;
  const twist = r ? Math.abs(r.points[r.points.length - 1]?.arb_twist_deg?.[i] ?? 0) : 0;
  const size = async () => {
    const L = parseFloat(len);
    setRes(null);
    if (!(rate > 0)) { setMsg('This setup has no bar on that axle: give it a bar first.'); return; }
    if (!isFinite(L) || L <= 0) { setMsg('Type the active length of the bar in mm.'); return; }
    try { setRes(await api<Bar>('/api/strength/bar', { rate_Nm_per_deg: rate, length_mm: L, material: mat, twist_deg: twist > 0 ? twist : null })); setMsg(''); }
    catch (e: any) { setMsg(e.message); }
  };
  const line = (b: BarRow) => <tr><td>{b.solid ? 'Solid' : 'Tube'}</td><td class="val">{fmt(b.od_mm, 1)}</td><td class="val">{b.solid ? '' : fmt(b.wall_mm, 2)}{b.thin ? ' thin' : ''}</td>
    <td class="val">{fmt(b.mass_g, 0)}</td><td class="val">{b.solid ? '' : fmt(b.mass_saving_pct ?? 0, 0) + ' %'}</td>
    <td class={'val ' + sfClass(b.sf_shear)}>{b.sf_shear === null ? `up to ${fmt(b.max_twist_deg, 1)}°` : sf(b.sf_shear)}</td></tr>;
  return <div class="labtargets" data-testid="bar-sizer">
    <div class="shead">Size a bar</div>
    <div class="dform">
      <label>Bar <select class="field" style={{ minWidth: '84px' }} data-testid="bar-which" value={which} onChange={(e) => { setWhich((e.target as HTMLSelectElement).value); setRes(null); }}>
        <option value="a-0">A front</option><option value="a-1">A rear</option><option value="b-0">B front</option><option value="b-1">B rear</option></select></label>
      <span class="muted small">rate {fmt(rate, 1)} N m/deg, {fmt(twist, 1)}° of twist at the limit</span>
      <label>Active length <input class="field num" style={{ width: '52px' }} data-testid="bar-length" value={len} onInput={(e) => setLen((e.target as HTMLInputElement).value)} /> mm</label>
      <label style={{ flex: '1 1 100%' }}>Material <select class="field" style={{ flex: 1, minWidth: 0 }} value={mat} onChange={(e) => setMat((e.target as HTMLSelectElement).value)}>{mats.map((m) => <option value={m.id}>{m.label}</option>)}</select></label>
      <button class="btn" data-testid="bar-size" onClick={() => void size()}>Size it</button>
    </div>
    {msg && <div class="small" role="status" data-testid="bar-msg" style={{ padding: '0 8px' }}>{msg}</div>}
    {res && <table class="findings dtab" data-testid="bar-table">
      <thead><tr><th /><th style={{ textAlign: 'right' }}>Outer (mm)</th><th style={{ textAlign: 'right' }}>Wall (mm)</th><th style={{ textAlign: 'right' }}>Mass (g)</th><th style={{ textAlign: 'right' }}>Saves</th><th style={{ textAlign: 'right' }}>Factor in shear</th></tr></thead>
      <tbody>{line(res.solid)}{res.hollow.map(line)}</tbody>
    </table>}
    {res && res.notes.map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
  </div>;
}
