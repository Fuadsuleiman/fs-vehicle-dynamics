// What moves this: pick a geometry number and the change wanted; the engine lists the single hardpoint moves that
// do it, shortest first, with what else each one changes (design/moves.py). A chosen move is an ordinary point edit.
import { useEffect, useState } from 'preact/hooks';
import { api } from '../api';
import { Icon } from '../icons';
import { kin } from '../kin';
import { fmt, useStore, type Vec3 } from '../store';
import { copy, useEngine } from './Numbers';
import '../lab/numbers.css';

type Target = { id: string; label: string; unit: string; digits: number };
type Info = { targets: Target[]; axles: Record<string, Record<string, number | null>>; generation: number };
type Move = { point: string; axis: string; move_mm: number; direction: string; achieved: number; after: Record<string, number>;
  side: Record<string, number>; xyz_after: Vec3; xyz_after_cad: Vec3; move_cad: Vec3 };
type Found = { target: string; label: string; unit: string; digits: number; change: number; base: Record<string, number>; moves: Move[];
  notes: string[]; cad_axes: string; axle: 'front' | 'rear'; generation: number; max_move_mm: number };

const signed = (v: number, d: number) => (v > 0 ? '+' : '') + fmt(v, d);
const xyz = (v: Vec3) => v.map((x) => x.toFixed(2)).join(', ');

export function MovesPanel() {
  const { data: info, error, busy } = useEngine<Info>('/api/moves/info');
  const gen = useStore((s) => s.model?.generation);
  const [axle, setAxle] = useState<'front' | 'rear'>('front');
  const [target, setTarget] = useState('krc_height_mm');
  const [mode, setMode] = useState<'by' | 'to'>('by');
  const [amount, setAmount] = useState('-10');
  const [maxMove, setMaxMove] = useState('25');
  const [res, setRes] = useState<Found | null>(null);
  const [msg, setMsg] = useState('');
  const [working, setWorking] = useState(false);
  useEffect(() => { if (info && !info.axles[axle]) setAxle(Object.keys(info.axles)[0] as 'front' | 'rear'); }, [info]);
  if (!info && error) return <div class="empty err">{error}</div>;
  if (!info) return <div class="empty">{busy ? 'Reading the geometry…' : 'Open a car to search its hardpoints.'}</div>;
  const t = info.targets.find((x) => x.id === target) ?? info.targets[0];
  const now = info.axles[axle]?.[t.id];
  const find = async () => {
    const a = parseFloat(amount), mm = parseFloat(maxMove);
    if (!isFinite(a) || !isFinite(mm)) { setMsg('Type the change and the longest move as numbers.'); return; }
    if (mode === 'to' && (now === null || now === undefined)) { setMsg('This axle has no such number.'); return; }
    const change = mode === 'to' ? a - (now as number) : a;
    if (change === 0) { setMsg('That is the value the car has now.'); return; }
    setWorking(true); setMsg(''); setRes(null);
    try { setRes(await api<Found>('/api/moves/find', { axle, target: t.id, change, max_move_mm: mm })); }
    catch (e: any) { setMsg(e.message); } finally { setWorking(false); }
  };
  const apply = async (m: Move) => {
    if (!res) return;
    const ok = await kin.edit(res.axle, m.point, m.xyz_after);
    setMsg(ok ? `${m.point} is moved ${fmt(Math.abs(m.move_mm), 2)} mm ${m.direction} (Ctrl+Z undoes it). Save the car to keep it.` : 'The edit was refused.');
    if (ok) setRes(null);
  };
  const stale = res && res.generation !== gen;
  const label = (id: string) => info.targets.find((x) => x.id === id);
  return <div class="apanel" data-testid="moves-panel">
    <div class="dform" style={{ padding: '4px 8px' }}>
      <label>Axle <select class="field" data-testid="moves-axle" value={axle} onChange={(e) => { setAxle((e.target as HTMLSelectElement).value as 'front' | 'rear'); setRes(null); }}>
        {Object.keys(info.axles).map((a) => <option value={a}>{a === 'front' ? 'Front' : 'Rear'}</option>)}</select></label>
      <label>Change <select class="field" data-testid="moves-target" value={t.id} onChange={(e) => { setTarget((e.target as HTMLSelectElement).value); setRes(null); }}>
        {info.targets.filter((x) => info.axles[axle]?.[x.id] !== null && info.axles[axle]?.[x.id] !== undefined).map((x) => <option value={x.id}>{x.label}</option>)}</select></label>
      <span class="muted">now <b data-testid="moves-now">{now === null || now === undefined ? 'none' : fmt(now, t.digits)}</b> {t.unit !== '-' ? t.unit : ''}</span>
      <label><select class="field" data-testid="moves-mode" value={mode} onChange={(e) => setMode((e.target as HTMLSelectElement).value as 'by' | 'to')}>
        <option value="by">by</option><option value="to">to</option></select>
        <input class="field num" style={{ width: '64px' }} data-testid="moves-amount" value={amount} onInput={(e) => setAmount((e.target as HTMLInputElement).value)} /> {t.unit !== '-' ? t.unit : ''}</label>
      <label>Longest move <input class="field num" style={{ width: '48px' }} data-testid="moves-max" value={maxMove} onInput={(e) => setMaxMove((e.target as HTMLInputElement).value)} /> mm</label>
      <button class="btn primary" data-testid="moves-find" disabled={working} onClick={find}>{working ? 'Searching…' : 'Find the moves'}</button>
      {msg && <span class="small" role="status" data-testid="moves-msg">{msg}</span>}
    </div>
    {!res && !msg && <div class="small muted" style={{ padding: '2px 8px' }}>Pick a number and the change you want. suspkin tries every hardpoint in every direction, keeps the moves that do it within the longest move,
      solves each one on the moved geometry, and lists them shortest first with everything else they change.</div>}
    {res && <div style={{ flex: 1, minHeight: 0, overflow: 'auto' }}>
      {stale && <div class="warnnote small" style={{ padding: '2px 8px' }}>The car has changed since this search: search again before applying.</div>}
      <table class="findings dtab" data-testid="moves-table">
        <thead><tr><th>Point</th><th>Move</th><th style={{ textAlign: 'right' }}>{res.label} after{res.unit !== '-' ? ` (${res.unit})` : ''}</th><th>What else changes</th><th>New point, X, Y, Z in CAD (mm)</th><th /></tr></thead>
        <tbody>{res.moves.map((m) => <tr>
          <td><b>{m.point}</b></td>
          <td class="num">{fmt(Math.abs(m.move_mm), 2)} mm {m.direction}</td>
          <td class="val">{fmt(m.after[res.target], res.digits)} ({signed(m.achieved, res.digits)})</td>
          <td>{Object.keys(m.side).length === 0 ? <span class="muted">nothing above the display threshold</span>
            : Object.entries(m.side).map(([k, v], i) => { const l = label(k); return <span>{i ? ', ' : ''}{(l?.label ?? k).toLowerCase()} {signed(v, l?.digits ?? 2)}{l && l.unit !== '-' ? ' ' + l.unit : ''}</span>; })}</td>
          <td class="num">{xyz(m.xyz_after_cad)}</td>
          <td><div style={{ display: 'flex', gap: '4px', alignItems: 'center' }}>
            <button class="iconbtn" aria-label={`Copy the new ${m.point} point`} title="Copy the coordinates" onClick={() => void copy(xyz(m.xyz_after_cad)).then(() => setMsg(`Copied the new ${m.point} point`))}><Icon name="copy" size={13} /></button>
            <button class="btn" data-testid="moves-apply" disabled={!!stale} onClick={() => void apply(m)}>Move it</button></div></td>
        </tr>)}</tbody>
      </table>
      {res.moves.length > 0 && <div class="small muted" style={{ padding: '2px 8px' }}>Coordinates are in {res.cad_axes}, left side.</div>}
      {res.notes.map((n) => <div class="small muted" style={{ padding: '0 8px' }}>{n}</div>)}
    </div>}
  </div>;
}
