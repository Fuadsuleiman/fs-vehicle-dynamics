// Car data: what the car needs beyond its hardpoints (springs, damper stroke and position, bump stops, mass, CG,
// weight split, brake bias, brake and drive layout). Every field is optional, has its unit and one line on why it
// matters. Values go into the project's vehicle block (suspkin/server/cardata.py) and are saved with File, Save.
import { useEffect, useState, useRef } from 'preact/hooks';
import { api, EngineDown } from '../api';
import { adoptModel } from '../align';
import { Icon } from '../icons';
import { pushUndo, store, useStore } from '../store';

type Field = { id: string; key: string; axle: string | null; label: string; unit: string; kind: 'number' | 'pair' | 'choice';
  options: string[]; value: any; source: string; why: string };
type Missing = { id: string; axle: string | null; text: string };

const GROUPS: { title: string; keys: string[] }[] = [
  { title: 'Springs', keys: ['spring_rate_front', 'spring_rate_rear'] },
  { title: 'Dampers and travel', keys: ['damper_stroke_mm', 'damper_compressed_at_design_mm', 'bump_stop_gap_mm', 'bump_stop_rate_N_per_mm', 'design_travel_mm'] },
  { title: 'Mass and CG', keys: ['mass_kg', 'cg_height_mm', 'front_weight_fraction', 'driver_mass_kg'] },
  { title: 'Brakes and drive', keys: ['brake_front_fraction', 'brake_reaction', 'drive', 'drive_reaction'] },
  { title: 'Tyres and the ground clearance load cases', keys: ['tyre_vertical_stiffness_N_per_mm', 'max_braking_g', 'max_lateral_g'] },
];

const text = (f: Field, v: any) => (v === null || v === undefined ? '' : f.kind === 'pair' && Array.isArray(v) ? v.join(', ') : String(v));

/** One line per missing value, each with a Set button that opens the form on that field. */
export function MissingData(p: { compact?: boolean }) {
  const missing = useStore((s) => (s.model as any)?.car_data?.missing as Missing[] | undefined);
  if (!missing?.length) return null;
  return <div class="missing" data-testid="missing-data">
    {missing.map((m) => <div class="mline" data-testid={`missing-${m.id}`}>
      <Icon name="info-circle" size={14} /><span>{m.text}</span>
      <button class="btn link" data-testid={`missing-set-${m.id}`} onClick={() => store.set({ carData: { focus: m.id } })}>Set</button>
    </div>)}
  </div>;
}

export function CarDataDialog() {
  const open = useStore((s) => s.carData);
  const model = useStore((s) => s.model);
  const [fields, setFields] = useState<Field[]>([]);
  const [vals, setVals] = useState<Record<string, string>>({});
  const [canSave, setCanSave] = useState(true);
  const [busy, setBusy] = useState(false);
  const [err, setErr] = useState('');
  const [done, setDone] = useState('');
  const [warn, setWarn] = useState('');
  // fields typed in since the form opened: the values that arrive from the engine a moment later must not wipe them
  // (on a slow drive the form is on screen, and being typed into, before its values have loaded)
  const typed = useRef(new Set<string>());
  // forgotten when the form is opened anew, and at once: done a frame later (in an effect) it also forgot what was
  // typed in that first frame, and the values arriving from the engine then wiped it
  const openedFor = useRef<unknown>(null);
  if (openedFor.current !== open) { openedFor.current = open; typed.current.clear(); }
  const edit = (id: string, v: string) => { typed.current.add(id); setVals((cur) => ({ ...cur, [id]: v })); };
  useEffect(() => {
    if (!open || !model) return;
    setErr(''); setDone('');
    api<any>('/api/car_data').then((r) => {
      setFields(r.fields); setCanSave(r.can_save !== false);
      setVals((cur) => Object.fromEntries(r.fields.map((f: Field) => [f.id,
        typed.current.has(f.id) ? cur[f.id] ?? '' : text(f, f.source === 'project' ? f.value : '')])));
      setTimeout(() => { const el = document.querySelector(`[data-testid="cd-${open.focus}"]`) as HTMLInputElement | null; el?.focus(); }, 30);
    }).catch((e) => setErr(e.message));
  }, [open, model?.generation]);
  if (!open || !model) return null;
  const close = () => store.set({ carData: null });
  const parse = (f: Field, t: string): any => {
    const s = t.trim();
    if (s === '') return null;
    if (f.kind === 'choice') return s;
    if (f.kind === 'pair') {
      const xs = s.split(/[,;\s]+/).filter(Boolean).map(Number);
      if (xs.length !== 2 || !xs.every(isFinite)) throw new Error(`${f.label}: give bump and rebound in mm, e.g. 30, 30`);
      return xs;
    }
    const x = Number(s.replace(',', '.'));
    if (!isFinite(x)) throw new Error(`${f.label}: a number in ${f.unit}`);
    return x;
  };
  const apply = async () => {
    setBusy(true); setErr(''); setDone('');
    try {
      const values: Record<string, any> = {};
      for (const f of fields) {
        const before = text(f, f.source === 'project' ? f.value : '');
        if ((vals[f.id] ?? '') !== before) values[f.id] = parse(f, vals[f.id] ?? '');
      }
      if (!Object.keys(values).length) { setDone('Nothing changed.'); return; }
      // what the project itself held in each changed field (null = not set there): the way back for Ctrl+Z
      const before: Record<string, any> = {};
      for (const f of fields) if (f.id in values) before[f.id] = f.source === 'project' ? f.value : null;
      const r = await api<any>('/api/car_data', { values });
      const ids = Object.keys(values);
      const one = ids.length === 1 ? fields.find((f) => f.id === ids[0]) : null;
      pushUndo({ kind: 'cardata', before, after: values, label: one ? `${one.label.toLowerCase()} in the car data` : `${ids.length} car data values` });
      setFields(r.car_data.fields);
      typed.current.clear();                           // applied: the form shows the car's values again
      await adoptModel(r.model);
      const n = r.car_data.missing.length;
      setWarn((r.warnings ?? []).join(' '));
      setDone(`Applied to the car${canSave ? '; File, Save writes it into the project' : '; this car has no project file, so use File, Save as to keep it'}.${n ? ` ${n} value${n > 1 ? 's' : ''} still missing.` : ''}`);
      store.set({ message: 'Car data applied' });
    } catch (e: any) { if (!(e instanceof EngineDown)) setErr(e.message); } finally { setBusy(false); }
  };
  const byKey = (k: string) => fields.filter((f) => f.key === k);
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget && !busy) close(); }}>
    <div class="dialog cardata" role="dialog" aria-label="Car data" data-testid="cardata-dialog">
      <div class="phead">Car data<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <div class="muted small">{open.fromImport ? 'The STEP import finds the hardpoints, not these. ' : ''}Every field is optional: leave it blank where it is not known yet. A blank field with a grey value takes it from the hardpoint file.</div>
        <div class="cdscroll">
          {GROUPS.map((g) => <div class="cdgroup">
            <div class="gh">{g.title}</div>
            {g.keys.flatMap(byKey).map((f) => <div class="cdrow">
              <label for={`cd-${f.id}`}>{f.label}</label>
              {f.kind === 'choice'
                ? <select id={`cd-${f.id}`} data-testid={`cd-${f.id}`} value={vals[f.id] ?? ''} onChange={(e) => edit(f.id, (e.target as HTMLSelectElement).value)}>
                    <option value="">{f.source === 'car file' ? `${f.value} (car file)` : 'not set'}</option>
                    {f.options.map((o) => <option value={o}>{o}</option>)}</select>
                : <input id={`cd-${f.id}`} class="field num" data-testid={`cd-${f.id}`} value={vals[f.id] ?? ''}
                    placeholder={f.source === 'car file' ? `${text(f, f.value)} (car file)` : 'not set'}
                    onInput={(e) => edit(f.id, (e.target as HTMLInputElement).value)}
                    onKeyDown={(e) => { if (e.key === 'Enter') void apply(); }} />}
              <span class="u">{f.unit === '-' ? '' : f.unit}</span>
              <span class="why">{f.why}</span>
            </div>)}
          </div>)}
        </div>
        {err && <div class="err" data-testid="cardata-error">{err}</div>}
        {done && <div class="small" data-testid="cardata-done">{done}</div>}
        {warn && <div class="small" style={{ color: 'var(--warning-text)' }} data-testid="cardata-warning">{warn}</div>}
      </div>
      <div class="row"><button class="btn" onClick={close}>Close</button>
        <button class="btn primary" data-testid="cardata-apply" disabled={busy} onClick={() => void apply()}>{busy ? 'Applying…' : 'Apply'}</button></div>
    </div>
  </div>;
}

/** The STEP import's offer at save time: the car's data beyond its hardpoints, in a toast that does not block. */
export function CarDataOffer() {
  const offer = useStore((s) => s.carDataOffer);
  const n = useStore((s) => ((s.model as any)?.car_data?.missing ?? []).length as number);
  if (!offer || !n) return null;
  return <div class="toast offer" role="status" data-testid="cardata-offer">
    <Icon name="info-circle" size={16} />
    <span class="msg">The import found the hardpoints. The spring rates, damper stroke, mass and brakes are not set yet ({n} missing).</span>
    <button class="btn" data-testid="cardata-offer-open" onClick={() => store.set({ carDataOffer: false, carData: { fromImport: true } })}>Car data</button>
    <button class="iconbtn" aria-label="Close the message" onClick={() => store.set({ carDataOffer: false })}><Icon name="x" size={14} /></button>
  </div>;
}
