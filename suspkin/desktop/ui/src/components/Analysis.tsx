// Bottom-panel tabs for the visual analyses: clearance of nominated pairs, axial forces under a load case and
// the measurements. Values are the engine's (server/visuals.py) except the measurements (drawn geometry).
import { useEffect, useState } from 'preact/hooks';
import { LinkStrength } from './Strength';
import { Icon } from '../icons';
import { kin } from '../kin';
import { CORNER_NAME, CORNERS, store, useStore, fmt, type Corner } from '../store';
import { MEASURE_LABEL, Visuals, visuals } from '../visuals';
import { forceGradient, forceText } from '../viewport/forces';

const LV_TEXT = { bad: 'below threshold', near: 'within 2x threshold', ok: 'clear', none: '-' };

export function ClearancePanel() {
  const c = useStore((s) => s.clearance);
  const active = useStore((s) => s.active);
  const report = useStore((s) => s.report);
  const model = useStore((s) => s.model);
  const rack = useStore((s) => s.rack);
  const [adding, setAdding] = useState<{ a: string; b: string }>({ a: '', b: '' });
  useEffect(() => { if (model && (!c || c.corner !== active)) void visuals.openClearance(active); }, [active, model]);
  useEffect(() => { visuals.drawClearance(); return () => { visuals.drawClearance(); }; }, [c?.rows, c?.threshold]);
  if (!c) return <div class="empty">Open a car to measure clearance.</div>;
  const findings = (report?.findings ?? []).filter((f) => f.id.startsWith('clearance') && (!f.where.corner || f.where.corner === c.corner));
  const label = (n: string) => c.items.find((i) => i.name === n)?.label ?? n;
  // sweep minima only for the geometry, rack and travel they were measured at (an edit or a rack change drops them)
  const sa = c.sweepAt;
  const swept = !!(c.sweep && sa && model && sa.generation === model.generation && sa.rack === rack && sa.travel === kin.travelKey(c.corner));
  return <div class="apanel" data-testid="clearance-panel">
    <div class="atools">
      <span>{CORNER_NAME[c.corner]}</span>
      <label>Threshold <input class="field num" style={{ width: '56px' }} aria-label="Clearance threshold in mm" data-testid="clr-threshold" value={String(c.threshold)}
        onChange={(e) => { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v) && v >= 0) visuals.setThreshold(v); }} /> mm</label>
      <button class="btn" disabled={c.busy} data-testid="clr-sweep" onClick={() => visuals.measureClearance(true)}>Over the sweep</button>
      <span class="muted" data-testid="clr-sweep-label">{c.busy ? 'Measuring…' : swept && sa ? `Sweep: bump ${fmt(sa.lo, 1)} to ${fmt(sa.hi, 1)} mm at rack ${fmt(sa.rack, 1)} mm (design travel)` : 'Current pose'}</span>
      <span class="muted" style={{ marginLeft: 'auto' }}>Rim: {c.rim}</span>
    </div>
    {c.error && <div class="err" style={{ padding: '0 8px' }}>{c.error}</div>}
    <div class="ascroll">
      <table class="findings" data-testid="clr-table">
        <thead><tr><th>Pair</th><th style={{ textAlign: 'right' }}>Now (mm)</th><th style={{ textAlign: 'right' }}>Sweep min (mm)</th><th>At</th><th>Status</th><th /></tr></thead>
        <tbody>
          {c.rows.map((row) => {
            const r = swept ? row : { ...row, sweep: null };
            const lv = Visuals.level(r.now.mm, c.threshold), lvs = Visuals.level(r.sweep?.min_mm, c.threshold);
            const worst = lvs === 'bad' || lv === 'bad' ? 'bad' : lvs === 'near' || lv === 'near' ? 'near' : lv;
            const f = findings.find((x) => x.data?.pair === r.pair);
            return <tr data-testid="clr-row" data-pair={r.pair} data-level={lv}>
              <td>{r.label_a} to {r.label_b}{f && <a href="#" style={{ marginLeft: '6px' }} data-testid="clr-finding" onClick={(e) => { e.preventDefault(); void kin.showFinding(f); }}>checker: {f.severity === 'critical' ? 'error' : 'warning'}</a>}</td>
              <td class={`val clr-${lv}`} data-testid="clr-now">{fmt(r.now.mm, 1)}</td>
              <td class={`val clr-${lvs}`} data-testid="clr-min">{r.sweep ? fmt(r.sweep.min_mm, 1) : '-'}</td>
              <td>{r.sweep ? `bump ${fmt(r.sweep.bump, 1)} mm` : ''}</td>
              <td><span class={`clr-dot clr-${worst}`} />{LV_TEXT[worst]}</td>
              <td><button class="iconbtn" aria-label={`Remove ${r.pair}`} onClick={() => visuals.setPairs(c.pairs.filter((p) => p.join('~') !== r.pair))}><Icon name="x" size={13} /></button></td>
            </tr>;
          })}
        </tbody>
      </table>
      <div class="atools">
        <span>Nominate</span>
        <select aria-label="First item" value={adding.a} onChange={(e) => setAdding({ ...adding, a: (e.target as HTMLSelectElement).value })}>
          <option value="">first item</option>{c.items.map((i) => <option value={i.name}>{i.label}</option>)}
        </select>
        <select aria-label="Second item" value={adding.b} onChange={(e) => setAdding({ ...adding, b: (e.target as HTMLSelectElement).value })}>
          <option value="">second item</option>{c.items.map((i) => <option value={i.name}>{i.label}</option>)}
        </select>
        <button class="btn" disabled={!adding.a || !adding.b || adding.a === adding.b} onClick={() => { visuals.setPairs([...c.pairs, [adding.a, adding.b]]); setAdding({ a: '', b: '' }); }}>Add pair</button>
        {findings.length > 0 && <span class="muted">{findings.length} clearance finding{findings.length > 1 ? 's' : ''} from the checker</span>}
        {!report && <span class="muted">Run checks to link the checker's clearance findings.</span>}
        <span class="muted" style={{ marginLeft: 'auto' }}>{c.items.length} items: links, rod ends, {label('rim') === 'rim' ? 'rim' : 'no rim'}{store.get().cad ? ', CAD parts' : ''}</span>
      </div>
    </div>
  </div>;
}

const VEHICLE_LABEL: Record<string, string> = { mass_kg: 'Mass (kg)', cg_height_mm: 'CG height (mm)', front_weight_fraction: 'Front weight fraction',
  wheelbase_mm: 'Wheelbase (mm)', unsprung_mass_front_kg: 'Unsprung mass front (kg)', unsprung_mass_rear_kg: 'Unsprung mass rear (kg)' };

export function ForcesPanel() {
  const strength = useStore((s) => s.strengthView);
  const setStrength = (v: boolean) => store.set({ strengthView: v });
  const cases = useStore((s) => s.forceCases);
  const fc = useStore((s) => s.forceCase);
  const f = useStore((s) => s.forces);
  const colourBy = useStore((s) => s.colourBy);
  const active = useStore((s) => s.active);
  const veh = useStore((s) => s.forceVehicle);
  useEffect(() => { if (!f) void visuals.fetchForces(); }, []);
  const setG = (k: 'ax_g' | 'ay_g' | 'vertical_g', v: string) => {
    const x = parseFloat(v);
    if (fc && isFinite(x)) visuals.setForceCase({ ...fc, [k]: x, label: fc.label });
  };
  const members = f?.corners?.[active]?.members ?? [];
  return <div class="apanel" data-testid="forces-panel">
    <div class="atools">
      <div class="seg" role="group" aria-label="Load case">
        {cases.map((c) => <button class="btn" aria-pressed={fc?.name === c.name} data-testid={`case-${c.name}`} onClick={() => visuals.setForceCase(c)}>{c.label}</button>)}
      </div>
      {fc && <>
        <label>a<sub>x</sub> <input class="field num g" aria-label="Longitudinal acceleration in g" data-testid="g-ax" value={String(fc.ax_g)} onChange={(e) => setG('ax_g', (e.target as HTMLInputElement).value)} /> g</label>
        <label>a<sub>y</sub> <input class="field num g" aria-label="Lateral acceleration in g" data-testid="g-ay" value={String(fc.ay_g)} onChange={(e) => setG('ay_g', (e.target as HTMLInputElement).value)} /> g</label>
        <label>Vertical <input class="field num g" aria-label="Vertical load factor in g" data-testid="g-vz" value={String(fc.vertical_g)} onChange={(e) => setG('vertical_g', (e.target as HTMLInputElement).value)} /> g</label>
      </>}
      <button class="btn" aria-pressed={colourBy === 'force'} data-testid="colour-force" onClick={() => visuals.setColourBy(colourBy === 'force' ? 'family' : 'force')}>
        {colourBy === 'force' ? 'Colour by link family' : 'Colour links by force'}</button>
      <button class="btn" aria-pressed={strength} data-testid="forces-strength" title="Every link's worst tension and compression over the four load cases against its tube: yield and buckling"
        onClick={() => setStrength(!strength)}>Safety factors</button>
    </div>
    {f && !f.ok && <div class="atools" data-testid="forces-missing">
      <span class="err">{f.message}</span>
      {(f.missing ?? []).map((k) => <label>{VEHICLE_LABEL[k] ?? k}<input class="field num" style={{ width: '70px' }} value={veh[k] ?? ''}
        onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); if (isFinite(x)) { store.set({ forceVehicle: { ...veh, [k]: x } }); void visuals.fetchForces(); } }} /></label>)}
    </div>}
    {strength && f?.ok !== false && <LinkStrength />}
    <div class="ascroll" style={{ display: strength && f?.ok !== false ? 'none' : undefined }}>
      <table class="findings" data-testid="forces-table">
        <thead><tr><th>{CORNER_NAME[active]}: member</th><th style={{ textAlign: 'right' }}>Axial force (N)</th><th /></tr></thead>
        <tbody>{members.map((m) => <tr data-member={m.name}><td>{m.label || m.name}</td><td class="val">{m.axial_N == null ? '-' : (m.axial_N > 0 ? '+' : '') + m.axial_N.toFixed(0)}</td>
          <td class="muted">{forceText(m.axial_N).replace(/^[-+]?\d+ N ?/, '')}</td></tr>)}</tbody>
      </table>
      {f?.ok && <div class="atools muted">Tension positive. Vehicle: mass {fmt(f.vehicle?.mass_kg, 0)} kg, CG height {fmt(f.vehicle?.cg_height_mm, 0)} mm,
        front weight {fmt((f.vehicle?.front_weight_fraction ?? NaN) * 100, 1)} % ({f.vehicle_sources?.mass_kg ?? ''}). Each corner at its current pose.</div>}
    </div>
  </div>;
}

/** Legend of the force ramp over the viewport (N). */
export function ForceLegend() {
  const colourBy = useStore((s) => s.colourBy);
  const f = useStore((s) => s.forces);
  const fc = useStore((s) => s.forceCase);
  if (colourBy !== 'force' || !f?.ok) return null;
  const S = visuals.forceScale();
  return <div class="legend force-legend" data-testid="force-legend">
    <div style={{ fontWeight: 600 }}>Axial force, {fc?.label.toLowerCase()} ({fmt(fc?.ax_g, 2)}, {fmt(fc?.ay_g, 2)}, {fmt(fc?.vertical_g, 2)} g)</div>
    <div class="ramp" style={{ background: forceGradient() }} />
    <div class="ticks num"><span data-testid="legend-min">-{S.toFixed(0)}</span><span>0</span><span data-testid="legend-max">+{S.toFixed(0)}</span></div>
    <div class="ticks"><span>Compression</span><span>N</span><span>Tension</span></div>
    <div class="note">Hover a link for its force</div>
  </div>;
}

export function MeasurePanel() {
  const ms = useStore((s) => s.measurements);
  const mode = useStore((s) => s.measureMode);
  useStore((s) => s.bump); useStore((s) => s.roll); useStore((s) => s.rack); useStore((s) => s.readouts);
  return <div class="apanel" data-testid="measure-panel">
    <div class="atools">
      <div class="seg" role="group" aria-label="Measure">
        {(Object.keys(MEASURE_LABEL) as (keyof typeof MEASURE_LABEL)[]).map((k) => <button class="btn" aria-pressed={mode === k} data-testid={`measure-${k}`}
          onClick={() => visuals.setMeasureMode(mode === k ? null : k)}>{MEASURE_LABEL[k]}</button>)}
      </div>
      <span class="muted">Hardpoints and CAD vertices snap; a measurement follows the car as it moves.</span>
      {ms.length > 0 && <button class="btn" style={{ marginLeft: 'auto' }} onClick={() => store.set({ measurements: [] })}>Clear all</button>}
    </div>
    <div class="ascroll">
      <table class="findings" data-testid="measure-table">
        <thead><tr><th>Measurement</th><th>From</th><th style={{ textAlign: 'right' }}>Value</th><th /></tr></thead>
        <tbody>{ms.map((m) => <tr data-testid="measure-row"><td>{MEASURE_LABEL[m.type]}</td><td>{m.refs.map((r) => visuals.refText(r)).join(', ')}</td>
          <td class="val" data-testid="measure-value">{visuals.valueText(m)}</td>
          <td><button class="iconbtn" aria-label="Remove measurement" onClick={() => visuals.removeMeasurement(m.id)}><Icon name="x" size={13} /></button></td></tr>)}</tbody>
      </table>
      {!ms.length && <div class="empty">{mode ? 'Pick in the 3D view.' : 'Choose a measurement above, then pick in the 3D view.'}</div>}
    </div>
  </div>;
}

export { CORNERS, type Corner };
