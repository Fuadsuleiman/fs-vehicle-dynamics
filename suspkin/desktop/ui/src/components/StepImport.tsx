// Import STEP: a full-window wizard over the workspace. 1 the STEP file (native dialog in the desktop app, a path
// field in a browser), 2 the vehicle frame, the axles and their topology, 3 the hardpoint checklist of every corner
// (proposed by the engine from the exact faces, confirmed or corrected here), 4 the checks, the body of every CAD
// part, then Save, which writes the hardpoint files and the project and opens the car with its CAD parts.
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { store, useStore } from '../store';
import { ask, askPath, files } from '../files';
import { CORNER_LABEL, FAMILY, STEP_FILTERS, fetchStepMesh, stepApi, useWiz, wiz, type FreeSteer, type ImportState, type Row } from '../stepimport';
import { parseStepMesh, StepView, type StepLine, type StepPoint } from '../viewport/stepview';
import { bodyLabel } from './Panels';

const STEPS: { n: 1 | 2 | 3 | 4; label: string }[] = [{ n: 1, label: 'STEP file' }, { n: 2, label: 'Frame and axles' },
  { n: 3, label: 'Hardpoints' }, { n: 4, label: 'Check and save' }];
const CODES = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'];
const UNITS: [string, number, string][] = [['mm', 1, 'millimetres'], ['cm', 10, 'centimetres'], ['m', 1000, 'metres'], ['in', 25.4, 'inches']];
const MODE_LABEL: Record<string, string> = {
  sphere_centre: 'Sphere centre', cylinder_axis_mid: 'Cylinder axis at the mid-plane', cylinder_axis_at: 'Cylinder axis at the click',
  torus_centre: 'Torus centre', cone_apex: 'Cone apex', cone_axis_at: 'Cone axis at the click', circle_centre: 'Circular edge centre',
  vertex: 'Vertex', plane_point: 'Point on the plane', sphere_fit: 'Sphere fit', cylinder_fit: 'Cylinder fit', circle_fit: 'Circle fit',
  typed: 'Typed coordinates', axis_extent: 'Axis of the face at its extent', midpoint: 'Midpoint of two features',
  axis_point: 'On an axis (a point projected onto it)', turn: 'Turned about the kingpin',
};
const SPRING_PATHS: [string, string, any][] = [
  ['pushrod:lower_wishbone', 'Pushrod on the lower wishbone', { rod: 'pushrod', attach: 'lower_wishbone' }],
  ['pushrod:upper_wishbone', 'Pushrod on the upper wishbone', { rod: 'pushrod', attach: 'upper_wishbone' }],
  ['pushrod:upright', 'Pushrod on the upright', { rod: 'pushrod', attach: 'upright' }],
  ['pullrod:upper_wishbone', 'Pullrod on the upper wishbone', { rod: 'pullrod', attach: 'upper_wishbone' }],
  ['pullrod:lower_wishbone', 'Pullrod on the lower wishbone', { rod: 'pullrod', attach: 'lower_wishbone' }],
  ['pullrod:upright', 'Pullrod on the upright', { rod: 'pullrod', attach: 'upright' }],
  ['none:lower_wishbone', 'Direct-acting damper on the lower wishbone', { rod: 'none', damper: 'lower_wishbone' }],
  ['none:upper_wishbone', 'Direct-acting damper on the upper wishbone', { rod: 'none', damper: 'upper_wishbone' }],
  ['none:upright', 'Direct-acting damper on the upright', { rod: 'none', damper: 'upright' }],
];
const pathKey = (t: any) => (t?.rod?.type && t.rod.type !== 'none' ? `${t.rod.type}:${t.rod.attach}` : `none:${t?.damper?.attach ?? 'lower_wishbone'}`);
const n3 = (v: number | null | undefined, d = 3) => (v === null || v === undefined || !isFinite(v) ? '-' : v.toFixed(d));

/** The wizard; shown while ``wiz.open``. */
export function StepImport() {
  const open = useWiz((w) => w.open);
  if (!open) return null;
  return <Wizard />;
}

function Wizard() {
  const w = useWiz((x) => x);
  const prog = useStore((s) => s.progress);
  const st = w.st;
  const root = useRef<HTMLDivElement>(null);
  const canGo = (n: number) => n === 1 || (st.loaded && (n === 2 || !!st.frame?.confirmed));
  useLayoutEffect(() => {
    const back = document.activeElement as HTMLElement | null;
    root.current?.querySelector<HTMLElement>('[data-autofocus], input, button.primary')?.focus();
    return () => { back?.focus?.(); };
  }, []);
  const close = async () => {
    // closing while the file is read cancels it at once (the engine kills its worker; reopening never waits)
    if (wiz.get().reading) { await stepApi.cancel(); stepApi.close(); return; }
    if (st.loaded && !w.done && st.summary && st.summary.confirmed > 0 &&
        !(await ask('Close the STEP import? The confirmed hardpoints stay in the engine until another file is read; save the picks file to keep them.', 'Import STEP'))) return;
    stepApi.close();
  };
  const closeRef = useRef(close);
  closeRef.current = close;
  // Escape wherever the focus is (a button disabled while the engine works drops the focus to the page)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key !== 'Escape' || files.get().pathDialog || !wiz.get().open) return;
      e.stopPropagation();
      if (wiz.get().picking) { wiz.set({ picking: false, preview: null }); return; }
      void closeRef.current();       // while the file is read: cancels it and closes
    };
    window.addEventListener('keydown', onKey, true);
    return () => window.removeEventListener('keydown', onKey, true);
  }, []);
  return <div class="stepwiz" ref={root} role="dialog" aria-modal="true" aria-label="Import STEP" data-testid="step-wizard">
    <div class="sw-head">
      <span class="sw-title"><Icon name="file-import" size={16} />Import STEP</span>
      <div class="ptabs sw-steps" role="tablist" aria-label="Import steps">
        {STEPS.map((s) => <button role="tab" aria-selected={w.step === s.n} disabled={!canGo(s.n)} data-testid={`sw-step-${s.n}`}
          onClick={() => wiz.set({ step: s.n, picking: false, preview: null })}>{s.n} {s.label}</button>)}
      </div>
      <span class="sw-file muted" title={st.path}>{st.path ? st.path.split(/[\\/]/).pop() : ''}</span>
      <button class="iconbtn" aria-label="Close the STEP import" data-testid="sw-close" onClick={() => void close()}><Icon name="x" size={14} /></button>
    </div>
    <div class="sw-body">
      <section class="panel sw-side" aria-label={STEPS[w.step - 1].label}>
        {w.step === 1 && <StepFile />}
        {w.step === 2 && <StepFrame />}
        {w.step === 3 && <StepPoints />}
        {w.step === 4 && <StepSave />}
      </section>
      <View3D />
    </div>
    <div class="sw-foot">
      <span class="sw-status" role="status" data-testid="sw-status">
        {w.busy ? <>{prog ? `${prog.task}: ${Math.round(prog.fraction * 100)} %` : w.busy}{prog && <progress max="1" value={String(prog.fraction)} />}</> : ''}
      </span>
      {w.error && <span class="err sw-err" role="alert" data-testid="sw-error">{w.error}</span>}
      {w.reading && <button class="btn" data-testid="sw-cancel" onClick={() => void stepApi.cancel()}><Icon name="x" size={14} />Cancel</button>}
      <button class="btn" disabled={w.step === 1 || !!w.busy} data-testid="sw-back" onClick={() => wiz.set({ step: (w.step - 1) as any, picking: false, preview: null })}><Icon name="arrow-left" size={14} />Back</button>
      {w.step < 4 && <button class="btn primary" data-testid="sw-next" disabled={!!w.busy || !canGo(w.step + 1) || (w.step === 2 && !st.frame?.confirmed)}
        onClick={() => wiz.set({ step: (w.step + 1) as any, picking: false, preview: null })}>Next<Icon name="arrow-right" size={14} /></button>}
    </div>
  </div>;
}

// ================================================================================================ 1 file
function StepFile() {
  const st = useWiz((w) => w.st);
  const busy = useWiz((w) => w.busy);
  const [path, setPath] = useState(st.path ?? '');
  const declared = st.units?.mm_per_unit ?? 1;
  const unitNow = UNITS.find(([, mm]) => Math.abs(mm / declared - (st.scale ?? 1)) < 1e-9)?.[0] ?? 'custom';
  const s = st.summary;
  const found = st.corners ? Object.values(st.corners).filter((c) => c.found).length : 0;
  return <div class="sw-scroll">
    <p class="muted sw-intro">suspkin reads the STEP file, finds the joints in its exact geometry (ball joints, spherical bearings, rod
      ends, bushes, the rocker's pivot bore, the hub bearing, the rim and tyre) and proposes every hardpoint with the evidence. You
      confirm or correct each one; nothing is taken without you. No naming in CAD is needed.</p>
    <label class="sw-lab">STEP file<span class="pathfield">
      <input class="field" value={path} placeholder="C:\cad\car.step" data-testid="sw-path" data-autofocus
        onInput={(e) => setPath((e.target as HTMLInputElement).value)} onKeyDown={(e) => { if (e.key === 'Enter' && path.trim()) void stepApi.load(path.trim()); }} />
      <button type="button" class="btn" data-testid="sw-browse" aria-label="Browse for the STEP file"
        onClick={async () => { const v = await askPath('Import STEP', 'STEP file (.step, .stp)', path, 'open', STEP_FILTERS); if (v) { setPath(v); void stepApi.load(v); } }}>Browse…</button>
    </span></label>
    <div class="actions"><button class="btn primary" disabled={!path.trim() || !!busy} data-testid="sw-read" onClick={() => void stepApi.load(path.trim())}>Read the file</button></div>
    {st.loaded && <>
      <div class="grid2 sw-grid" data-testid="sw-fileinfo">
        <span class="gc l">Parts</span><span class="gc num">{st.n_parts}</span>
        <span class="gc l">Faces</span><span class="gc num">{st.n_faces}</span>
        <span class="gc l">Unit in the file</span><span class="gc">{st.units?.step_length_unit} ({declared} mm per unit)</span>
        <span class="gc l">Numbers are in</span><span class="gc"><select value={unitNow} data-testid="sw-unit" aria-label="The unit the file's numbers are really in"
          onChange={(e) => { const u = UNITS.find(([k]) => k === (e.target as HTMLSelectElement).value); if (u) void stepApi.scale(u[1] / declared); }}>
          {UNITS.map(([k, , name]) => <option value={k}>{name}{Math.abs(UNITS.find(([kk]) => kk === k)![1] - declared) < 1e-9 ? ' (as the file says)' : ''}</option>)}
          {unitNow === 'custom' && <option value="custom">scale {st.scale}</option>}</select></span>
        <span class="gc l">Found</span><span class="gc" data-testid="sw-found">{found} corner{found === 1 ? '' : 's'}, {s ? s.proposed + s.confirmed : 0} hardpoints
          {s && s.missing ? `, ${s.missing} not found` : ''}{s && s.high ? ` (${s.high} with high confidence)` : ''}</span>
      </div>
      {st.unit_hint && !st.unit_hint.ok && <div class="sw-note warn" role="alert"><Icon name="alert-triangle" size={15} class="sev-warning" />
        <span>{st.unit_hint.message}.{st.unit_hint.suggest_scale !== 1 && <> <button class="btn tbtn" onClick={() => void stepApi.scale(st.unit_hint!.suggest_scale)}>Use that unit</button></>}</span></div>}
      {(st.warnings ?? []).map((m) => <div class="sw-note warn"><Icon name="alert-triangle" size={15} class="sev-warning" /><span>{m}</span></div>)}
      {(st.notes ?? []).map((m) => <div class="sw-note"><Icon name="info-circle" size={15} /><span>{m}</span></div>)}
      {!st.frame && <div class="sw-note warn"><Icon name="alert-triangle" size={15} class="sev-warning" /><span>The vehicle frame could not be proposed: set forward and up by hand in the next step.</span></div>}
    </>}
  </div>;
}

// ================================================================================================ 2 frame
function StepFrame() {
  const st = useWiz((w) => w.st);
  const fr = st.frame;
  const [lr, setLr] = useState<{ front: string; rear: string }>({ front: st.loaded_radius?.front ? String(st.loaded_radius.front) : '',
    rear: st.loaded_radius?.rear ? String(st.loaded_radius.rear) : '' });
  const conf = fr?.confidence;
  const radius = () => ({ front: lr.front.trim() ? Number(lr.front) : undefined, rear: lr.rear.trim() ? Number(lr.rear) : undefined });
  const setCodes = (fwd: string, up: string) => { if (fwd && up && fwd[1] !== up[1]) void stepApi.frame({ forward: fwd, up }); };
  // no frame proposed: both axes are chosen here, each select keeps the other's current choice
  const [pick, setPick] = useState<{ fwd: string; up: string }>({ fwd: '', up: '' });
  const [centre, setCentre] = useState(st.centre !== null && st.centre !== undefined ? String(st.centre) : '');
  const snapped = fr && fr.forward_code && fr.angle_to_codes_deg > 0 ? fr.angle_to_codes_deg : 0;
  const fc = st.frame_change;
  return <div class="sw-scroll">
    <div class="subhead">Vehicle frame</div>
    <p class="muted small">Forward, left and up of the car in the STEP file's axes, proposed from the wheels: lateral from the left and right
      wheel centres, forward from the axles, up from where the parts reach. Check the triad in the view.</p>
    {fr ? <>
      <div class="sw-axes">
        <label>Forward<select value={fr.forward_code ?? ''} data-testid="sw-forward" onChange={(e) => setCodes((e.target as HTMLSelectElement).value, fr.up_code ?? '+Z')}>
          {!fr.forward_code && <option value="">not along an axis</option>}{CODES.map((c) => <option value={c}>{c}</option>)}</select></label>
        <label>Up<select value={fr.up_code ?? ''} data-testid="sw-up" onChange={(e) => setCodes(fr.forward_code ?? '+X', (e.target as HTMLSelectElement).value)}>
          {!fr.up_code && <option value="">not along an axis</option>}{CODES.map((c) => <option value={c}>{c}</option>)}</select></label>
        <span class="muted small">Left follows: up × forward</span>
      </div>
      <div class="actions">
        <button class="btn" data-testid="sw-swap" onClick={() => void stepApi.frame({ swap_front: true })}><Icon name="switch-horizontal" size={14} />Swap front and rear</button>
        <button class="btn" data-testid="sw-flip" onClick={() => void stepApi.frame({ flip_up: true })}><Icon name="switch-vertical" size={14} />Flip up and down</button>
      </div>
      <ul class="sw-ev">
        <li><b>{fr.source === 'user' ? 'Set by you' : `Proposed, ${conf} confidence`}</b></li>
        {fr.evidence.map((e) => <li>{e}</li>)}
        {!fr.forward_code && <li>The car is {n3(fr.angle_to_codes_deg, 3)} deg off the CAD axes: the frame is kept as a rotation.</li>}
        {snapped > 0 && <li data-testid="sw-snapped">Snapped to the CAD axes: the wheels are {snapped < 0.001 ? snapped.toExponential(1) : n3(snapped, 3)} deg off them.</li>}
      </ul>
    </> : <div class="sw-axes">
      <label>Forward<select data-testid="sw-forward" value={pick.fwd} onChange={(e) => { const v = (e.target as HTMLSelectElement).value; setPick({ ...pick, fwd: v }); setCodes(v, pick.up); }}><option value="">choose</option>{CODES.map((c) => <option value={c}>{c}</option>)}</select></label>
      <label>Up<select data-testid="sw-up" value={pick.up} onChange={(e) => { const v = (e.target as HTMLSelectElement).value; setPick({ ...pick, up: v }); setCodes(pick.fwd, v); }}><option value="">choose</option>{CODES.map((c) => <option value={c}>{c}</option>)}</select></label>
      {pick.fwd && pick.up && pick.fwd[1] === pick.up[1] && <span class="vwarn small">Forward and up must be different axes</span>}
    </div>}
    {fc && <div class="sw-note warn" data-testid="sw-frame-change"><Icon name="alert-triangle" size={15} class="sev-warning" /><span>Frame changed: {fc.moved.length + fc.reset.length} picked
      point{fc.moved.length + fc.reset.length === 1 ? '' : 's'} re-checked. {fc.moved.length ? `Moved to the corner and name they now have: ${fc.moved.join(', ')}.` : ''}
      {fc.reset.length ? ` Reset, pick again: ${fc.reset.join(', ')}.` : ''}</span></div>}
    <div class="subhead">Wheels</div>
    <table class="cmptab sw-wheels" data-testid="sw-wheels"><thead><tr><th>Corner</th><th class="num">x</th><th class="num">y</th><th class="num">z</th><th>Tyre in the CAD</th></tr></thead>
      <tbody>{(st.wheels ?? []).map((wh) => { const c = st.corners?.[wh.corner ?? '']; const wc = c?.rows.find((r) => r.key === 'WC'); const v = wc?.vehicle;
        return <tr><td>{wh.corner ? CORNER_LABEL[wh.corner] : '-'}</td><td class="num">{n3(v?.[0], 1)}</td><td class="num">{n3(v?.[1], 1)}</td><td class="num">{n3(v?.[2], 1)}</td>
          <td>{wh.tyre_radius_mm ? `${wh.tyre_radius_mm.toFixed(1)} mm radius` : 'none'}</td></tr>; })}</tbody></table>
    <div class="subhead">Loaded radius</div>
    <p class="muted small">The static loaded radius puts the ground plane (the origin is on the ground, the centre plane and the front axle line).
      A tyre in the CAD is usually drawn unloaded.</p>
    <div class="sw-axes">
      {(['front', 'rear'] as const).map((ax) => <label>{ax === 'front' ? 'Front' : 'Rear'}<input class="field num" size={7} value={lr[ax]} data-testid={`sw-lr-${ax}`}
        placeholder={st.tyre_radius?.[ax] ? st.tyre_radius[ax]!.toFixed(0) : 'mm'} onInput={(e) => setLr({ ...lr, [ax]: (e.target as HTMLInputElement).value })}
        onChange={() => void stepApi.frame({ loaded_radius: radius() })} /> mm</label>)}
    </div>
    {st.loaded && !st.centre_from_wheels && <>
      <div class="subhead">Centre plane</div>
      <p class="muted small">The centre plane is not between two front wheel centres (one side only, or a wheel not found): give its
        lateral coordinate, in mm along the vehicle's left axis in the STEP file's frame.</p>
      <div class="sw-axes"><label>Lateral<input class="field num" size={9} value={centre} data-testid="sw-centre" placeholder="mm"
        onInput={(e) => setCentre((e.target as HTMLInputElement).value)}
        onChange={() => { if (centre.trim() && isFinite(Number(centre))) void stepApi.frame({ centre: Number(centre) }); }} /> mm</label>
        <span class="muted small">{st.origin_note}</span></div>
    </>}
    {Object.entries(st.free_steer ?? {}).map(([ax, fs]) => <FreeUprights key={ax} ax={ax} fs={fs} />)}
    <div class="subhead">Axles</div>
    {(['front', 'rear'] as const).map((ax) => { const t = st.topology?.[ax]; const tp = st.topology_proposed?.[ax];
      if (!t) return <div class="sw-note warn" data-testid={`sw-noaxle-${ax}`}><Icon name="alert-triangle" size={15} class="sev-warning" /><span>No {ax} axle found in the STEP file.
        Add it to pick or type its hardpoints (its wheel centre too: a typed front wheel centre puts the origin).{' '}
        <button class="btn tbtn" data-testid={`sw-add-axle-${ax}`} onClick={() => void stepApi.topology({ axle: ax, rod: 'pushrod', steering: ax === 'front' ? 'rack' : 'fixed_toe_link' })}>Add the {ax} axle</button></span></div>;
      return <div class="sw-axle" data-testid={`sw-axle-${ax}`}>
        <b>{ax === 'front' ? 'Front' : 'Rear'}</b>
        <label>Spring path<select value={pathKey(t)} data-testid={`sw-spring-${ax}`} onChange={(e) => { const v = SPRING_PATHS.find(([k]) => k === (e.target as HTMLSelectElement).value); if (v) void stepApi.topology({ axle: ax, ...v[2] }); }}>
          {SPRING_PATHS.map(([k, lab]) => <option value={k}>{lab}{tp && pathKey(tp) === k ? ' (found)' : ''}</option>)}</select></label>
        <label>Steering<select value={t.steering?.type} data-testid={`sw-steer-${ax}`} onChange={(e) => void stepApi.topology({ axle: ax, steering: (e.target as HTMLSelectElement).value })}>
          <option value="rack">Rack{tp?.steering?.type === 'rack' ? ' (found)' : ''}</option><option value="fixed_toe_link">Fixed toe link{tp?.steering?.type === 'fixed_toe_link' ? ' (found)' : ''}</option></select></label>
      </div>; })}
    <div class="actions">
      {fr?.confirmed ? <span class="sw-ok" data-testid="sw-frame-ok"><Icon name="circle-check" size={15} class="sev-ok" />Frame confirmed</span>
        : <button class="btn primary" data-testid="sw-frame-confirm" disabled={!fr}
          onClick={() => void stepApi.frame({ loaded_radius: radius(), confirm: true })}>Confirm the frame</button>}
    </div>
  </div>;
}

/** Uprights the CAD leaves free to steer (no tie rod or toe link holds them): the toe their points are turned to. */
function FreeUprights(p: { ax: string; fs: FreeSteer }) {
  const { ax, fs } = p;
  const keep = fs.target_toe_deg === null;
  const used = fs.target_toe_deg ?? fs.default_toe_deg;
  const [toe, setToe] = useState(used.toFixed(2));
  useEffect(() => { setToe(used.toFixed(2)); }, [used]);
  const apply = (v: number | null | 'auto') => void stepApi.frame({ toe: { [ax]: v } });
  const name = ax === 'front' ? 'Front' : 'Rear';
  const deg = (v: number) => `${v >= 0 ? '+' : ''}${v.toFixed(2)} deg`;
  const both = fs.free.length === 2;
  return <div class="sw-free" data-testid={`sw-free-${ax}`}>
    <div class="subhead">{name} {both ? 'uprights' : 'upright'} free to steer</div>
    <p class="muted small">No tie rod or toe link holds {both ? 'them' : `the ${CORNER_LABEL[fs.free[0]]?.toLowerCase() ?? fs.free[0]} one`} in
      the CAD: {Object.entries(fs.corners).map(([c, v]) => `${CORNER_LABEL[c] ?? c} ${deg(v.cad_toe_deg)}`).join(', ')} toe (toe-in positive).{' '}
      {fs.turned ? (both ? `They sit steered ${fs.steer_deg.toFixed(2)} deg the same way.` : `It sits turned ${fs.steer_deg.toFixed(2)} deg against the other side.`)
        : (both ? 'They are mirror images (not steered).' : 'It sits as the other side\'s mirror image.')}{' '}
      {both ? 'Un-steering removes the common turn and keeps the static toe' : 'By default it is turned to the other side\'s toe'} ({deg(fs.default_toe_deg)}).
      The points of a free upright are at most medium; the CAD position stays an alternative.</p>
    <div class="sw-axes">
      <label>Toe<input class="field num" size={6} value={toe} disabled={keep} data-testid={`sw-toe-${ax}`} aria-label={`${name} toe, deg, toe-in positive`}
        onInput={(e) => setToe((e.target as HTMLInputElement).value)}
        onChange={() => { if (toe.trim() && isFinite(Number(toe))) apply(Number(toe)); }} /> deg, toe-in positive</label>
      <label class="chk"><input type="checkbox" checked={keep} data-testid={`sw-toe-keep-${ax}`}
        onChange={(e) => apply((e.target as HTMLInputElement).checked ? null : 'auto')} />Keep the CAD position</label>
      <button class="btn tbtn" data-testid={`sw-toe-default-${ax}`} disabled={keep || Math.abs(used - fs.default_toe_deg) < 1e-9}
        onClick={() => apply('auto')}>Use the default</button>
    </div>
  </div>;
}

// ================================================================================================ 3 hardpoints
function statusWord(r: Row) {
  if (r.status === 'confirmed') return r.source === 'typed' ? 'Typed' : r.pick_status === 'fit' ? 'Fit' : 'Confirmed';
  if (r.status === 'proposed') return r.suggested ? 'Suggested' : 'Proposed';
  return 'Missing';
}

function StatusIcon(p: { r: Row }) {
  const r = p.r;
  if (r.status === 'confirmed') return <Icon name={r.pick_status === 'fit' || r.source === 'typed' ? 'alert-triangle' : 'circle-check'} size={14} class={r.pick_status === 'fit' || r.source === 'typed' ? 'sev-warning' : 'sev-ok'} />;
  if (r.status === 'proposed') return <Icon name="circle-dashed" size={14} />;
  return <Icon name="circle-x" size={14} class="sev-critical" />;
}

function StepPoints() {
  const w = useWiz((x) => x);
  const st = w.st;
  const corners = Object.keys(st.corners ?? {});
  const cs = st.corners?.[w.corner];
  const tbl = useRef<HTMLTableSectionElement>(null);
  const rows = cs?.rows ?? [];
  const sel = rows.find((r) => r.key === w.key) ?? null;
  const move = (d: number) => {
    const i = rows.findIndex((r) => r.key === w.key);
    const n = rows[Math.max(0, Math.min(rows.length - 1, (i < 0 ? -1 : i) + d))];
    if (n) { wiz.set({ key: n.key, picking: false, preview: null }); setTimeout(() => tbl.current?.querySelector<HTMLElement>(`[data-key="${n.key}"]`)?.focus(), 0); }
  };
  const onKey = (e: KeyboardEvent) => {
    if (e.key === 'ArrowDown') { e.preventDefault(); move(1); } else if (e.key === 'ArrowUp') { e.preventDefault(); move(-1); }
    else if (e.key === 'Enter' && sel && sel.status === 'proposed') { e.preventDefault(); void stepApi.confirm({ corner: w.corner, keys: [sel.key] }).then(() => move(1)); }
  };

  const high = rows.filter((r) => r.status === 'proposed' && r.confidence === 'high' && r.choice < 0).length;
  const allHigh = st.summary?.high ?? 0;
  // what the CAD does not hold: every missing point is asked for (picked or typed), suggested ones are checked
  const missing = corners.flatMap((c) => (st.corners![c].rows.filter((r) => r.status === 'missing').map((r) => [c, r.key] as const)));
  const suggested = corners.flatMap((c) => (st.corners![c].rows.filter((r) => r.status === 'proposed' && r.suggested).map((r) => [c, r.key] as const)));
  const byCorner = (xs: readonly (readonly [string, string])[]) => corners.filter((c) => xs.some(([k]) => k === c))
    .map((c) => `${c} ${xs.filter(([k]) => k === c).map(([, key]) => key).join(', ')}`).join('; ');
  const goTo = (c: string, key: string) => wiz.set({ corner: c, key, picking: false, preview: null });
  return <div class="sw-points">
    <div class="ptabs sw-corners" role="tablist" aria-label="Corners">
      {corners.map((c) => { const k = st.corners![c]; const d = k.rows.filter((r) => r.status === 'confirmed').length;
        return <button role="tab" aria-selected={w.corner === c} data-testid={`sw-corner-${c}`} onClick={() => wiz.set({ corner: c, key: null, picking: false, preview: null })}>
          {c} <span class="muted small">&nbsp;{d}/{k.rows.length}</span></button>; })}
    </div>
    <div class="atools">
      <button class="btn primary" disabled={!allHigh || !!w.busy} data-testid="sw-confirm-high" title="Confirm every proposal with high confidence, in every corner"
        onClick={() => void stepApi.confirm({ all_high: true })}><Icon name="checks" size={14} />Confirm all high-confidence ({allHigh})</button>
      <span class="muted small" data-testid="sw-progress">{st.summary?.confirmed ?? 0} of {(st.summary?.confirmed ?? 0) + (st.summary?.proposed ?? 0) + (st.summary?.missing ?? 0)} confirmed</span>
      {high > 0 && high !== allHigh && <button class="btn" onClick={() => void stepApi.confirm({ corner: w.corner, all_high: true })}>This corner ({high})</button>}
    </div>
    {cs && !cs.exported && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>The right side is used for the symmetry check only: the hardpoint files
      describe each axle's left corner, mirrored to the right.<label class="chk"><input type="checkbox" checked={st.use_right} onChange={(e) => void stepApi.right((e.target as HTMLInputElement).checked)} />Check the symmetry</label></span></div>}
    {st.frame_change && st.frame_change.reset.length > 0 && <div class="sw-note warn small"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>Frame changed:
      pick again {st.frame_change.reset.join(', ')}</span></div>}
    {cs && !cs.found && <div class="sw-note warn"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>This corner was not found in the STEP file.</span></div>}
    {missing.length > 0 && <div class="sw-note warn small" data-testid="sw-missing"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>Not in the
      CAD: {byCorner(missing)}. Give each one: pick its face in the view or enter its coordinates.{' '}
      <button class="btn tbtn" data-testid="sw-missing-next" onClick={() => goTo(missing[0][0], missing[0][1])}>Go to {missing[0][0]} {missing[0][1]}</button></span></div>}
    {suggested.length > 0 && <div class="sw-note small" data-testid="sw-suggested"><Icon name="info-circle" size={14} /><span>Suggested from the other
      side (a member the CAD holds on one side only): {byCorner(suggested)}. Check each one before you confirm it.</span></div>}
    <div class="sw-table" onKeyDown={onKey}>
      <table class="cmptab sw-rows" data-testid="sw-rows" aria-label={`Hardpoints of the ${CORNER_LABEL[w.corner] ?? w.corner} corner`}>
        <thead><tr><th>Status</th><th>Point</th><th>Confidence</th><th class="num">x</th><th class="num">y</th><th class="num">z</th></tr></thead>
        <tbody ref={tbl}>{rows.map((r) => <tr class={r.key === w.key ? 'sel' : ''} tabIndex={0} data-key={r.key} data-testid={`sw-row-${r.key}`}
          aria-selected={r.key === w.key} onClick={() => wiz.set({ key: r.key, picking: false, preview: null })} onFocus={() => { if (wiz.get().key !== r.key) wiz.set({ key: r.key, picking: false, preview: null }); }}>
          <td class="st"><StatusIcon r={r} /><span>{statusWord(r)}</span></td>
          <td title={r.description}><b>{r.key}</b>{r.alias ? <span class="muted"> {r.alias}</span> : null}</td>
          <td class={r.confidence === 'high' ? '' : r.confidence ? 'vwarn' : ''}>{r.confidence ?? '-'}</td>
          <td class="num">{n3(r.vehicle?.[0], 2)}</td><td class="num">{n3(r.vehicle?.[1], 2)}</td><td class="num">{n3(r.vehicle?.[2], 2)}</td>
        </tr>)}</tbody>
      </table>
    </div>
    {sel ? <PointDetail r={sel} corner={w.corner} /> : <div class="sw-detail muted">Select a hardpoint to see its evidence and alternatives, or to pick it on another face.
      Arrow keys move through the list; Enter confirms.</div>}
    {cs && cs.notes.length > 0 && <div class="sw-notes small muted">{cs.notes.map((n) => <div>{n}</div>)}</div>}
  </div>;
}

function PointDetail(p: { r: Row; corner: string }) {
  const { r, corner } = p;
  const picking = useWiz((w) => w.picking);
  const preview = useWiz((w) => w.preview);
  const busy = useWiz((w) => w.busy);
  const [xyz, setXyz] = useState<string[] | null>(null);
  const [alias, setAlias] = useState(r.alias);
  const [fit, setFit] = useState(false);
  useEffect(() => { setAlias(r.alias); setXyz(null); setFit(false); }, [r.key, corner]);
  return <div class="sw-detail" data-testid="sw-detail">
    <div class="sw-dhead"><b>{r.key}</b><span class="muted">{r.description}</span></div>
    {r.status === 'missing' && <div class="sw-note warn small" data-testid="sw-ask"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>{r.reason}.
      Pick it on a face in the view, or enter its coordinates (mm, the STEP file's frame).</span></div>}
    {r.suggested && r.status !== 'missing' && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>Suggested, not found in the CAD on this
      side: {r.reason}. Check it, pick it or enter it.</span></div>}
    {r.relocated && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>{/^frame changed/.test(r.relocated) ? `${r.relocated[0].toUpperCase()}${r.relocated.slice(1)}: the point is kept where it was picked`
      : `Revised STEP file: ${r.relocated}${r.reason ? `. ${r.reason}` : ''}`}</span></div>}
    {r.point && <div class="small">CAD {r.point.map((v) => v.toFixed(3)).join(', ')} mm{r.mode ? `, ${MODE_LABEL[r.mode] ?? r.mode}` : ''}{r.exact ? ', exact' : r.pick_status === 'fit' ? ', a least-squares fit' : r.source === 'typed' ? ', typed' : ''}</div>}
    {r.evidence.length > 0 && <ul class="sw-ev small">{r.evidence.map((e) => <li>{e}</li>)}</ul>}
    <div class="actions">
      {r.status === 'proposed' && <button class="btn primary" data-testid="sw-confirm" disabled={!!busy} onClick={() => void stepApi.confirm({ corner, keys: [r.key] })}><Icon name="check" size={14} />Confirm</button>}
      {r.status === 'confirmed' && <button class="btn" data-testid="sw-undo" disabled={!!busy} onClick={() => void stepApi.unconfirm(corner, r.key)}><Icon name="arrow-back-up" size={14} />Undo</button>}
      <button class="btn" aria-pressed={picking} data-testid="sw-pick" onClick={() => wiz.set({ picking: !picking, preview: null })}><Icon name="hand-click" size={14} />Pick a face</button>
      <button class="btn" aria-pressed={!!xyz} data-testid="sw-type" onClick={() => setXyz(xyz ? null : (r.point ?? [0, 0, 0]).map((v) => v.toFixed(3)))}><Icon name="pencil" size={14} />Enter coordinates</button>
    </div>
    {picking && <div class="sw-pickbox" data-testid="sw-pickbox">
      {!preview ? <div class="muted small">Click the face that carries {r.key} in the view (a sphere, bush, bore or edge). The point is snapped to the exact face.</div> : <>
        <div class="small"><b>{preview.part}</b>, {preview.surface} face</div>
        {preview.results.map((res) => <div class="sw-snap">
          <span>{MODE_LABEL[res.mode] ?? res.mode}{res.end ? ` (${res.end})` : ''}</span>
          {res.point ? <span class="num small">{res.point.map((v) => v.toFixed(3)).join(', ')}{res.status === 'fit' ? `, RMS ${n3(res.residual_rms_mm, 4)} mm` : ''}</span>
            : <span class="small vwarn">{res.message}</span>}
          {res.point && <button class="btn tbtn" data-testid={`sw-use-${res.mode}`} disabled={res.status === 'fit' && !fit}
            onClick={() => void stepApi.assign(corner, r.key, preview.face, preview.hit, res.mode, res.end, res.status === 'fit')}>Use</button>}
        </div>)}
        {preview.results.some((x) => x.status === 'fit') && <label class="chk small"><input type="checkbox" checked={fit} onChange={(e) => setFit((e.target as HTMLInputElement).checked)} />
          Accept a fit (labelled fit in the files, not exact)</label>}
      </>}
    </div>}
    {xyz && <div class="sw-xyz">
      {['x', 'y', 'z'].map((a, i) => <label>{a}<input class="field num" size={9} value={xyz[i]} data-testid={`sw-xyz-${a}`} onInput={(e) => { const n = [...xyz]; n[i] = (e.target as HTMLInputElement).value; setXyz(n); }} /></label>)}
      <span class="muted small">mm, STEP frame</span>
      <button class="btn" data-testid="sw-xyz-apply" disabled={xyz.some((v) => !isFinite(Number(v)) || v.trim() === '')} onClick={() => { void stepApi.coords(corner, r.key, xyz.map(Number)); setXyz(null); }}>Apply</button>
    </div>}
    {r.alternatives.length > 0 && <>
      <div class="subhead small">Alternatives</div>
      <ul class="sw-alts">{[{ point: null as any, evidence: ['the detected proposal'], confidence: '', part: null, mode: '' }, ...r.alternatives].map((a, i) => i === 0 && r.choice < 0 ? null :
        <li><button class="btn tbtn" data-testid={`sw-alt-${i - 1}`} aria-pressed={r.choice === i - 1} onClick={() => void stepApi.choose(corner, r.key, i - 1)}>Use</button>
          <span class="small">{a.evidence[0]}{a.point ? ` (${a.point.map((v: number) => v.toFixed(1)).join(', ')})` : ''}</span></li>)}</ul>
    </>}
    <label class="sw-alias small">Your name<input class="field" value={alias} maxLength={80} data-testid="sw-alias" placeholder={r.key}
      onInput={(e) => setAlias((e.target as HTMLInputElement).value)} onChange={() => void stepApi.alias(corner, r.key, alias)} /></label>
  </div>;
}

// ================================================================================================ 4 check and save
function StepSave() {
  const w = useWiz((x) => x);
  const v = w.validation;
  const parts = w.parts;
  const [pattern, setPattern] = useState('');
  const [bulk, setBulk] = useState('chassis');
  const [filter, setFilter] = useState('');
  useEffect(() => { void stepApi.validate().then(() => stepApi.parts()); }, []);
  // grouped by body (each member's parts together), then by name
  const shown = useMemo(() => (parts ?? []).filter((p) => !filter || p.display.toLowerCase().includes(filter.toLowerCase()) || (p.body ?? '').toLowerCase().includes(filter.toLowerCase()))
    .sort((a, b) => (a.body ?? '~').localeCompare(b.body ?? '~') || a.display.localeCompare(b.display)), [parts, filter]);
  const save = async () => {
    const stem = (w.st.path ?? 'car').split(/[\\/]/).pop()!.replace(/\.(step|stp)$/i, '');
    const p = await askPath('Save the imported car', 'Project file (the front and rear hardpoint files and the picks file are written beside it)', `${stem}.yaml`, 'save');
    if (!p) return;
    try {
      let out: any;
      try { out = await stepApi.exportOpen(p); } catch (e: any) {
        if (!/already exist/.test(e.message) || !(await ask(e.message, 'Save the imported car'))) throw e;
        out = await stepApi.exportOpen(p, true);
      }
      const { kin } = await import('../kin');
      await kin.reload();
      const { rememberProject } = await import('../welcome');
      rememberProject({ path: out.path }, store.get().model!);
      store.set({ start: false, openDialog: false, tab: 'kinematics', message: `Imported ${out.path.split(/[\\/]/).pop()}: ${out.written.length} files written` });
      stepApi.close();
    } catch (e: any) { wiz.set({ error: e.message || String(e) }); }
  };
  const savePicks = async () => {
    const p = await askPath('Save the picks file', 'Picks file (your confirmed hardpoints, for a revised STEP file)', 'car.picks.yaml', 'save');
    if (!p) return;
    try {
      let out: any;
      try { out = await stepApi.savePicks(p); } catch (e: any) {
        if (!/already exist/.test(e.message) || !(await ask(e.message, 'Save the picks file'))) throw e;
        out = await stepApi.savePicks(p, true);
      }
      store.set({ message: `Picks saved: ${String(out.path).split(/[\\/]/).pop()}` });
    } catch (e: any) { wiz.set({ error: e.message || String(e) }); }
  };
  const sel = new Set(w.partSel);
  return <div class="sw-scroll">
    <div class="subhead">Checks</div>
    {!v ? (w.busy ? <div class="muted">Running the checks…</div>
      : <div data-testid="sw-validation-failed"><div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>The checks did not finish{w.error ? `: ${w.error}` : ''}</span></div>
        <div class="actions"><button class="btn" data-testid="sw-validate-retry" onClick={() => void stepApi.validate().then(() => stepApi.parts())}><Icon name="refresh" size={14} />Run the checks again</button></div></div>)
      : <div data-testid="sw-validation">
      {v.ok ? <div class="sw-ok"><Icon name="circle-check" size={15} class="sev-ok" />Every check passed: the corners assemble and move through bump and steer</div>
        : <div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>{v.errors.length} problem{v.errors.length === 1 ? '' : 's'} to fix before saving</span></div>}
      <ul class="sw-ev small">{v.errors.map((e: string) => <li class="vcrit">{e}</li>)}{v.warnings.map((e: string) => <li class="vwarn">{e}</li>)}</ul>
      {Object.entries<any>(v.axles ?? {}).map(([ax, a]) => <div class="small sw-axcheck">
        <b>{ax === 'front' ? 'Front' : 'Rear'}</b> {a.kinematics?.bump_ok ?? ''}{a.kinematics?.rack_ok ? `; ${a.kinematics.rack_ok}` : ''}
        {a.kinematics?.mobility ? `; mobility ${a.kinematics.mobility.numerical} (Grübler ${a.kinematics.mobility.grubler.mobility})` : ''}
        {a.kinematics?.design ? `; camber ${n3(a.kinematics.design.camber_deg, 2)} deg, toe ${n3(a.kinematics.design.toe_deg, 2)} deg at design` : ''}</div>)}
      <div class="actions"><button class="btn" onClick={() => void stepApi.validate()}><Icon name="refresh" size={14} />Run the checks again</button></div>
    </div>}
    <div class="subhead">CAD parts and their bodies</div>
    <p class="muted small">Each part follows the body that carries its features in bump and steer. Change one, the selected ones, or every part
      whose name matches a pattern; the assignment is saved in the project.</p>
    <div class="atools sw-bulk">
      <input class="field" size={14} value={filter} placeholder="Filter" aria-label="Filter the parts" onInput={(e) => setFilter((e.target as HTMLInputElement).value)} />
      <select value={bulk} aria-label="Body for the selected parts" data-testid="sw-bulk-body" onChange={(e) => setBulk((e.target as HTMLSelectElement).value)}>
        {w.bodies.map((b) => <option value={b}>{bodyLabel(b)}</option>)}</select>
      <button class="btn" disabled={!sel.size} data-testid="sw-bulk-apply" onClick={() => { void stepApi.parts({ changes: Object.fromEntries([...sel].map((i) => [i, bulk])) }); wiz.set({ partSel: [] }); }}>Assign selected ({sel.size})</button>
      <input class="field" size={12} value={pattern} placeholder="Name pattern, e.g. *bolt*" aria-label="Part name pattern" data-testid="sw-pattern" onInput={(e) => setPattern((e.target as HTMLInputElement).value)} />
      <button class="btn" disabled={!pattern.trim()} data-testid="sw-pattern-apply" onClick={() => void stepApi.parts({ pattern: pattern.trim(), body: bulk })}>Assign matching</button>
    </div>
    <div class="sw-table parts">
      <table class="cmptab" data-testid="sw-parts"><thead><tr><th><input type="checkbox" aria-label="Select every part shown" checked={!!shown.length && shown.every((p) => sel.has(p.index))}
        onChange={(e) => wiz.set({ partSel: (e.target as HTMLInputElement).checked ? shown.map((p) => p.index) : [] })} /></th><th>Part</th><th>Body</th><th>Why</th></tr></thead>
        <tbody>{shown.map((p) => <tr class={sel.has(p.index) ? 'sel' : ''} data-testid="sw-part">
          <td><input type="checkbox" checked={sel.has(p.index)} aria-label={`Select ${p.display}`} onChange={(e) => { const n = new Set(sel); if ((e.target as HTMLInputElement).checked) n.add(p.index); else n.delete(p.index); wiz.set({ partSel: [...n] }); }} /></td>
          <td title={p.path}>{p.display}</td>
          <td><select class="tsel" value={p.body ?? ''} aria-label={`Body of ${p.display}`} onChange={(e) => void stepApi.parts({ changes: { [p.index]: (e.target as HTMLSelectElement).value || null } })}>
            {!p.body && <option value="">nearest hardpoint (on loading)</option>}{w.bodies.map((b) => <option value={b}>{bodyLabel(b)}</option>)}</select></td>
          <td class="small muted">{p.changed ? 'changed by you' : p.proposal?.reason ?? 'no hardpoint feature: placed by the nearest hardpoint when the car opens (chassis when none)'}</td>
        </tr>)}</tbody></table>
    </div>
    <div class="actions sw-save">
      <button class="btn" data-testid="sw-save-picks" onClick={() => void savePicks()}>Save picks…</button>
      <button class="btn" data-testid="sw-load-picks" onClick={async () => { const p = await askPath('Load a picks file', 'Picks file of this car', '', 'open'); if (p) void stepApi.loadPicks(p); }}>Load picks…</button>
      <button class="btn primary" data-testid="sw-save" disabled={!v?.ok || !!w.busy} onClick={() => void save()}><Icon name="device-floppy" size={14} />Save hardpoints and project…</button>
    </div>
  </div>;
}

// ================================================================================================ 3D view
function View3D() {
  const host = useRef<HTMLDivElement>(null);
  const vp = useRef<StepView | null>(null);
  const w = useWiz((x) => x);
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  const nav = useStore((s) => s.nav);
  const [dim, setDim] = useState(true);
  const [alone, setAlone] = useState(false);
  const [err, setErr] = useState('');
  useEffect(() => {
    const v = new StepView(host.current!);
    vp.current = v;
    (window as any).__stepvp = v;
    v.onPick = (face, hit) => {
      const s = wiz.get();
      if (s.picking && s.key) void stepApi.snap(face, hit);
      else if (s.step === 3) {
        // a click selects the hardpoint whose feature is on that face, if any
        const rows = s.st.corners?.[s.corner]?.rows ?? [];
        const r = rows.find((x) => x.faces.includes(face));
        if (r) wiz.set({ key: r.key });
      }
    };
    return () => { v.dispose(); vp.current = null; };
  }, []);
  useEffect(() => { if (vp.current) vp.current.nav = nav; }, [nav]);
  useEffect(() => {
    if (!w.st.loaded || !vp.current) return;
    setErr('');
    fetchStepMesh().then((b) => { vp.current?.setMesh(parseStepMesh(b)); sync(); }).catch((e) => setErr(e.message));
  }, [w.meshVersion, w.st.loaded && w.st.sha256]);
  const sync = () => {
    const v = vp.current;
    const s = wiz.get();
    if (!v || !v.data) return;
    const st = s.st;
    const fr = st.frame;
    v.setFrame(fr?.forward ?? null, fr?.up ?? null, s.step === 2 ? st.origin ?? null : null);
    const pts: StepPoint[] = [];
    const lines: StepLine[] = [];
    const corners = st.corners ?? {};
    let faces: number[] = [], parts: number[] = [];
    if (s.step === 2) {
      for (const wh of st.wheels ?? []) pts.push({ id: `w${wh.id}`, xyz: wh.centre as any, label: wh.corner ?? `wheel ${wh.id + 1}`, family: 'wheel', state: 'confirmed' });
    } else if (s.step >= 3) {
      for (const [c, cs] of Object.entries(corners)) {
        const P: Record<string, Row> = Object.fromEntries(cs.rows.map((r) => [r.key, r]));
        const mine = c === s.corner;
        for (const r of cs.rows) {
          if (!r.point) continue;
          const isSel = mine && r.key === s.key;
          pts.push({ id: `${c}.${r.key}`, xyz: r.point as any, label: isSel ? (r.alias || r.key) : '', family: FAMILY[r.key] ?? 'rod',
            state: isSel ? 'selected' : r.status === 'confirmed' ? 'confirmed' : 'proposed' });
        }
        for (const [a, b] of cs.links) {
          const A = P[a], B = P[b];
          if (A?.point && B?.point) lines.push({ a: A.point as any, b: B.point as any, family: FAMILY[a] === 'wheel' ? FAMILY[b] ?? 'rod' : FAMILY[a] ?? 'rod',
            confirmed: A.status === 'confirmed' && B.status === 'confirmed' });
        }
      }
      const sel = corners[s.corner]?.rows.find((r) => r.key === s.key);
      if (sel && s.step === 3) { faces = sel.faces; if (sel.instance !== null) parts = [sel.instance]; }
      if (s.preview) { faces = [s.preview.face]; for (const r of s.preview.results) if (r.point) pts.push({ id: `pv.${r.mode}`, xyz: r.point as any, label: '', family: 'rod', state: 'preview' }); }
      if (s.step === 4 && s.partSel.length) parts = s.partSel;
    }
    v.setPoints(pts, lines);
    v.setHighlight(faces, parts, dim && (faces.length > 0 || parts.length > 0));
    v.isolate(alone && s.step === 3 && parts.length ? parts : null);
  };
  useEffect(sync, [w.st, w.step, w.corner, w.key, w.preview, w.partSel, dim, alone, theme, sysDark]);
  // step 3: frame the corner being checked (its wheel centre), again when the corner changes
  useEffect(() => {
    const s = wiz.get();
    if (s.step !== 3 || !vp.current?.data) return;
    const wc = s.st.corners?.[s.corner]?.rows.find((r) => r.key === 'WC')?.point;
    if (wc) { vp.current.focusRadius = 480; vp.current.view('iso', wc); }
  }, [w.step, w.corner, w.st.loaded && w.st.sha256, w.meshVersion]);
  const focusSel = () => {
    const s = wiz.get();
    const r = s.st.corners?.[s.corner]?.rows.find((x) => x.key === s.key);
    if (vp.current) vp.current.focusRadius = 160;
    vp.current?.view('iso', r?.point ?? undefined);
  };
  return <section class="panel sw-view" aria-label="3D view">
    <div class="phead"><span>{w.picking ? `Click the face that carries ${w.key}` : 'STEP assembly, its own axes'}</span>
      <span class="sw-vtools">
        <button class="iconbtn" aria-label="Fit" title="Fit (F)" onClick={() => vp.current?.view('fit')}><Icon name="maximize" size={15} /></button>
        <button class="iconbtn" aria-label="Isometric" title="Isometric" onClick={() => vp.current?.view('iso')}><Icon name="cube" size={15} /></button>
        <button class="btn tbtn" onClick={() => vp.current?.view('front')}>Front</button>
        <button class="btn tbtn" onClick={() => vp.current?.view('side')}>Side</button>
        <button class="btn tbtn" onClick={() => vp.current?.view('top')}>Top</button>
        <button class="btn tbtn" disabled={!w.key} data-testid="sw-focus" onClick={focusSel}>Zoom to point</button>
        <button class="btn tbtn" aria-pressed={alone} disabled={w.step !== 3 || !w.key} data-testid="sw-isolate" title="Show only the part of the selected hardpoint"
          onClick={() => setAlone(!alone)}>Only this part</button>
        <button class="iconbtn" aria-pressed={dim} aria-label="Dim the other parts" title="Dim the other parts" onClick={() => setDim(!dim)}><Icon name={dim ? 'eye-off' : 'eye'} size={15} /></button>
      </span></div>
    <div class={`viewport sw-vp${w.picking ? ' picking' : ''}`} ref={host}>
      {!w.st.loaded && <div class="sw-empty muted">The STEP file appears here once it is read.</div>}
      {err && <div class="sw-empty err">{err}</div>}
    </div>
  </section>;
}

/** The ribbon's and the start screen's entry point. */
export function openStepImport() {
  store.set({ openDialog: false });
  void stepApi.open();
}
export type { ImportState };
