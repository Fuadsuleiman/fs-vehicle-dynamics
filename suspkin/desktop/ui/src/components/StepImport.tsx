// Import STEP: a full-window wizard over the workspace. 1 the STEP file (native dialog in the desktop app, a path
// field in a browser), 2 the vehicle frame, the axles and their topology, 3 the hardpoint checklist of every corner
// (proposed by the engine from the exact faces, confirmed or corrected here), 4 the checks, the body of every CAD
// part, then Save, which writes the hardpoint files and the project and opens the car with its CAD parts.
import { useEffect, useLayoutEffect, useMemo, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { store, useStore } from '../store';
import { ask, askPath, dirOf, files, fullPath } from '../files';
import { CORNER_LABEL, FAMILY, STEP_FILTERS, blocking, fetchStepMesh, named, plainName, plainWhat, spellOut, stepApi, useWiz, wiz, type FreeSteer, type ImportState, type Issue, type Live, type Row } from '../stepimport';
import { parseStepMesh, StepView, type StepLine, type StepPoint } from '../viewport/stepview';
import { CornerDiagram } from './CornerDiagram';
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
  joint: 'Joint feature', surface_point: 'Point on the surface',
};
// an axle without steering has toe links (fixed): the words for its links, never 'steering'
const isToe = (top: any) => (typeof top?.steering === 'string' ? top.steering : top?.steering?.type) === 'fixed_toe_link';
const linkWords = (ax: string, top: any) => (isToe(top) ? `${ax} toe links (fixed, no steering)` : `${ax} steering`);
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
// the files a missing point can be filled from: suspkin hardpoint files and projects, and the team workbook
const FILL_FILTERS = [{ name: 'Hardpoints, project or workbook', extensions: ['yaml', 'yml', 'xlsx'] }];
async function askFill(): Promise<void> {
  const p = await askPath('Fill missing from a hardpoint file', 'Hardpoint file, project or team workbook (any frame, units and origin)', '', 'open', FILL_FILTERS);
  if (p) await stepApi.fill(p);
}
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
    <div class="actions"><button class={`btn${st.loaded ? '' : ' primary'}`} disabled={!path.trim() || !!busy} data-testid="sw-read" onClick={() => void stepApi.load(path.trim())}>Read the file</button></div>
    {st.loaded && <Express />}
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

/** 'Accept and check': the proposed frame, every proposal and the checks in one click, with the loaded radius. */
function Express() {
  const st = useWiz((w) => w.st);
  const busy = useWiz((w) => w.busy);
  const start = (ax: 'front' | 'rear') => { const v = st.loaded_radius?.[ax] ?? st.tyre_radius?.[ax]; return v ? String(Math.round(v * 10) / 10) : ''; };
  const [lr, setLr] = useState({ front: start('front'), rear: start('rear') });
  useEffect(() => { setLr({ front: start('front'), rear: start('rear') }); }, [st.sha256]);
  const s = st.summary;
  const total = s ? s.proposed + s.confirmed + s.missing : 0;
  const ok = (v: string) => v.trim() !== '' && isFinite(Number(v)) && Number(v) > 0;
  const fromCad = !st.loaded_radius?.front && !!st.tyre_radius?.front && lr.front === start('front');
  return <div class="sw-express" data-testid="sw-express-box">
    <div class="subhead">Quick import</div>
    <p class="muted small">Accept the proposed frame and every proposed hardpoint, then check the car. Points accepted at less than high
      confidence are listed for you to look at{s && s.missing ? `; the ${s.missing} point${s.missing === 1 ? '' : 's'} not in the CAD are asked for next` : ''}.
      Or go through the steps with Next.</p>
    <div class="sw-axes">
      <span>Loaded radius</span>
      {(['front', 'rear'] as const).map((ax) => <label>{ax === 'front' ? 'Front' : 'Rear'}<input class="field num" size={7} value={lr[ax]} data-testid={`sw-express-lr-${ax}`}
        aria-label={`${ax} loaded radius, mm`} onInput={(e) => setLr({ ...lr, [ax]: (e.target as HTMLInputElement).value })} /> mm</label>)}
    </div>
    {fromCad && <p class="muted small">From the tyre in the CAD, which is usually drawn unloaded: type your loaded radius if you know it.</p>}
    <div class="actions">
      <button class="btn primary" data-testid="sw-express" disabled={!!busy || !st.frame || !ok(lr.front) || !ok(lr.rear)}
        onClick={() => void stepApi.express({ front: Number(lr.front), rear: Number(lr.rear) })}><Icon name="checks" size={14} />Accept and check</button>
      <span class="muted small">{total} hardpoints{s && s.missing ? `, ${s.missing} not in the CAD` : ''}</span>
    </div>
    {!st.frame && <span class="muted small">No frame could be proposed: set it in step 2.</span>}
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
  const ex = useWiz((w) => w.express);
  const busy = useWiz((w) => w.busy);
  return <div class="sw-scroll">
    {ex?.next === 2 && ex.frame && !fr?.confirmed && <div class="sw-express" data-testid="sw-express-frame">
      <div class="sw-note warn"><Icon name="alert-triangle" size={15} class="sev-warning" />
        <span>The frame is proposed at {ex.frame.confidence} confidence: {ex.frame.why}. Look at the triad and the wheel labels in the view.</span></div>
      <div class="actions"><button class="btn primary" data-testid="sw-express-continue" disabled={!!busy}
        onClick={() => void stepApi.express({ front: lr.front.trim() ? Number(lr.front) : ex.loaded_radius?.front, rear: lr.rear.trim() ? Number(lr.rear) : ex.loaded_radius?.rear }, true)}>
        <Icon name="checks" size={14} />Confirm the frame and continue</button>
        {(ex.steering_only ?? []).length > 0 && <button class="btn" data-testid="sw-express-skip-steering" disabled={!!busy}
          title="Confirm the frame, assume the missing steering for zero bump steer (labelled as assumed everywhere) and check"
          onClick={() => void stepApi.express({ front: lr.front.trim() ? Number(lr.front) : ex.loaded_radius?.front, rear: lr.rear.trim() ? Number(lr.rear) : ex.loaded_radius?.rear }, true, ex.steering_only!)}>
          Confirm, and skip the {ex.steering_only!.map((ax) => linkWords(ax, st.topology?.[ax])).join(' and ')}: not designed yet</button>}
        <span class="muted small">or change it below first</span></div>
      {(ex.steering_only ?? []).map((ax) => <span class="muted small" data-testid={`sw-express-links-${ax}`}>{isToe(st.topology?.[ax])
        ? `The ${ax} toe links (fixed, no steering) are not in the CAD. If they are not designed yet, they are assumed so that the toe does not change over bump, and labelled as assumed.`
        : `The ${ax} tie rods are not in the CAD. If the steering is not designed yet, they are assumed for zero bump steer and labelled as assumed.`}</span>)}
    </div>}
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
    {(['front', 'rear'] as const).some((ax) => st.tyre_radius?.[ax] && lr[ax].trim() && Math.abs(Number(lr[ax]) - st.tyre_radius![ax]!) < 0.05) &&
      <span class="muted small" data-testid="sw-lr-hint">This is the radius of the tyre drawn in the CAD, which is usually unloaded: every height is off by the tyre's deflection under load (5 to 15 mm is usual). Type your loaded radius if you know it.</span>}
    {st.loaded && !st.centre_from_wheels && <>
      <div class="subhead">Centre plane</div>
      <p class="muted small">The centre plane is not between two front wheel centres (one side only, or a wheel not found): give its
        lateral coordinate, in mm along the vehicle's left axis in the STEP file's frame.</p>
      <div class="sw-axes"><label>Lateral<input class="field num" size={9} value={centre} data-testid="sw-centre" placeholder="mm"
        onInput={(e) => setCentre((e.target as HTMLInputElement).value)}
        onChange={() => { if (centre.trim() && isFinite(Number(centre))) void stepApi.frame({ centre: Number(centre) }); }} /> mm</label>
        <span class="muted small">{st.origin_note}</span></div>
    </>}
    {Object.entries(st.free_steer ?? {}).map(([ax, fs]) => <FreeUprights key={ax} ax={ax} fs={fs} toe={isToe(st.topology?.[ax])} />)}
    <div class="subhead">Axles</div>
    {(['front', 'rear'] as const).map((ax) => { const t = st.topology?.[ax]; const tp = st.topology_proposed?.[ax];
      if (!t) return <div class="sw-note warn" data-testid={`sw-noaxle-${ax}`}><Icon name="alert-triangle" size={15} class="sev-warning" /><span>No {ax} axle found in the STEP file.
        Add it to pick or type its hardpoints (its wheel centre too: a typed front wheel centre puts the origin).{' '}
        <button class="btn tbtn" data-testid={`sw-add-axle-${ax}`} onClick={() => void stepApi.topology({ axle: ax, rod: 'pushrod', steering: ax === 'front' ? 'rack' : 'fixed_toe_link' })}>Add the {ax} axle</button></span></div>;
      return <div class="sw-axle" data-testid={`sw-axle-${ax}`}>
        <b>{ax === 'front' ? 'Front' : 'Rear'}</b>
        <label>Spring path<select value={pathKey(t)} data-testid={`sw-spring-${ax}`} onChange={(e) => { const v = SPRING_PATHS.find(([k]) => k === (e.target as HTMLSelectElement).value); if (v) void stepApi.topology({ axle: ax, ...v[2] }); }}>
          {SPRING_PATHS.map(([k, lab]) => <option value={k}>{lab}{tp && pathKey(tp) === k ? ' (found)' : ''}</option>)}</select></label>
        <label>{isToe(t) ? 'Toe link' : 'Steering'}<select value={t.steering?.type} data-testid={`sw-steer-${ax}`} onChange={(e) => void stepApi.topology({ axle: ax, steering: (e.target as HTMLSelectElement).value })}>
          <option value="rack">Rack, steered{tp?.steering?.type === 'rack' ? ' (found)' : ''}</option><option value="fixed_toe_link">Toe link (fixed, no steering){tp?.steering?.type === 'fixed_toe_link' ? ' (found)' : ''}</option></select></label>
      </div>; })}
    <div class="actions">
      {fr?.confirmed ? <span class="sw-ok" data-testid="sw-frame-ok"><Icon name="circle-check" size={15} class="sev-ok" />Frame confirmed</span>
        : <button class="btn primary" data-testid="sw-frame-confirm" disabled={!fr}
          onClick={() => void stepApi.frame({ loaded_radius: radius(), confirm: true })}>Confirm the frame</button>}
    </div>
  </div>;
}

/** Uprights the CAD leaves free to steer (no tie rod or toe link holds them): the toe their points are turned to. */
function FreeUprights(p: { ax: string; fs: FreeSteer; toe?: boolean }) {
  const { ax, fs, toe: fixed } = p;
  const keep = fs.target_toe_deg === null;
  const used = fs.target_toe_deg ?? fs.default_toe_deg;
  const [toe, setToe] = useState(used.toFixed(2));
  useEffect(() => { setToe(used.toFixed(2)); }, [used]);
  const apply = (v: number | null | 'auto') => void stepApi.frame({ toe: { [ax]: v } });
  const name = ax === 'front' ? 'Front' : 'Rear';
  const deg = (v: number) => `${v >= 0 ? '+' : ''}${v.toFixed(2)} deg`;
  const both = fs.free.length === 2;
  return <div class="sw-free" data-testid={`sw-free-${ax}`}>
    <div class="subhead">{fixed ? `${name} ${both ? 'uprights' : 'upright'}: no toe link (fixed, no steering) in the CAD` : `${name} ${both ? 'uprights' : 'upright'} free to steer`}</div>
    <p class="muted small">No {fixed ? 'toe link (fixed, no steering)' : 'tie rod or toe link'} holds {both ? 'them' : `the ${CORNER_LABEL[fs.free[0]]?.toLowerCase() ?? fs.free[0]} one`} in
      the CAD, so {both ? 'they' : 'it'} can turn about the kingpin: {Object.entries(fs.corners).map(([c, v]) => `${CORNER_LABEL[c] ?? c} ${deg(v.cad_toe_deg)}`).join(', ')} toe (toe-in positive).{' '}
      {fs.turned ? (both ? `They sit ${fixed ? 'turned' : 'steered'} ${fs.steer_deg.toFixed(2)} deg the same way.` : `It sits turned ${fs.steer_deg.toFixed(2)} deg against the other side.`)
        : (both ? `They are mirror images (not ${fixed ? 'turned' : 'steered'}).` : 'It sits as the other side\'s mirror image.')}{' '}
      {both ? (fixed ? 'By default the common turn is removed and the static toe kept' : 'Un-steering removes the common turn and keeps the static toe') : 'By default it is turned to the other side\'s toe'} ({deg(fs.default_toe_deg)}).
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
  if (r.status === 'confirmed') return r.how === 'assumed' ? 'Assumed' : r.source === 'typed' ? 'Typed' : r.how === 'surface' ? 'On a surface'
    : r.source === 'picked' ? 'Picked' : r.pick_status === 'fit' ? 'Fit' : 'Confirmed';
  if (r.status === 'proposed') return r.suggested ? 'Suggested' : 'Proposed';
  if (r.status === 'skipped') return 'Skipped';
  return 'Missing';
}
// what 'Skip: not designed yet' does, in words
const SKIP_WHAT: Record<string, string> = {
  steering: 'the tie rods of this axle are assumed for zero bump steer and labelled as assumed everywhere',
  toe: 'the toe links (fixed, no steering) of this axle are assumed so that the toe does not change over bump, and labelled as assumed everywhere',
  damper: "this axle's damper is left out: the corners still move; there is no wheel rate",
  symmetry: 'this side is used for the symmetry check only: the point is left out of it',
};

function StatusIcon(p: { r: Row }) {
  const r = p.r;
  const warn = r.pick_status === 'fit' || r.source === 'typed' || r.how === 'surface';
  if (r.status === 'confirmed') return <Icon name={warn ? 'alert-triangle' : 'circle-check'} size={14} class={warn ? 'sev-warning' : 'sev-ok'} />;
  if (r.status === 'proposed' || r.status === 'skipped') return <Icon name="circle-dashed" size={14} />;
  return <Icon name="circle-x" size={14} class="sev-critical" />;
}

function StepPoints() {
  const w = useWiz((x) => x);
  const st = w.st;
  // the express path stopped here for the points the CAD does not hold: only those rows (and what was given for them)
  const asked = new Set((w.express?.missing ?? []).map((m) => `${m.corner} ${m.key}`));
  const keep = (c: string, r: Row) => !w.onlyMissing || r.status === 'missing' || asked.has(`${c} ${r.key}`);
  const allCorners = Object.keys(st.corners ?? {});
  const asking = allCorners.filter((c) => st.corners![c].rows.some((r) => keep(c, r)));
  // nothing left to ask for (every point given, or skipped): the corners stay reachable
  const corners = w.onlyMissing && asking.length ? asking : allCorners;
  const cs = st.corners?.[w.corner];
  const tbl = useRef<HTMLTableSectionElement>(null);
  const rows = (cs?.rows ?? []).filter((r) => keep(w.corner, r));
  const live: Live | undefined = st.live?.[w.corner];
  const blame = new Set((live?.problems ?? []).flatMap((p) => p.key ? [p.key] : []));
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
  const missing = allCorners.flatMap((c) => (st.corners![c].rows.filter((r) => r.status === 'missing').map((r) => [c, r.key] as const)));
  const suggested = allCorners.flatMap((c) => (st.corners![c].rows.filter((r) => r.status === 'proposed' && r.suggested).map((r) => [c, r.key] as const)));
  const byCorner = (xs: readonly (readonly [string, string])[]) => allCorners.filter((c) => xs.some(([k]) => k === c))
    .map((c) => `${c} ${xs.filter(([k]) => k === c).map(([, key]) => key).join(', ')}`).join('; ');
  const goTo = (c: string, key: string) => wiz.set({ corner: c, key, picking: false, preview: null });
  return <div class="sw-points">
    <div class="ptabs sw-corners" role="tablist" aria-label="Corners">
      {corners.map((c) => { const k = st.corners![c]; const d = k.rows.filter((r) => r.status === 'confirmed').length;
        return <button role="tab" aria-selected={w.corner === c} data-testid={`sw-corner-${c}`} onClick={() => wiz.set({ corner: c, key: null, picking: false, preview: null })}>
          {c} <span class="muted small">&nbsp;{d}/{k.rows.length}</span></button>; })}
    </div>
    <div class="atools">
      <button class={`btn${allHigh ? ' primary' : ''}`} disabled={!allHigh || !!w.busy} data-testid="sw-confirm-high" title="Confirm every proposal with high confidence, in every corner"
        onClick={() => void stepApi.confirm({ all_high: true })}><Icon name="checks" size={14} />Confirm all high-confidence ({allHigh})</button>
      <span class="muted small" data-testid="sw-progress">{st.summary?.confirmed ?? 0} of {(st.summary?.confirmed ?? 0) + (st.summary?.proposed ?? 0) + (st.summary?.missing ?? 0)} confirmed</span>
      {high > 0 && high !== allHigh && <button class="btn" onClick={() => void stepApi.confirm({ corner: w.corner, all_high: true })}>This corner ({high})</button>}
    </div>
    <div class="atools">
      <button class="btn" disabled={!!w.busy || !st.frame?.confirmed} data-testid="sw-fill" title="Bring the points of another file into the STEP file's axes and fill the missing rows"
        onClick={() => void askFill()}><Icon name="file-import" size={14} />Fill missing from a hardpoint file…</button>
      {(w.onlyMissing || w.express) && <label class="chk small"><input type="checkbox" checked={w.onlyMissing} data-testid="sw-only-missing"
        onChange={(e) => wiz.set({ onlyMissing: (e.target as HTMLInputElement).checked })} />Only the points not in the CAD</label>}
      {missing.length === 0 && blocking(w.express, st).length === 0 && <button class="btn primary" data-testid="sw-to-check" disabled={!!w.busy}
        onClick={() => wiz.set({ step: 4, picking: false, preview: null, onlyMissing: false })}>Check and save<Icon name="arrow-right" size={14} /></button>}
    </div>
    {w.fill && <FillNote />}
    {live && <LiveNote live={live} />}
    {w.express && (w.express.accepted.length > 0 || (w.express.low ?? []).length > 0) && <div class="sw-acc3"><Accepted compact /></div>}
    {cs && !cs.exported && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>The right side is used for the symmetry check only: the hardpoint files
      describe each axle's left corner, mirrored to the right.<label class="chk"><input type="checkbox" checked={st.use_right} onChange={(e) => void stepApi.right((e.target as HTMLInputElement).checked)} />Check the symmetry</label></span></div>}
    {st.frame_change && st.frame_change.reset.length > 0 && <div class="sw-note warn small"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>Frame changed:
      pick again {st.frame_change.reset.join(', ')}</span></div>}
    {cs && !cs.found && <div class="sw-note warn"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>This corner was not found in the STEP file.</span></div>}
    {missing.length > 0 && <div class="sw-note warn small" data-testid="sw-missing"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>Not in the
      CAD: {allCorners.filter((c) => missing.some(([k]) => k === c)).map((c) => spellOut(`${c} ${missing.filter(([k]) => k === c).map(([, key]) => key).join(', ')}`, st.topology?.[st.corners![c].axle])).join('; ')}. Give each one: pick its face in the view, enter its coordinates, mirror it from the other side or fill the missing points from a hardpoint file.{' '}
      <button class="btn tbtn" data-testid="sw-missing-next" onClick={() => goTo(missing[0][0], missing[0][1])}>Go to {missing[0][0]} {plainName(missing[0][1], st.topology?.[st.corners![missing[0][0]].axle])}</button>
      {(['front', 'rear'] as const).filter((ax) => { const m = missing.filter(([c]) => st.corners![c].axle === ax); return m.length > 0 && m.every(([, k]) => k === 'TRO' || k === 'TRI'); })
        .map((ax) => <> <button class="btn tbtn" data-testid={`sw-skip-steering-${ax}`} disabled={!!w.busy}
          title={isToe(st.topology?.[ax]) ? 'Assume the toe links (fixed, no steering) so that the toe does not change over bump, labelled as assumed everywhere' : 'Assume the tie rods for zero bump steer, labelled as assumed everywhere'}
          onClick={() => { const m = missing.find(([c]) => st.corners![c].axle === ax)!; void stepApi.skip(m[0], m[1]); }}>Skip the {linkWords(ax, st.topology?.[ax])}: not designed yet</button></>)}</span></div>}
    {cs && st.skipped?.[cs.axle]?.damper && <DamperSkipped axle={cs.axle} />}
    {suggested.length > 0 && <div class="sw-note small" data-testid="sw-suggested"><Icon name="info-circle" size={14} /><span>Suggested from the other
      side (a member the CAD holds on one side only): {byCorner(suggested)}. Check each one before you confirm it.</span></div>}
    {w.onlyMissing && cs && rows.length === 0 && <div class="sw-note small" data-testid="sw-none-left"><Icon name="circle-check" size={14} class="sev-ok" />
      <span>Nothing left to give in this corner.{' '}<button class="btn tbtn" onClick={() => wiz.set({ onlyMissing: false })}>Show every point</button></span></div>}
    <div class="sw-table" onKeyDown={onKey}>
      <table class="cmptab sw-rows" data-testid="sw-rows" aria-label={`Hardpoints of the ${CORNER_LABEL[w.corner] ?? w.corner} corner`}>
        <thead><tr><th>Status</th><th>Point</th><th>Confidence</th><th class="num">x</th><th class="num">y</th><th class="num">z</th></tr></thead>
        <tbody ref={tbl}>{rows.map((r) => <tr class={r.key === w.key ? 'sel' : ''} tabIndex={0} data-key={r.key} data-testid={`sw-row-${r.key}`}
          aria-selected={r.key === w.key} onClick={() => wiz.set({ key: r.key, picking: false, preview: null })} onFocus={() => { if (wiz.get().key !== r.key) wiz.set({ key: r.key, picking: false, preview: null }); }}>
          <td class="st"><StatusIcon r={r} /><span>{statusWord(r)}{r.typed_frame && <span class="muted small" data-testid={`sw-typed-frame-${r.key}`}> {r.typed_frame === 'vehicle' ? 'vehicle frame' : 'STEP axes'}</span>}</span></td>
          <td title={`${plainName(r.key, st.topology?.[cs!.axle])}: ${plainWhat(r.key, st.topology?.[cs!.axle])}`}><b>{plainName(r.key, st.topology?.[cs!.axle])}</b> <span class="muted">{r.key}</span>{r.alias ? <span class="muted"> {r.alias}</span> : null}
            {blame.has(r.key) && <span class="sw-blame" title="Probably wrong: see the check above"><Icon name="alert-triangle" size={13} class="sev-warning" /></span>}</td>
          <td class={r.confidence === 'high' ? '' : r.confidence ? 'vwarn' : ''}>{r.confidence ?? '-'}</td>
          <td class="num">{n3(r.vehicle?.[0], 2)}</td><td class="num">{n3(r.vehicle?.[1], 2)}</td><td class="num">{n3(r.vehicle?.[2], 2)}</td>
        </tr>)}</tbody>
      </table>
    </div>
    {sel ? <PointDetail r={sel} corner={w.corner} problem={(live?.problems ?? []).find((p) => p.key === sel.key) ?? null} /> : <div class="sw-detail muted">Select a hardpoint to see its evidence and alternatives, or to pick it on another face.
      Arrow keys move through the list; Enter confirms.</div>}
    {cs && cs.notes.length > 0 && <div class="sw-notes small muted" data-testid="sw-corner-notes">{cs.notes.map((n) => <div>{n}</div>)}</div>}
  </div>;
}

/** What the last fill did (or why it filled nothing), with Fill anyway for a poor alignment. */
function FillNote() {
  const f = useWiz((w) => w.fill)!;
  const busy = useWiz((w) => w.busy);
  const warn = !f.ok || f.poor;
  return <div class={`sw-note small${warn ? ' warn' : ''}`} data-testid="sw-fill-report" role="status">
    <Icon name={f.ok ? 'circle-check' : 'alert-triangle'} size={14} class={f.ok ? 'sev-ok' : 'sev-warning'} />
    <span>{f.message}.{!f.ok && f.path && (f.poor || f.shifted) && !f.refused && <> <button class="btn tbtn" data-testid="sw-fill-anyway" disabled={!!busy}
      onClick={() => void stepApi.fill(f.path!, !!f.poor, !!f.shifted)}>{f.poor ? 'Fill anyway, at low confidence' : 'Fill with its own origin'}</button></>}</span></div>;
}

/** The corner's live check: the step 4 kinematic check, run as soon as a point is typed, filled or mirrored. */
function LiveNote(p: { live: Live }) {
  const l = p.live;
  if (l.state === 'incomplete') return <div class="sw-note small" data-testid="sw-live"><Icon name="info-circle" size={14} />
    <span>Checked as soon as every point of this corner is given ({l.text}).</span></div>;
  if (l.state === 'running') return <div class="sw-note small" data-testid="sw-live"><Icon name="loader-2" size={14} />
    <span>Checking this corner over bump and rack travel…</span></div>;
  if (l.state === 'ok') return <div class="sw-note small" data-testid="sw-live"><Icon name="circle-check" size={14} class="sev-ok" />
    <span>This corner {l.text}{l.proposed?.length ? ` (with ${l.proposed.length} proposal${l.proposed.length === 1 ? '' : 's'} not yet confirmed)` : ''}.
      {(l.notes ?? []).map((n) => <> {n[0].toUpperCase() + n.slice(1)}.</>)}</span></div>;
  const pr = l.problems?.[0];
  return <div class="sw-note small warn" data-testid="sw-live" role="alert"><Icon name="circle-x" size={14} class="sev-critical" />
    <span>{l.text[0].toUpperCase() + l.text.slice(1)}.{!l.exported && ' This side is used for the symmetry check only.'}
      {pr?.key && <> <button class="btn tbtn" data-testid="sw-live-goto" onClick={() => wiz.set({ key: pr.key, picking: false, preview: null })}>Go to {pr.key}</button></>}</span></div>;
}

function PointDetail(p: { r: Row; corner: string; problem?: any }) {
  const { r, corner } = p;
  const picking = useWiz((w) => w.picking);
  const preview = useWiz((w) => w.preview);
  const busy = useWiz((w) => w.busy);
  const [xyz, setXyz] = useState<string[] | null>(null);
  const [inVehicle, setInVehicle] = useState(false);
  const [alias, setAlias] = useState(r.alias);
  const [fit, setFit] = useState(false);
  const axes = useWiz((w) => w.st.axes);
  const ax = CORNER_LABEL[corner] && corner.startsWith('F') ? 'front' : 'rear';
  const top = useWiz((w) => w.st.topology?.[ax]);
  const skipped = useWiz((w) => w.st.skipped?.[ax]);
  useEffect(() => { setAlias(r.alias); setXyz(null); setFit(false); }, [r.key, corner]);
  const fmt = (v: number[] | null) => (v ?? [0, 0, 0]).map((x) => x.toFixed(3));
  const openXyz = (veh: boolean) => { setInVehicle(veh); setXyz(fmt(veh ? r.vehicle : r.point)); };
  // what the numbers mean: the STEP file's axes in words (from the confirmed frame), or the vehicle frame
  const axesText = inVehicle ? 'in the vehicle frame, mm: x forward, y left, z up, from the origin on the ground, the centre plane and the front axle line'
    : axes?.aligned ? `in the STEP file's axes, mm: ${['X', 'Y', 'Z'].map((a) => `${a} ${axes.axes[a]}`).join(', ')}`
      : "in the STEP file's axes, mm (the car is not along them: the vehicle frame may be easier)";
  const p0 = p.problem;
  return <div class="sw-detail" data-testid="sw-detail">
    <div class="sw-dhead"><b>{plainName(r.key, top)}</b><span class="muted">{r.key}: {plainWhat(r.key, top)}</span></div>
    {r.how === 'assumed' && <div class="sw-note small" data-testid="sw-assumed"><Icon name="info-circle" size={14} /><span>{isToe(top)
      ? 'Assumed: the toe link (fixed, no steering) is not designed yet. Placed so that the toe does not change over bump at design, by construction: the toe change over bump is not measured.'
      : 'Assumed: the steering is not designed yet. Placed for zero bump steer at design, by construction: the bump steer, Ackermann and steering ratio are not measured.'}
      {skipped?.steering?.hint ? ` ${skipped.steering.hint[0].toUpperCase()}${skipped.steering.hint.slice(1)}.` : ''}{' '}
      <button class="btn tbtn" data-testid="sw-unskip" disabled={!!busy} onClick={() => void stepApi.skip(corner, r.key, true)}>Put back</button></span></div>}
    {r.status === 'skipped' && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>Skipped: {SKIP_WHAT.symmetry}.{' '}
      <button class="btn tbtn" data-testid="sw-unskip" disabled={!!busy} onClick={() => void stepApi.skip(corner, r.key, true)}>Put back</button></span></div>}
    {r.status === 'missing' && <div class="sw-note warn small" data-testid="sw-ask"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>{r.reason ? r.reason[0].toUpperCase() + r.reason.slice(1) : ''}.
      Pick it on a face in the view, enter its coordinates{r.mirror ? `, mirror it from ${r.mirror}` : ''} or fill it from a hardpoint file.</span></div>}
    {p0 && <div class="sw-note small warn" data-testid="sw-culprit"><Icon name="alert-triangle" size={14} class="sev-warning" /><span>{p0.text[0].toUpperCase() + p0.text.slice(1)}. {p0.fix}</span></div>}
    {r.suggested && r.status !== 'missing' && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>Suggested, not found in the CAD on this
      side: {r.reason}. Check it, pick it or enter it.</span></div>}
    {r.relocated && <div class="sw-note small"><Icon name="info-circle" size={14} /><span>{/^frame changed/.test(r.relocated) ? `${r.relocated[0].toUpperCase()}${r.relocated.slice(1)}: the point is kept where it was picked`
      : `Revised STEP file: ${r.relocated}${r.reason ? `. ${r.reason}` : ''}`}</span></div>}
    {r.point && <div class="small" data-testid="sw-detail-cad">CAD {r.point.map((v) => v.toFixed(3)).join(', ')} mm{r.mode && r.source !== 'typed' && r.how !== 'joint' && r.how !== 'surface' ? `, ${MODE_LABEL[r.mode] ?? r.mode}` : ''}{r.source === 'picked' && r.note ? `, ${r.note}` : ''}{r.exact && r.how !== 'surface' ? ', exact' : r.pick_status === 'fit' ? ', a least-squares fit' : r.source === 'typed' ? `, typed${r.note && r.note !== 'typed by hand' ? ` (${r.note})` : ' by hand'}` : ''}{r.typed_frame ? (r.typed_frame === 'vehicle' ? ', in the vehicle frame (x forward, y left, z up)' : `, in the STEP file's axes${axes?.aligned ? ` (${['X', 'Y', 'Z'].map((a) => `${a} ${axes.axes[a]}`).join(', ')})` : ''}`) : ''}{(r.source === 'typed' || r.source === 'picked') && r.confidence ? `, ${r.confidence} confidence` : ''}</div>}
    {r.evidence.length > 0 && <ul class="sw-ev small">{r.evidence.map((e) => <li>{e}</li>)}</ul>}
    <div class="actions">
      {r.status === 'proposed' && <button class="btn primary" data-testid="sw-confirm" disabled={!!busy} onClick={() => void stepApi.confirm({ corner, keys: [r.key] })}><Icon name="check" size={14} />Confirm</button>}
      {r.status === 'confirmed' && <button class="btn" data-testid="sw-undo" disabled={!!busy} onClick={() => void stepApi.unconfirm(corner, r.key)}><Icon name="arrow-back-up" size={14} />Undo</button>}
      <button class="btn" aria-pressed={picking} data-testid="sw-pick" onClick={() => wiz.set({ picking: !picking, preview: null, ...(!picking ? { view: '3d' } : {}) })}><Icon name="hand-click" size={14} />Pick a face</button>
      <button class="btn" aria-pressed={!!xyz} data-testid="sw-type" onClick={() => (xyz ? setXyz(null) : openXyz(inVehicle))}><Icon name="pencil" size={14} />Enter coordinates</button>
      {r.mirror && <button class="btn" data-testid="sw-mirror" disabled={!!busy} title={`The ${r.mirror} point mirrored about the centre plane`}
        onClick={() => void stepApi.mirror(corner, r.key)}><Icon name="flip-horizontal" size={14} />Mirror from {r.mirror}</button>}
      {r.status === 'missing' && <button class="btn" data-testid="sw-fill-row" disabled={!!busy} onClick={() => void askFill()}><Icon name="file-import" size={14} />Fill from a file…</button>}
      {r.skip && (r.status === 'missing' || (r.status === 'proposed' && r.confidence === 'low')) && <button class="btn" data-testid="sw-skip" disabled={!!busy}
        title={`Skip: ${SKIP_WHAT[r.skip === 'steering' && isToe(top) ? 'toe' : r.skip]}`} onClick={() => void stepApi.skip(corner, r.key)}>{r.skip === 'symmetry' ? 'Skip: symmetry check only' : r.skip === 'steering' && isToe(top) ? 'Skip the toe links (fixed, no steering): not designed yet' : 'Skip: not designed yet'}</button>}
    </div>
    {picking && <div class="sw-pickbox" data-testid="sw-pickbox">
      {!preview ? <div class="muted small">Click the face that carries {r.key} in the view (its ball, rod end, bolt, lug, bush or bearing). The point snaps to the joint's centre.</div> : <>
        <div class="small"><b>{preview.part}</b>, {preview.surface} face</div>
        {(preview.choices ?? 0) > 1 && <div class="sw-note small warn" data-testid="sw-snap-choices"><Icon name="alert-triangle" size={14} class="sev-warning" />
          <span>{preview.choices} joint features are near the click: choose the one that is {r.key}.</span></div>}
        {preview.results.map((res, i) => <div class={`sw-snap${res.surface ? ' vwarn' : ''}`} data-testid={res.mode === 'joint' ? 'sw-snap-joint' : res.surface ? 'sw-snap-surface' : undefined}>
          <span>{res.label ? res.label[0].toUpperCase() + res.label.slice(1) : MODE_LABEL[res.mode] ?? res.mode}{res.end ? ` (${res.end})` : ''}
            {res.mode === 'joint' && res.distance_mm !== undefined && <span class="muted small"> {res.distance_mm.toFixed(1)} mm from the click</span>}</span>
          {res.point ? <span class="num small">{res.point.map((v) => v.toFixed(3)).join(', ')}{res.status === 'fit' ? `, RMS ${n3(res.residual_rms_mm, 4)} mm` : ''}</span>
            : <span class="small vwarn">{res.message}</span>}
          {res.point && <button class={`btn tbtn${i === 0 && (preview.choices ?? 0) <= 1 && !res.surface ? ' primary' : ''}`} data-testid={res.mode === 'joint' ? `sw-use-joint-${res.feature}` : `sw-use-${res.mode}`} disabled={res.status === 'fit' && !fit}
            onClick={() => void stepApi.assign(corner, r.key, preview.face, preview.hit, res.mode, res.end, res.status === 'fit', res.feature)}>Use</button>}
        </div>)}
        {preview.results.some((x) => x.status === 'fit') && <label class="chk small"><input type="checkbox" checked={fit} onChange={(e) => setFit((e.target as HTMLInputElement).checked)} />
          Accept a fit (labelled fit in the files, not exact)</label>}
      </>}
    </div>}
    {xyz && <div class="sw-xyzbox">
      <div class="sw-seg" role="group" aria-label="Axes of the coordinates">
        <button class="btn tbtn" aria-pressed={!inVehicle} data-testid="sw-xyz-cad" onClick={() => openXyz(false)}>STEP file axes</button>
        <button class="btn tbtn" aria-pressed={inVehicle} data-testid="sw-xyz-vehicle" onClick={() => openXyz(true)}>Vehicle frame</button>
      </div>
      <div class="sw-xyz">
        {(inVehicle ? ['x', 'y', 'z'] : ['X', 'Y', 'Z']).map((a, i) => <label>{a} <span class="muted small" data-testid={`sw-xyz-word-${'xyz'[i]}`}>{inVehicle ? ['forward', 'left', 'up'][i] : axes?.aligned ? axes.axes[a] : 'STEP axis'}</span><input class="field num" size={9} value={xyz[i]} data-testid={`sw-xyz-${'xyz'[i]}`}
          aria-label={`${a}, ${inVehicle ? ['forward', 'left', 'up'][i] + ' in the vehicle frame' : (axes?.aligned ? axes.axes[a] + ', ' : '') + "the STEP file's axis"}, mm`} onInput={(e) => { const n = [...xyz]; n[i] = (e.target as HTMLInputElement).value; setXyz(n); }} /></label>)}
        <button class="btn" data-testid="sw-xyz-apply" disabled={xyz.some((v) => !isFinite(Number(v)) || v.trim() === '')} onClick={() => { void stepApi.coords(corner, r.key, xyz.map(Number), inVehicle ? 'vehicle' : 'cad'); setXyz(null); }}>Apply in the {inVehicle ? 'vehicle frame' : "STEP file's axes"}</button>
      </div>
      <span class="muted small" data-testid="sw-xyz-axes">{axesText[0].toUpperCase() + axesText.slice(1)}. Checked at once.</span>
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
  // the express path ran the checks already: they are not run twice
  // the express path ran the checks already; the parts are listed when Advanced is opened
  useEffect(() => { if (!wiz.get().validation) void stepApi.validate(); }, []);
  // grouped by body (each member's parts together), then by name
  const shown = useMemo(() => (parts ?? []).filter((p) => !filter || p.display.toLowerCase().includes(filter.toLowerCase()) || (p.body ?? '').toLowerCase().includes(filter.toLowerCase()))
    .sort((a, b) => (a.body ?? '~').localeCompare(b.body ?? '~') || a.display.localeCompare(b.display)), [parts, filter]);
  const save = async () => {
    const stem = (w.st.path ?? 'car').split(/[\\/]/).pop()!.replace(/\.(step|stp)$/i, '');
    const p = await askPath('Save the imported car', 'Project file (the front and rear hardpoint files and the picks file are written beside it)', fullPath(`${stem}.yaml`, dirOf(w.st.path ?? '')), 'save');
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
      // the import finds the hardpoints, not the springs, dampers, mass or brakes: offer the Car data form (a toast that
      // does not block the car)
      if (((store.get().model as any)?.car_data?.missing ?? []).length) store.set({ carDataOffer: true });
    } catch (e: any) { wiz.set({ error: e.message || String(e) }); }
  };
  const savePicks = async () => {
    const p = await askPath('Save the picks file', 'Picks file (your confirmed hardpoints, for a revised STEP file)', fullPath('car.picks.yaml', dirOf(w.st.path ?? '')), 'save');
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
  const [more, setMore] = useState(false);
  const issues: Issue[] = v?.issues ?? [];
  const errs = issues.filter((i) => i.severity === 'error');
  const notes = issues.filter((i) => i.severity !== 'error');
  // found automatically: the engine's own points, accepted unchanged (the engine counts them: a point the user picked,
  // typed, chose another alternative for, or that was suggested from the other side is not one of them)
  const nFound = w.st.summary?.found_auto ?? 0;
  const fc = w.st.summary?.found_auto_conf ?? { high: 0, medium: 0, low: 0 };
  const below = [fc.medium ? `${fc.medium} at medium confidence` : '', fc.low ? `${fc.low} at low confidence` : ''].filter(Boolean).join(', ');
  // points picked on a surface (no joint feature near the click): listed to check
  const surface: string[] = v?.surface ?? [];
  const hints = Object.values(w.st.skipped ?? {}).flatMap((d) => (d.steering?.hint ? [d.steering.hint] : []));
  const assumed: string[] = v?.assumed ?? [];
  return <div class="sw-scroll">
    <div class="subhead">Checks</div>
    {!v ? (w.busy ? <div class="muted">Running the checks…</div>
      : <div data-testid="sw-validation-failed"><div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>The checks did not finish{w.error ? `: ${w.error}` : ''}</span></div>
        <div class="actions"><button class="btn" data-testid="sw-validate-retry" onClick={() => void stepApi.validate().then(() => stepApi.parts())}><Icon name="refresh" size={14} />Run the checks again</button></div></div>)
      : <div data-testid="sw-validation">
      {v.ok ? <div class="sw-ok"><Icon name="circle-check" size={15} class="sev-ok" />Every check passed: the corners assemble and move through bump and steer</div>
        : <div class="sw-note warn"><Icon name="circle-x" size={15} class="sev-critical" /><span>{v.errors.length} problem{v.errors.length === 1 ? '' : 's'} to fix before saving</span></div>}
      {errs.length > 0 && <ul class="sw-issues small" data-testid="sw-issues">{errs.map((i) => <IssueRow i={i} />)}</ul>}
      {!v.issues && <ul class="sw-ev small">{v.errors.map((e: string) => <li class="vcrit">{e}</li>)}</ul>}
    </div>}
    {assumed.length > 0 && <div class="sw-note small" data-testid="sw-assumed-line"><Icon name="info-circle" size={14} />
      <span><b>Assumed or skipped:</b> {assumed.join('; ')}.{hints.map((h) => ` ${h[0].toUpperCase()}${h.slice(1)}.`).join('')}
        {(['front', 'rear'] as const).filter((ax) => w.st.skipped?.[ax]?.damper).map((ax) => <>{' '}
          <button class="btn tbtn" data-testid={`sw-damper-putback-${ax}`} disabled={!!w.busy} onClick={() => void stepApi.skip(ax === 'front' ? 'FL' : 'RL', 'DC', true)}>Put the {ax} damper back</button></>)}</span></div>}
    {surface.length > 0 && <div class="sw-note small warn" data-testid="sw-surface-line"><Icon name="alert-triangle" size={14} class="sev-warning" />
      <span>Picked on a surface, not a joint centre: {surface.join(', ')}. Check {surface.length === 1 ? 'it' : 'them'}: pick the joint's own face (its ball, bolt, bush or bearing) or enter the point.{' '}
        <button class="btn tbtn" data-testid="sw-surface-goto" onClick={() => { const [c, k] = surface[0].split(' '); stepApi.goTo({ step: 3, corner: c, key: k }); }}>Go to {surface[0]}</button></span></div>}
    {nFound > 0 && <div class="sw-note small" data-testid="sw-found-line"><Icon name="circle-check" size={14} class="sev-ok" />
      <span>{nFound} point{nFound === 1 ? '' : 's'} found automatically{below ? `, ${below}` : ''}{w.fill?.ok ? `; ${w.fill.filled.length} filled from ${w.fill.file}` : ''}.{' '}
        <button class="btn tbtn" aria-expanded={more} data-testid="sw-more" onClick={() => setMore(!more)}>{more ? 'Hide' : 'Show'}</button></span></div>}
    {more && <div class="sw-more" data-testid="sw-more-box">
      {w.express && (w.express.accepted.length > 0 || (w.express.low ?? []).length > 0) && <Accepted />}
      {notes.length > 0 && <><div class="subhead">Notes</div><ul class="sw-issues small" data-testid="sw-notes">{notes.map((i) => <IssueRow i={i} />)}</ul></>}
      {Object.entries<any>(v?.axles ?? {}).map(([ax, a]) => <div class="small sw-axcheck">
        <b>{ax === 'front' ? 'Front' : 'Rear'}</b> {a.kinematics?.bump_ok ?? ''}{a.kinematics?.rack_ok ? `; ${a.kinematics.rack_ok}` : ''}
        {a.kinematics?.mobility ? `; mobility ${a.kinematics.mobility.numerical} (Grübler ${a.kinematics.mobility.grubler.mobility})` : ''}
        {a.kinematics?.design ? `; camber ${n3(a.kinematics.design.camber_deg, 2)} deg, toe ${n3(a.kinematics.design.toe_deg, 2)} deg at design` : ''}</div>)}
      {w.fill?.ok && <FillNote />}
      <div class="actions"><button class="btn" onClick={() => void stepApi.validate()}><Icon name="refresh" size={14} />Run the checks again</button></div>
    </div>}
    <div class="actions sw-save">
      <button class="btn primary" data-testid="sw-save" disabled={!v?.ok || !!w.busy} onClick={() => void save()}><Icon name="device-floppy" size={14} />Save hardpoints and project…</button>
    </div>
    <details class="sw-adv" data-testid="sw-advanced" onToggle={(e) => { if ((e.target as HTMLDetailsElement).open && !w.parts) void stepApi.parts(); }}>
      <summary>Advanced: CAD parts and their bodies, picks file</summary>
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
        <table class="cmptab" data-testid="sw-parts"><thead><tr><th><input type="checkbox" aria-label="Select every part shown" data-testid="sw-parts-all" checked={!!shown.length && shown.every((p) => sel.has(p.index))}
          onChange={(e) => wiz.set({ partSel: (e.target as HTMLInputElement).checked ? shown.map((p) => p.index) : [] })} /></th><th>Part</th><th>Body</th><th>Why</th></tr></thead>
          <tbody>{shown.map((p) => <tr class={sel.has(p.index) ? 'sel' : ''} data-testid="sw-part">
            <td><input type="checkbox" checked={sel.has(p.index)} aria-label={`Select ${p.display}`} onChange={(e) => { const n = new Set(sel); if ((e.target as HTMLInputElement).checked) n.add(p.index); else n.delete(p.index); wiz.set({ partSel: [...n] }); }} /></td>
            <td title={p.path}>{p.display}</td>
            <td><select class="tsel" value={p.body ?? ''} aria-label={`Body of ${p.display}`} onChange={(e) => void stepApi.parts({ changes: { [p.index]: (e.target as HTMLSelectElement).value || null } })}>
              {!p.body && <option value="">nearest hardpoint (on loading)</option>}{w.bodies.map((b) => <option value={b}>{bodyLabel(b)}</option>)}</select></td>
            <td class="small muted">{p.changed ? 'changed by you' : p.proposal?.reason ?? 'no hardpoint feature: placed by the nearest hardpoint when the car opens (chassis when none)'}</td>
          </tr>)}</tbody></table>
      </div>
      <div class="actions">
        <button class="btn" data-testid="sw-save-picks" onClick={() => void savePicks()}>Save picks…</button>
        <button class="btn" data-testid="sw-load-picks" onClick={async () => { const p = await askPath('Load a picks file', 'Picks file of this car', '', 'open'); if (p) void stepApi.loadPicks(p); }}>Load picks…</button>
      </div>
    </details>
  </div>;
}

/** A skipped damper has no rows left to select: this note says so and puts it back on the rocker. */
function DamperSkipped(p: { axle: 'front' | 'rear' }) {
  const text = useWiz((w) => w.st.skipped?.[p.axle]?.damper?.text);
  const busy = useWiz((w) => w.busy);
  if (!text) return null;
  const corner = p.axle === 'front' ? 'FL' : 'RL';
  return <div class="sw-note small" data-testid={`sw-damper-skipped-${p.axle}`}><Icon name="info-circle" size={14} />
    <span>{text[0].toUpperCase() + text.slice(1)}.{' '}
      <button class="btn tbtn" data-testid={`sw-damper-putback-${p.axle}`} disabled={!!busy} onClick={() => void stepApi.skip(corner, 'DC', true)}>Put the damper back</button></span></div>;
}

/** The one-click resolution of an error about a missing point that can be skipped (the steering not designed yet). */
function SkipFix(p: { corner: string; keyName: string }) {
  const r = useWiz((w) => w.st.corners?.[p.corner]?.rows.find((x) => x.key === p.keyName));
  const top = useWiz((w) => w.st.topology?.[p.corner.startsWith('F') ? 'front' : 'rear']);
  const busy = useWiz((w) => w.busy);
  if (!r || r.status !== 'missing' || !r.skip) return null;
  return <> <button class="btn tbtn" data-testid="sw-issue-skip" disabled={!!busy} onClick={async () => { await stepApi.skip(p.corner, p.keyName); await stepApi.validate(); }}>
    {r.skip === 'steering' ? (isToe(top) ? 'Skip the toe links (fixed, no steering): not designed yet' : 'Skip the steering: not designed yet') : 'Skip: not designed yet'}</button></>;
}

function where(g: { step: number; corner: string | null; key: string | null }) {
  if (g.corner && g.key) return `${g.corner} ${named(g.key)}`;
  if (g.corner) return g.corner;
  return ['', 'step 1', 'step 2', 'step 3', 'step 4'][g.step] ?? 'there';
}

/** One check message: what is wrong, what to do, and a Go to for the point, corner or step it is about. */
function IssueRow(p: { i: Issue }) {
  const i = p.i;
  // the keys in the words of the axle's topology (a rear toe link is never a tie rod)
  const top = useWiz((w) => (i.axle ? w.st.topology?.[i.axle] : i.goto.corner ? w.st.topology?.[i.goto.corner.startsWith('F') ? 'front' : 'rear'] : undefined));
  const err = i.severity === 'error';
  const note = !err && /^Only a note/.test(i.fix);
  return <li class="sw-issue" data-testid="sw-issue">
    <Icon name={err ? 'circle-x' : note ? 'info-circle' : 'alert-triangle'} size={14} class={err ? 'sev-critical' : note ? '' : 'sev-warning'} />
    <span><span class={err ? 'vcrit' : ''}>{i.axle ? `${i.axle === 'front' ? 'Front' : 'Rear'}: ` : ''}{spellOut(i.text, top)}.</span> <span class="muted">{spellOut(i.fix, top)}</span>
      {' '}<button class={`btn tbtn${err ? ' fixbtn' : ''}`} data-testid="sw-issue-goto" onClick={() => stepApi.goTo(i.goto)}>{err ? 'Fix: go to' : 'Go to'} {where(i.goto)}</button>
      {err && i.goto.corner && i.goto.key && <SkipFix corner={i.goto.corner} keyName={i.goto.key} />}</span></li>;
}

/** What 'Accept and check' accepted at less than high confidence, to look at. */
function Accepted(p: { compact?: boolean }) {
  const ex = useWiz((w) => w.express)!;
  const [all, setAll] = useState(false);
  const xs = ex.accepted;
  const n = p.compact ? 0 : 8;
  const shown = all ? xs : xs.slice(0, n);
  if (!xs.length && !(ex.low ?? []).length) return null;
  if (p.compact && !all) return <div class="small" data-testid="sw-accepted-3">
    {ex.n_accepted} points taken automatically, {xs.filter((a) => a.corner).length} at less than high confidence{xs.some((a) => !a.corner) ? ', with the frame and the toe' : ''}.{' '}
    <button class="btn tbtn" data-testid="sw-accepted-all" onClick={() => setAll(true)}>Show</button></div>;
  return <div data-testid={p.compact ? 'sw-accepted-3' : 'sw-accepted'}>
    <div class="subhead">Accepted for you at less than high confidence ({xs.length})</div>
    {!p.compact && <p class="muted small">Taken as proposed, not confirmed by you one by one: look at each one. The toe of an upright nothing holds in the CAD is not CAD geometry.</p>}
    <ul class="sw-issues small">{shown.map((a) => <li class="sw-issue">
      <Icon name="circle-dashed" size={14} />
      <span><b>{a.corner ? `${a.corner} ${a.key}` : a.kind === 'toe' ? `${a.axle === 'front' ? 'Front' : 'Rear'} toe` : 'Frame'}</b> <span class="muted">{a.suggested ? 'suggested from the other side, ' : ''}{a.confidence}{a.what ? `: ${a.what.replace(/;\s*check$/, '')}` : ''}</span>
        {' '}<button class="btn tbtn" data-testid="sw-accepted-goto" onClick={() => stepApi.goTo({ step: a.step, corner: a.corner, key: a.key })}>Go to</button></span></li>)}</ul>
    {(ex.low ?? []).length > 0 && <>
      <div class="subhead">Not taken: low confidence ({ex.low!.length})</div>
      <ul class="sw-issues small" data-testid="sw-not-taken">{ex.low!.map((a) => <li class="sw-issue">
        <Icon name="alert-triangle" size={14} class="sev-warning" />
        <span><b>{a.corner} {a.key}</b> <span class="muted">{a.what}{a.exported ? '' : ' (this side is for the symmetry check only: not needed to save)'}</span>
          {' '}<button class="btn tbtn" onClick={() => stepApi.goTo({ step: 3, corner: a.corner, key: a.key })}>Go to</button></span></li>)}</ul>
    </>}
    {xs.length > n && <button class="btn tbtn" data-testid="sw-accepted-all" onClick={() => setAll(!all)}>{all ? 'Show fewer' : `Show all ${xs.length}`}</button>}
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
  // the right pane: the corner diagram while points are missing or one is selected (step 3), else the 3D view; the
  // user's choice wins; picking a face always needs the 3D view
  const cs = w.st.corners?.[w.corner];
  const autoDiagram = w.step === 3 && !!cs && (cs.rows.some((r) => r.status === 'missing') || !!w.key);
  const diagram = !w.picking && w.step === 3 && !!cs && (w.view === 'diagram' || (w.view === 'auto' && autoDiagram));
  const show3d = () => {
    wiz.set({ view: '3d' });
    setTimeout(() => {
      const s = wiz.get();
      const rows = s.st.corners?.[s.corner]?.rows ?? [];
      const r = rows.find((x) => x.key === s.key);
      const at = r?.point ?? rows.find((x) => x.key === 'WC')?.point ?? undefined;
      if (vp.current) vp.current.focusRadius = r?.point ? 160 : 420;
      vp.current?.view('iso', at);
    }, 30);
  };
  return <section class="panel sw-view" aria-label={diagram ? 'Corner diagram' : '3D view'}>
    <div class="phead"><span>{diagram ? 'Where each point is on a car' : w.picking ? `Click the face that carries ${w.key}` : 'STEP assembly, its own axes'}</span>
      <span class="sw-vtools">
        {w.step === 3 && <span class="sw-seg" role="group" aria-label="Right pane">
          <button class="btn tbtn" aria-pressed={diagram} data-testid="sw-view-diagram" onClick={() => wiz.set({ view: 'diagram', picking: false, preview: null })}>Diagram</button>
          <button class="btn tbtn" aria-pressed={!diagram} data-testid="sw-view-3d" onClick={() => wiz.set({ view: '3d' })}>3D view</button>
        </span>}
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
      {diagram && cs && <div class="sw-dwrap"><CornerDiagram rows={cs.rows} selected={w.key} corner={w.corner} top={w.st.topology?.[cs.axle]}
        onPick={(key) => wiz.set({ key, picking: false, preview: null })} onShow3d={show3d} /></div>}
    </div>
  </section>;
}

/** The ribbon's and the start screen's entry point. */
export function openStepImport() {
  store.set({ openDialog: false });
  void stepApi.open();
}
export type { ImportState };
