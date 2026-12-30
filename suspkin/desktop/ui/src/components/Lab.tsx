// Setup lab: two setups of the open car side by side, solved live on the full vehicle model (dynamics/lab.py).
// Change a spring, a front or rear anti-roll bar, the mass, the CG, the grip or the aero and both cars answer:
// the animated front and rear views, the wheel loads, the handling diagram and the numbers with their difference.
import { useEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { fmt, store, useStore } from '../store';
import { BarSizer } from './Strength';
import { at, lab, useLab, type Knob, type LabKpi, type LabPoint, type LabResult, type SideId } from '../lab/lab';
import { Chart, type Series } from './Chart';
import '../lab/lab.css';

const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const SIDE_NAME: Record<SideId, string> = { a: 'Setup A', b: 'Setup B' };

function KnobRow(p: { k: Knob }) {
  const a = useLab((s) => s.values.a[p.k.id]);
  const b = useLab((s) => s.values.b[p.k.id]);
  const base = useLab((s) => s.base[p.k.id]);
  const d = p.k.step >= 1 ? 0 : p.k.step >= 0.1 ? 1 : 2;
  const cell = (side: SideId, v: number) => <div class={'kcell' + (v !== base ? ' changed' : '')}>
    <input class="field num" aria-label={`${p.k.label}, setup ${side.toUpperCase()}`} data-testid={`lab-${side}-${p.k.id}`} value={v === undefined ? '' : String(+v.toFixed(d + 1))}
      onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); if (isFinite(x)) lab.setKnob(side, p.k.id, Math.min(Math.max(x, p.k.min), p.k.max)); }} />
    <input type="range" aria-label={`${p.k.label} slider, setup ${side.toUpperCase()}`} data-testid={`lab-${side}-${p.k.id}-slider`} min={p.k.min} max={p.k.max} step={p.k.step} value={v}
      onInput={(e) => lab.setKnob(side, p.k.id, parseFloat((e.target as HTMLInputElement).value))} />
  </div>;
  // a typed knob (camber, ride height, tyre pressure): a field only. Each new alignment is a fresh set of corner
  // maps, seconds of work, so there is no slider to drag through twenty of them.
  const typedCell = (side: SideId, v: number) => <div class={'kcell' + (v !== base ? ' changed' : '')}>
    <input class="field num" aria-label={`${p.k.label}, setup ${side.toUpperCase()}`} data-testid={`lab-${side}-${p.k.id}`} key={`${side}-${v}`}
      defaultValue={v === undefined ? '' : String(+v.toFixed(3))} title={`${p.k.min} to ${p.k.max} ${p.k.unit}. Enter applies it.`}
      onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur(); }}
      onChange={(e) => { const el = e.target as HTMLInputElement; const x = parseFloat(el.value.replace(',', '.'));
        if (isFinite(x)) { const c = Math.min(Math.max(x, p.k.min), p.k.max); el.value = String(+c.toFixed(3)); lab.setKnob(side, p.k.id, c); } else el.value = String(+v.toFixed(3)); }} />
  </div>;
  if (p.k.typed) return <div class="krow typed" title={p.k.note}>
    <div class="klabel">{p.k.label}{p.k.unit && <span class="ku"> {p.k.unit}</span>}</div>
    {typedCell('a', a)}{typedCell('b', b)}
  </div>;
  return <div class="krow">
    <div class="klabel">{p.k.label}{p.k.unit && <span class="ku"> {p.k.unit}</span>}</div>
    {cell('a', a)}{cell('b', b)}
  </div>;
}

/** One axle seen from behind: tyres on the ground, the body rolled and heaved (exaggerated), wheel loads below. */
function AxleView(p: { r: LabResult; pt: LabPoint; axle: 0 | 1; k: number; title: string; bar: number }) {
  const T = p.r.track_m[p.axle] * 1000;
  const i0 = p.axle * 2;
  const R = 228, w = 190;
  const roll = p.pt.roll_deg * p.k, heave = p.pt.heave_mm * p.k;
  const W = 300, H = 172, s = 0.16;                        // px per mm
  const X = (y: number) => W / 2 - y * s;                  // seen from behind: the car's left on the left
  const Y = (z: number) => 100 - z * s;
  const fzMax = Math.max(...p.r.points.map((q) => Math.max(...q.Fz)), 1);
  const wheel = (side: 0 | 1) => {
    const y = side === 0 ? T / 2 : -T / 2;
    const i = i0 + side;
    const fz = p.pt.Fz[i], u = p.pt.util[i];
    const cam = p.pt.camber_deg[i] * p.k;
    const cls = u >= 0.995 ? 'sat' : u >= 0.9 ? 'near' : '';
    const bar = Math.max(fz, 0) / fzMax * 34;
    return <g>
      <g transform={`rotate(${cam.toFixed(2)} ${X(y)} ${Y(0)})`}>
        <rect x={X(y) - w * s / 2} y={Y(2 * R)} width={w * s} height={2 * R * s} rx={5} class="tyre" />
        <rect x={X(y) - w * s / 2 + 6} y={Y(R + 100)} width={w * s - 12} height={200 * s} class="rim" />
      </g>
      <rect x={X(y) - 9} y={Y(0) + 4} width={18} height={bar} class={'fzbar ' + cls} />
      <text x={X(y)} y={Y(0) + 4 + 34 + 12} text-anchor="middle" class="fzt num">{fz.toFixed(0)} N</text>
      <text x={X(y)} y={Y(0) + 4 + 34 + 24} text-anchor="middle" class={'fzu num ' + cls}>{(Math.min(u, 9.99) * 100).toFixed(0)} % of grip</text>
    </g>;
  };
  // the body and its pickups roll about the roll axis near the ground and heave with the springs
  const bw = Math.min(250, T / 2 - 230);
  const body = `translate(0 ${(-heave * s).toFixed(2)}) rotate(${roll.toFixed(3)} ${X(0)} ${Y(55)})`;
  const arm = (side: 0 | 1, zb: number, zo: number, yb: number) => {
    const sg = side === 0 ? 1 : -1;
    const a = roll * Math.PI / 180;
    // the inboard pickup in the rolled body: rotate about (0, 55) by the roll (screen clockwise = right side down)
    const dy = sg * yb, dz = zb - 55;
    const yy = dy * Math.cos(a) + dz * Math.sin(a), zz = -dy * Math.sin(a) + dz * Math.cos(a) + 55 + heave;
    return <line x1={X(yy)} y1={Y(zz)} x2={X(sg * (T / 2 - 105))} y2={Y(zo)} class="arm" />;
  };
  const torque = p.pt.arb_torque_Nm[p.axle] ?? 0;
  return <svg class="axleview" viewBox={`0 0 ${W} ${H}`} width="100%" role="img" aria-label={`${p.title}: roll ${p.pt.roll_deg.toFixed(2)} degrees`}>
    <line x1={8} x2={W - 8} y1={Y(0)} y2={Y(0)} class="ground" />
    {arm(0, 130, 125, bw)}{arm(1, 130, 125, bw)}{arm(0, 330, 335, bw + 20)}{arm(1, 330, 335, bw + 20)}
    <g transform={body}>
      <rect x={X(bw)} y={Y(440)} width={2 * bw * s} height={330 * s} rx={3} class="chassis" />
      {p.bar > 0 && <><line x1={X(bw - 30)} x2={X(-(bw - 30))} y1={Y(175)} y2={Y(175)} class="arb" style={{ strokeWidth: 2 + Math.min(Math.abs(torque) / 60, 4) }} />
        <text x={X(0)} y={Y(175) - 4} text-anchor="middle" class="arbt num">bar {Math.abs(torque).toFixed(0)} N m</text></>}
      <circle cx={X(0)} cy={Y(p.r.cg_height_m * 1000)} r={3.2} class="cg" />
    </g>
    {wheel(0)}{wheel(1)}
    <text x={8} y={12} class="avt">{p.title}</text>
    <text x={W - 8} y={12} text-anchor="end" class="avt num">{p.pt.travel_mm[i0].toFixed(1)} / {p.pt.travel_mm[i0 + 1].toFixed(1)} mm travel</text>
  </svg>;
}

function SideView(p: { side: SideId }) {
  const r = useLab((s) => s.result[p.side]);
  const ay = useLab((s) => s.ay);
  const k = useLab((s) => s.exaggerate);
  const busy = useLab((s) => s.busy[p.side]);
  const err = useLab((s) => s.sideError[p.side]);
  if (!r) return <div class="labside"><div class="labhead">{SIDE_NAME[p.side]}</div><div class="empty">{err || 'Solving…'}</div></div>;
  const pt = at(r, ay);
  const kp = r.kpi;
  return <div class={'labside ' + p.side} data-testid={`lab-view-${p.side}`}>
    <div class="labhead"><span>{SIDE_NAME[p.side]}</span>
      <span class="num">roll <b data-testid={`lab-roll-${p.side}`}>{fmt(pt.roll_deg, 2)}°</b>, pitch {fmt(pt.pitch_deg, 2)}°</span>
      <span class={'bal ' + kp.limiting_axle} data-testid={`lab-balance-${p.side}`}>{kp.limiting_axle === 'front' ? 'Understeer' : 'Oversteer'} at the limit, {fmt(kp.ay_max_g, 2)} g</span>
      {busy && <span class="muted small">updating…</span>}</div>
    {err && <div class="err small">{err}</div>}
    <AxleView r={r} pt={pt} axle={0} k={k} title="Front axle" bar={kp.k_phi_arb_Nm_per_deg[0]} />
    <AxleView r={r} pt={pt} axle={1} k={k} title="Rear axle" bar={kp.k_phi_arb_Nm_per_deg[1]} />
    <div class="labslip num small">Slip angle front {fmt(pt.slip_front_deg, 2)}°, rear {fmt(pt.slip_rear_deg, 2)}°: {Math.abs(pt.understeer_deg) < 0.02 ? 'neutral' : pt.understeer_deg > 0 ? 'understeer' : 'oversteer'} {fmt(Math.abs(pt.understeer_deg), 2)}°</div>
    {r.notes.map((n) => <div class="small warnnote">{n}</div>)}
  </div>;
}

type Row = { label: string; unit: string; d: number; get: (k: LabKpi) => number | null | undefined; better?: 'high' | 'low'; text?: (k: LabKpi) => string };
const KPIS: Row[] = [
  { label: 'Maximum lateral acceleration', unit: 'g', d: 3, get: (k) => k.ay_max_g, better: 'high' },
  { label: 'Balance at the limit', unit: '', d: 0, get: () => null, text: (k) => (k.limiting_axle === 'front' ? 'understeer' : 'oversteer') },
  { label: 'Grip used by the other axle at the limit', unit: '%', d: 1, get: (k) => 100 * Math.min(k.util_front_at_limit, k.util_rear_at_limit), better: 'high' },
  { label: 'Understeer gradient', unit: 'deg/g', d: 3, get: (k) => k.understeer_gradient_deg_per_g },
  { label: 'Roll gradient', unit: 'deg/g', d: 3, get: (k) => k.roll_gradient_deg_per_g, better: 'low' },
  { label: 'Roll at the limit', unit: 'deg', d: 2, get: (k) => k.roll_at_limit_deg, better: 'low' },
  { label: 'Lateral load transfer, front share', unit: '%', d: 1, get: (k) => k.lltd_front_pct },
  { label: 'Roll stiffness, front share', unit: '%', d: 1, get: (k) => k.k_phi_front_share_pct },
  { label: 'Front roll stiffness, springs + bar', unit: 'N m/deg', d: 0, get: (k) => k.k_phi_springs_Nm_per_deg[0] + k.k_phi_arb_Nm_per_deg[0] },
  { label: 'Rear roll stiffness, springs + bar', unit: 'N m/deg', d: 0, get: (k) => k.k_phi_springs_Nm_per_deg[1] + k.k_phi_arb_Nm_per_deg[1] },
  { label: 'Front ride frequency', unit: 'Hz', d: 2, get: (k) => k.ride_frequency_Hz[0] },
  { label: 'Rear ride frequency', unit: 'Hz', d: 2, get: (k) => k.ride_frequency_Hz[1] },
  { label: 'Front wheel rate', unit: 'N/mm', d: 1, get: (k) => k.wheel_rate_N_per_mm[0] },
  { label: 'Rear wheel rate', unit: 'N/mm', d: 1, get: (k) => k.wheel_rate_N_per_mm[1] },
  { label: 'Inside wheel unloads at', unit: 'g', d: 2, get: (k) => k.wheel_lift_g, better: 'high' },
  { label: 'Maximum braking', unit: 'g', d: 3, get: (k) => k.brake_max_g, better: 'high' },
  { label: 'Maximum traction', unit: 'g', d: 3, get: (k) => k.drive_max_g, better: 'high' },
  { label: 'Pitch gradient under braking', unit: 'deg/g', d: 3, get: (k) => k.pitch_gradient_deg_per_g, better: 'low' },
  { label: 'Downforce at this speed', unit: 'N', d: 0, get: (k) => k.downforce_N },
  { label: 'Ride height lost to downforce, front', unit: 'mm', d: 2, get: (k) => k.aero_sink_mm?.[0], better: 'low' },
  { label: 'Ride height lost to downforce, rear', unit: 'mm', d: 2, get: (k) => k.aero_sink_mm?.[1], better: 'low' },
  { label: 'Static margin (+ understeer)', unit: '% of wheelbase', d: 2, get: (k) => k.static_margin_pct },
  { label: 'Control moment per degree of steer', unit: 'N m/deg', d: 0, get: (k) => k.yaw_control_Nm_per_deg, better: 'high' },
  { label: 'Largest lateral acceleration in trim', unit: 'g', d: 3, get: (k) => k.ymd_ay_trim_g, better: 'high' },
  { label: 'Yaw moment left at the peak (- pushes)', unit: 'N m', d: 0, get: (k) => k.ymd_N_at_peak_Nm },
];

function KpiTable() {
  const a = useLab((s) => s.result.a);
  const b = useLab((s) => s.result.b);
  if (!a || !b) return <div class="empty">Solving both setups…</div>;
  return <table class="findings kpis" data-testid="lab-kpis">
    <thead><tr><th>At {fmt(a.speed_kph, 0)} km/h</th><th style={{ textAlign: 'right' }}>A</th><th style={{ textAlign: 'right' }}>B</th><th style={{ textAlign: 'right' }}>B - A</th></tr></thead>
    <tbody>{KPIS.map((r) => {
      if (r.text) return <tr><td>{r.label}</td><td class="val">{r.text(a.kpi)}</td><td class="val">{r.text(b.kpi)}</td><td /></tr>;
      const va = r.get(a.kpi), vb = r.get(b.kpi);
      if ((va === undefined || va === null) && (vb === undefined || vb === null)) return null;
      const d = va !== null && va !== undefined && vb !== null && vb !== undefined ? vb - va : null;
      const tiny = d !== null && Math.abs(d) < 0.5 * Math.pow(10, -r.d);
      const good = d !== null && !tiny && r.better ? (r.better === 'high' ? d > 0 : d < 0) : null;
      return <tr><td>{r.label}{r.unit && <span class="muted"> ({r.unit})</span>}</td><td class="val">{fmt(va, r.d)}</td><td class="val">{fmt(vb, r.d)}</td>
        <td class={'val ' + (good === null ? '' : good ? 'dgood' : 'dbad')}>{d === null ? '' : tiny ? '0' : (d > 0 ? '+' : '') + d.toFixed(r.d)}</td></tr>;
    })}</tbody>
  </table>;
}

function Charts(p: { view: 'sweep' | 'ymd'; setView: (v: 'sweep' | 'ymd') => void }) {
  const { view, setView } = p;
  const a = useLab((s) => s.result.a);
  const b = useLab((s) => s.result.b);
  const ay = useLab((s) => Math.abs(s.ay));
  const host = useRef<HTMLDivElement>(null);
  const [w, setW] = useState(300);
  useStore((s) => s.theme); useStore((s) => s.systemDark);
  useEffect(() => {
    const el = host.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setW(Math.max(220, Math.floor((el.clientWidth - 8) / 4))));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);
  if (!a || !b) return <div><div class="labcharts" ref={host} /></div>;
  const cA = css('--accent'), cB = css('--roll-centre');
  const x = (r: LabResult) => r.points.map((p) => p.ay_g);
  const two = (f: (p: LabPoint) => number): Series[] => [
    { name: 'A', color: cA, xs: x(a), ys: a.points.map(f) }, { name: 'B', color: cB, xs: x(b), ys: b.points.map(f) }];
  const loads: Series[] = [
    { name: 'A outer front', color: css('--link-lower'), xs: x(a), ys: a.points.map((p) => p.Fz[1]) },
    { name: 'inner front', color: css('--link-upper'), xs: x(a), ys: a.points.map((p) => p.Fz[0]) },
    { name: 'outer rear', color: css('--link-tierod'), xs: x(a), ys: a.points.map((p) => p.Fz[3]) },
    { name: 'inner rear', color: css('--link-rod'), xs: x(a), ys: a.points.map((p) => p.Fz[2]) },
    { name: '', color: css('--link-lower'), xs: x(b), ys: b.points.map((p) => p.Fz[1]), dash: true },
    { name: '', color: css('--link-upper'), xs: x(b), ys: b.points.map((p) => p.Fz[0]), dash: true },
    { name: '', color: css('--link-tierod'), xs: x(b), ys: b.points.map((p) => p.Fz[3]), dash: true },
    { name: '', color: css('--link-rod'), xs: x(b), ys: b.points.map((p) => p.Fz[2]), dash: true }];
  const util: Series[] = [
    { name: 'A front', color: cA, xs: x(a), ys: a.points.map((p) => 100 * Math.max(p.util[0], p.util[1])) },
    { name: 'A rear', color: cA, xs: x(a), ys: a.points.map((p) => 100 * Math.max(p.util[2], p.util[3])), dash: true },
    { name: 'B front', color: cB, xs: x(b), ys: b.points.map((p) => 100 * Math.max(p.util[0], p.util[1])) },
    { name: 'B rear', color: cB, xs: x(b), ys: b.points.map((p) => 100 * Math.max(p.util[2], p.util[3])), dash: true }];
  // yaw moment diagram of one setup: lines of constant steer and lines of constant body slip
  const ymd = (r: LabResult): Series[] => {
    const y = r.ymd;
    if (!y) return [];
    const out: Series[] = [];
    const cD = css('--accent'), cS = css('--link-tierod');
    for (let j = 0; j < y.delta_deg.length; j += 2) out.push({ name: j === 0 ? 'constant steer' : '', color: cD, xs: y.ay_g.map((row) => row[j]), ys: y.N_Nm.map((row) => row[j]) });
    for (let i = 0; i < y.beta_deg.length; i += 2) out.push({ name: i === 0 ? 'constant body slip' : '', color: cS, xs: y.ay_g[i], ys: y.N_Nm[i] });
    return out;
  };
  const held = (r: LabResult) => (r.ymd && Math.abs(r.ymd.ax_g ?? 0) > 0.005 ? `, ${(r.ymd.ax_g ?? 0) < 0 ? 'braking' : 'driving'} at ${fmt(Math.abs(r.ymd.ax_g ?? 0), 2)} g` : '');
  const yA = ymd(a), yB = ymd(b);
  const yMax = Math.max(1, ...[...yA, ...yB].flatMap((q) => q.ys.map((v) => Math.abs(v ?? 0)))) * 1.08;
  const xMax = Math.max(0.5, ...[...yA, ...yB].flatMap((q) => q.xs.map((v) => Math.abs(v)))) * 1.05;
  const range = (r: LabResult) => r.ymd ? `steer ±${fmt(r.ymd.delta_deg[r.ymd.delta_deg.length - 1], 0)}°, body slip ±${fmt(r.ymd.beta_deg[r.ymd.beta_deg.length - 1], 0)}°, lines every ${fmt(2 * (r.ymd.delta_deg[1] - r.ymd.delta_deg[0]), 0)}° and ${fmt(2 * (r.ymd.beta_deg[1] - r.ymd.beta_deg[0]), 1)}°` : '';
  const H = 168;
  const HY = Math.max(240, Math.min(2 * w - 40, window.innerHeight - 300));   // the diagram takes the drawings' place
  const tabs = <div class="ptabs labviewtabs" role="tablist" aria-label="Charts">
    <button role="tab" style={{ whiteSpace: 'nowrap' }} aria-selected={view === 'sweep'} onClick={() => setView('sweep')}>The car and its curves</button>
    <button role="tab" style={{ whiteSpace: 'nowrap' }} aria-selected={view === 'ymd'} data-testid="lab-ymd-tab" onClick={() => setView('ymd')}>Yaw moment diagram</button>
    {view === 'ymd' && <span class="small muted" style={{ marginLeft: '8px', alignSelf: 'center' }}>{a.ymd || b.ymd ? `${range(a.ymd ? a : b)}. The envelope's height is the yaw moment the car can make; where it meets zero on the right is the cornering limit in trim.` : 'Computed when the sliders rest.'}</span>}
  </div>;
  if (view === 'ymd') return <div><>{tabs}</><div class="labcharts" ref={host} data-testid="lab-charts">
    <Chart width={2 * w} height={HY} title={`Setup A: yaw moment (N m) against lateral acceleration (g)${held(a)}`} xLabel="Lateral acceleration (g)" yLabel="N m" series={yA} zero xMin={-xMax} xMax={xMax} yMin={-yMax} yMax={yMax} testid="lab-ymd-a" />
    <Chart width={2 * w} height={HY} title={`Setup B: yaw moment (N m) against lateral acceleration (g)${held(b)}`} xLabel="Lateral acceleration (g)" yLabel="N m" series={yB} zero xMin={-xMax} xMax={xMax} yMin={-yMax} yMax={yMax} testid="lab-ymd-b" />
  </div></div>;
  return <div><>{tabs}</><div class="labcharts" ref={host} data-testid="lab-charts">
    <Chart width={w} height={H} title="Body roll (deg)" xLabel="Lateral acceleration (g)" yLabel="deg" series={two((p) => p.roll_deg)} cursor={ay} zero />
    <Chart width={w} height={H} title="Wheel loads (N), B dashed" xLabel="Lateral acceleration (g)" yLabel="N" series={loads} cursor={ay} zero legend={false} />
    <Chart width={w} height={H} title="Understeer angle (deg)" xLabel="Lateral acceleration (g)" yLabel="deg" series={two((p) => p.understeer_deg)} cursor={ay} zero />
    <Chart width={w} height={H} title="Grip used (%), rear dashed" xLabel="Lateral acceleration (g)" yLabel="%" series={util} cursor={ay} zero yMax={105} legend={false} />
  </div></div>;
}

function Targets() {
  const [roll, setRoll] = useState('');
  const [lltd, setLltd] = useState('');
  const go = (side: SideId) => {
    const r = parseFloat(roll), l = parseFloat(lltd);
    void lab.bars(side, isFinite(r) ? r : null, isFinite(l) ? l : null);
  };
  const any = isFinite(parseFloat(roll)) || isFinite(parseFloat(lltd));     // nothing to solve for until a target is typed
  return <div class="labtargets">
    <div class="shead">Bars for a target</div>
    <label>Roll gradient <input class="field num" data-testid="lab-target-roll" placeholder="0.60" value={roll} onInput={(e) => setRoll((e.target as HTMLInputElement).value)} /> deg/g</label>
    <label>Load transfer, front <input class="field num" data-testid="lab-target-lltd" placeholder="52" value={lltd} onInput={(e) => setLltd((e.target as HTMLInputElement).value)} /> %</label>
    <div class="row2"><button class="btn" data-testid="lab-solve-bars-a" disabled={!any} title={any ? undefined : 'Type a roll gradient, a load transfer share, or both'} onClick={() => go('a')}>Size the bars of A</button>
      <button class="btn" data-testid="lab-solve-bars-b" disabled={!any} title={any ? undefined : 'Type a roll gradient, a load transfer share, or both'} onClick={() => go('b')}>Size the bars of B</button></div>
    <div class="small muted">Either target, or both. The two bars are solved on the full model with this setup's springs.</div>
  </div>;
}

export function SetupLab() {
  const s = useLab((x) => x);
  const [view, setView] = useState<'sweep' | 'ymd'>('sweep');
  const model = useStore((x) => x.model);
  const raf = useRef(0);
  useEffect(() => { if (model) void lab.load(); }, [model?.generation, model?.name]);
  useEffect(() => {
    if (!s.playing) return;
    const t0 = performance.now();
    const tick = (t: number) => {
      const st = lab.get();
      const lim = Math.min(st.result.a?.kpi.ay_max_g ?? 1, st.result.b?.kpi.ay_max_g ?? 1) * 0.95;
      lab.set({ ay: lim * Math.sin((t - t0) / 1000 * 2 * Math.PI / 5) });       // a 5 s slalom, left then right
      raf.current = requestAnimationFrame(tick);
    };
    raf.current = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf.current);
  }, [s.playing]);
  if (!model) return <div class="work lab"><div class="panel" style={{ flex: 1 }}><div class="empty">Open a car to use the Setup lab.</div></div></div>;
  const lim = Math.max(s.result.a?.kpi.ay_max_g ?? 0, s.result.b?.kpi.ay_max_g ?? 0, 0.5);
  return <div class="work lab" data-testid="setup-lab">
    <section class="panel labknobs" aria-label="Setups">
      <div class="phead"><span>Setups</span><span class="muted small">{s.car}</span></div>
      <div class="simscroll">
        {s.error && <div class="err">{s.error}</div>}
        {!s.loaded && !s.error && <div class="empty">Preparing the car (a few seconds the first time)…</div>}
        {s.loaded && <>
          <div class="krow khead"><div class="klabel" /><div class="kcell"><b>A</b><button class="btn link" data-testid="lab-reset-a" onClick={() => lab.reset('a')}>reset</button></div>
            <div class="kcell"><b>B</b><button class="btn link" data-testid="lab-reset-b" onClick={() => lab.reset('b')}>reset</button></div></div>
          {s.knobs.filter((k) => !k.typed).map((k) => <KnobRow k={k} />)}
          {(s.knobs.some((k) => k.typed) || s.typedNotes.length > 0) && <div class="krow ksub" data-testid="lab-typed-head">
            <div class="klabel"><b>Alignment and tyre</b><span class="ku"> type a value, Enter applies it</span></div></div>}
          {s.knobs.filter((k) => k.typed).map((k) => <KnobRow k={k} />)}
          {s.knobs.some((k) => k.group === 'alignment') && <div class="small muted labnote">A new camber or ride height is solved to the car's shims and rod turns, then the corner is mapped again: a few seconds the first time, at once after that.</div>}
          {s.typedNotes.map((n) => <div class="small muted labnote" data-testid="lab-typed-note">{n}</div>)}
          <div class="labacts">
            <button class="btn" data-testid="lab-copy-ab" onClick={() => lab.copy('a', 'b')}>Copy A to B</button>
            <button class="btn" data-testid="lab-copy-ba" onClick={() => lab.copy('b', 'a')}>Copy B to A</button>
            <button class="btn" data-testid="lab-send-b" title="Make setup B the Simulation tab's setup, to run it on a track" onClick={() => void lab.sendToSimulation('b')}>Send B to Simulation</button>
          </div>
          <Targets />
          <BarSizer />
          {s.message && <div class="small labmsg" role="status" data-testid="lab-message">{s.message}</div>}
          {(['a', 'b'] as SideId[]).map((sd) => s.result[sd]?.alignment ? <div class="small labalign" data-testid={`lab-alignment-${sd}`}><b>{sd.toUpperCase()}</b> is set with {s.result[sd]!.alignment}.</div> : null)}
          <div class="small muted labfoot">
            An anti-roll bar is the roll stiffness it adds to its axle. Geometry: {s.geometry}. Tyre: {String(s.tyre?.file ?? 'the setup tyre').split(/[\\/]/).pop()}{s.tyre?.synthetic ? ' (synthetic: load your own .tir in the Simulation tab)' : ''}.
            {s.assumed > 0 && <> {s.assumed} values of this setup are assumed (Simulation tab, Setup).</>}
          </div>
        </>}
      </div>
    </section>
    <div class="center">
      <section class={'panel labstage' + (view === 'ymd' ? ' folded' : '')} aria-label="Live view">
        <div class="labbar">
          <button class="btn" data-testid="lab-play" aria-pressed={s.playing} onClick={() => lab.set({ playing: !s.playing })}><Icon name={s.playing ? 'player-pause' : 'player-play'} size={13} />{s.playing ? 'Stop' : 'Play a slalom'}</button>
          <label class="grow">Lateral acceleration
            <input type="range" min={-lim} max={lim} step={0.005} value={s.ay} data-testid="lab-ay" aria-label="Lateral acceleration in g"
              onInput={(e) => lab.set({ ay: parseFloat((e.target as HTMLInputElement).value), playing: false })} />
            <span class="num ayv" data-testid="lab-ay-value">{fmt(s.ay, 2)} g {Math.abs(s.ay) < 0.005 ? '' : s.ay > 0 ? '(left turn)' : '(right turn)'}</span></label>
          <label>Speed <input class="field num" style={{ width: '48px' }} data-testid="lab-speed" value={String(s.speed)}
            onChange={(e) => { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v) && v >= 5 && v <= 200) lab.setCondition({ speed: v }); }} /> km/h</label>
          <label title="A longitudinal acceleration held through the corner: negative is braking (trail braking), positive is power on">Braking or power
            <input class="field num" style={{ width: '48px' }} data-testid="lab-ax" value={String(s.ax)}
              onChange={(e) => { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v) && v >= -3 && v <= 2) lab.setCondition({ ax: v }); }} /> g</label>
          <label title="The drawing exaggerates roll, heave and camber by this factor. The numbers are the real values.">Motion drawn x
            <select class="field" value={String(s.exaggerate)} onChange={(e) => lab.set({ exaggerate: parseFloat((e.target as HTMLSelectElement).value) })}>
              {[1, 3, 6, 10].map((v) => <option value={String(v)}>{v}</option>)}</select></label>
        </div>
        {view === 'sweep' && <div class="labviews"><SideView side="a" /><SideView side="b" /></div>}
      </section>
      <section class={'panel labbottom' + (view === 'ymd' ? ' grown' : '')} aria-label="Charts">
        <Charts view={view} setView={setView} />
      </section>
    </div>
    <section class="panel labkpi" aria-label="Numbers">
      <div class="phead"><span>A against B</span></div>
      <div class="simscroll">
        <KpiTable />
        <div class="small muted labfoot">Steady state: the attitude the car settles to at each acceleration, on the simulation's own model (exact corner kinematics, the setup's tyre and aero).
          Overshoot, damping and the driver need a run in the Simulation tab.
          <button class="btn link" onClick={() => store.set({ tab: 'simulation' })}>Open Simulation</button></div>
      </div>
    </section>
  </div>;
}
