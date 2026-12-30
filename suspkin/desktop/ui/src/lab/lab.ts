// Setup lab state: two setups (A and B) of the open car, each a set of knob values, solved by the engine
// (dynamics/lab.py) whenever a value changes. The state lives here, not in the component, so leaving the tab and
// coming back keeps both setups.
import { useEffect, useState } from 'preact/hooks';
import { api } from '../api';
import { pushUndo, store } from '../store';
import { recordSetupChange } from '../sim/simapi';

/** A knob. ``typed`` knobs (camber, ride height, tyre pressure) are fields without a slider: a new value costs
 * seconds (the corner maps of a new alignment), so it is applied when typed, not while dragging. */
export type Knob = { id: string; label: string; unit: string; min: number; max: number; step: number; value: number;
  typed?: boolean; group?: 'alignment' | 'tyre'; note?: string };
export type LabPoint = { ay_g: number; ax_g: number; roll_deg: number; pitch_deg: number; heave_mm: number; Fz: number[]; travel_mm: number[];
  damper_mm: number[]; camber_deg: number[]; util: number[]; arb_torque_Nm: number[]; arb_twist_deg: number[]; slip_front_deg: number;
  slip_rear_deg: number; sat_front: boolean; sat_rear: boolean; understeer_deg: number };
export type LabKpi = { ay_max_g: number; limiting_axle: 'front' | 'rear'; balance: string; util_front_at_limit: number; util_rear_at_limit: number;
  understeer_gradient_deg_per_g: number | null; roll_gradient_deg_per_g: number | null; lltd_front_pct: number | null; ref_g: number;
  roll_at_limit_deg: number; k_phi_springs_Nm_per_deg: number[]; k_phi_arb_Nm_per_deg: number[]; k_phi_front_share_pct: number | null;
  wheel_rate_N_per_mm: number[]; ride_frequency_Hz: number[]; wheel_lift_g: number | null; arb_bar_Nm_per_deg: number[];
  arb_lever_assumed: boolean[]; mass_kg: number; static_Fz_N: number[]; downforce_N: number; brake_max_g?: number; drive_max_g?: number;
  pitch_gradient_deg_per_g?: number | null; static_margin_pct?: number | null; yaw_control_Nm_per_deg?: number | null;
  aero_sink_mm?: number[]; heave_rate_N_per_mm?: number[];
  yaw_stability_Nm_per_deg?: number | null; ymd_ay_trim_g?: number | null; ymd_N_at_peak_Nm?: number | null };
export type Ymd = { beta_deg: number[]; delta_deg: number[]; ay_g: number[][]; N_Nm: number[][]; ay_trim_g: number; ax_g?: number };
export type LabResult = { speed_kph: number; ax_g: number; points: LabPoint[]; kpi: LabKpi; notes: string[]; wheelbase_m: number;
  track_m: number[]; cg_height_m: number; full: boolean; ymd?: Ymd | null;
  /** with a camber or ride height knob changed: what the adjusters were set to for it */
  alignment?: string };
export type SideId = 'a' | 'b';
export type LabState = {
  loaded: boolean; loading: boolean; error: string; car: string; geometry: string; tyre: any; assumed: number;
  knobs: Knob[]; base: Record<string, number>; typedNotes: string[];
  values: Record<SideId, Record<string, number>>;
  result: Record<SideId, LabResult | null>;
  busy: Record<SideId, boolean>;
  sideError: Record<SideId, string>;
  speed: number; ax: number; ay: number; playing: boolean; exaggerate: number;
  message: string;
};

type L = () => void;
class LabStore {
  s: LabState = { loaded: false, loading: false, error: '', car: '', geometry: '', tyre: null, assumed: 0, knobs: [], base: {}, typedNotes: [],
    values: { a: {}, b: {} }, result: { a: null, b: null }, busy: { a: false, b: false }, sideError: { a: '', b: '' },
    speed: 50, ax: 0, ay: 0, playing: false, exaggerate: 6, message: '' };
  private ls = new Set<L>();
  private seq: Record<SideId, number> = { a: 0, b: 0 };
  private timers: Record<string, any> = {};
  get() { return this.s; }
  set(p: Partial<LabState>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }

  /** The knobs with the car's own values. A keeps the car's values; B keeps what the user changed on it. */
  async load() {
    if (this.s.loading) return;
    this.set({ loading: true, error: '' });
    try {
      const st = await api<any>('/api/lab/state');
      const base: Record<string, number> = {};
      (st.knobs as Knob[]).forEach((k) => { base[k.id] = k.value; });
      const old = this.s;
      const keep = (side: SideId) => {
        const out = { ...base };
        if (old.loaded && old.car === st.car) {
          for (const k of Object.keys(base)) if (old.values[side][k] !== undefined && old.values[side][k] !== old.base[k]) out[k] = old.values[side][k];
        }
        return out;
      };
      this.set({ loaded: true, loading: false, car: st.car, geometry: st.geometry, tyre: st.tyre, assumed: st.assumed_count, knobs: st.knobs, base, typedNotes: st.typed_notes ?? [],
        values: { a: keep('a'), b: keep('b') } });
      this.solve('a', true); this.solve('b', true);
    } catch (e: any) { this.set({ loading: false, error: e.message }); }
  }

  changes(side: SideId): Record<string, number> {
    const out: Record<string, number> = {};
    for (const [k, v] of Object.entries(this.s.values[side])) if (v !== this.s.base[k]) out[k] = v;
    return out;
  }

  setKnob(side: SideId, id: string, v: number) {
    const before = this.s.values[side];
    if (before[id] === v) return;
    const after = { ...before, [id]: v };
    this.set({ values: { ...this.s.values, [side]: after } });
    this.record(side, before, after, id);
    // a typed knob is a new alignment (seconds of work): one full solve, no quick one first
    if (this.s.knobs.find((k) => k.id === id)?.typed) { clearTimeout(this.timers[side + 'q']); clearTimeout(this.timers[side + 'f']); void this.solve(side, true); }
    else this.schedule(side);
  }

  /** The camber and ride height knobs of a setup that differ from the car's: ``{front: {target: value}, rear: …}``. */
  alignmentChanges(side: SideId): Record<'front' | 'rear', Record<string, number>> {
    const out: Record<'front' | 'rear', Record<string, number>> = { front: {}, rear: {} };
    const map: Record<string, ['front' | 'rear', string]> = { camber_front: ['front', 'camber_deg'], camber_rear: ['rear', 'camber_deg'],
      ride_front: ['front', 'ride_height_mm'], ride_rear: ['rear', 'ride_height_mm'] };
    for (const [k, v] of Object.entries(this.changes(side))) if (map[k]) out[map[k][0]][map[k][1]] = v;
    return out;
  }

  /** A lab change on the app's undo stack (Ctrl+Z). A slider dragged, or a value stepped several times within a
   * second, is one step: the entry keeps the first "before" and the last "after". */
  private record(side: SideId, before: Record<string, number>, after: Record<string, number>, knob?: string, label?: string) {
    const st = store.get();
    const last = st.undo[st.undo.length - 1];
    const now = Date.now();
    if (knob && last?.kind === 'lab' && last.side === side && last.knob === knob && now - (last.at ?? 0) < 1000 && !st.redo.length) {
      store.set({ undo: [...st.undo.slice(0, -1), { ...last, after, at: now }] });
      return;
    }
    const k = knob ? this.s.knobs.find((x) => x.id === knob) : null;
    pushUndo({ kind: 'lab', side, knob, at: now, before, after, label: label ?? `${k ? k.label.toLowerCase() : 'values'} of setup ${side.toUpperCase()}` });
  }

  /** One setup's values put back (undo, redo). */
  restore(side: SideId, values: Record<string, number>) {
    // only the knobs this car has: a value of a knob that is gone is dropped, a new knob keeps the car's value
    const v = { ...this.s.base };
    for (const k of Object.keys(v)) if (values[k] !== undefined) v[k] = values[k];
    this.set({ values: { ...this.s.values, [side]: v } });
    this.solve(side, true);
  }

  setCondition(p: { speed?: number; ax?: number }) {
    this.set(p);
    this.schedule('a'); this.schedule('b');
  }

  /** A quick solve at once (while a slider moves), the full one (finer sweep, braking and traction) when it rests. */
  schedule(side: SideId) {
    clearTimeout(this.timers[side + 'q']); clearTimeout(this.timers[side + 'f']);
    this.timers[side + 'q'] = setTimeout(() => this.solve(side, false), 90);
    this.timers[side + 'f'] = setTimeout(() => this.solve(side, true), 800);
  }

  async solve(side: SideId, full: boolean) {
    const n = ++this.seq[side];
    this.set({ busy: { ...this.s.busy, [side]: true } });
    try {
      const r = await api<LabResult>('/api/lab/solve', { changes: this.changes(side), speed_kph: this.s.speed, ax_g: this.s.ax, n: full ? 17 : 9, longitudinal: full });
      if (n !== this.seq[side]) return;                    // a newer request is on its way
      this.set({ result: { ...this.s.result, [side]: { ...r, full } }, sideError: { ...this.s.sideError, [side]: '' } });
    } catch (e: any) {
      if (n === this.seq[side]) this.set({ sideError: { ...this.s.sideError, [side]: e.message } });
    } finally {
      if (n === this.seq[side]) this.set({ busy: { ...this.s.busy, [side]: false } });
    }
  }

  copy(from: SideId, to: SideId) {
    const before = this.s.values[to], after = { ...this.s.values[from] };
    this.set({ values: { ...this.s.values, [to]: after } });
    this.record(to, before, after, undefined, `setup ${from.toUpperCase()} copied to ${to.toUpperCase()}`);
    this.solve(to, true);
  }

  reset(side: SideId) {
    const before = this.s.values[side], after = { ...this.s.base };
    this.set({ values: { ...this.s.values, [side]: after } });
    this.record(side, before, after, undefined, `setup ${side.toUpperCase()} reset to the car`);
    this.solve(side, true);
  }

  async bars(side: SideId, roll: number | null, lltd: number | null) {
    this.set({ message: 'Solving the bars…' });
    try {
      const ch = this.changes(side);
      const r = await api<any>('/api/lab/arb_targets', { changes: ch, roll_gradient: roll, lltd_pct: lltd, speed_kph: this.s.speed });
      const kn = (id: string, v: number) => { const k = this.s.knobs.find((x) => x.id === id)!; return Math.min(Math.max(Math.round(v / k.step) * k.step, k.min), k.max); };
      const before = this.s.values[side], after = { ...before, arb_front: kn('arb_front', r.arb_front), arb_rear: kn('arb_rear', r.arb_rear) };
      this.record(side, before, after, undefined, `bars of setup ${side.toUpperCase()} solved for the targets`);
      this.set({ values: { ...this.s.values, [side]: after },
        message: r.ok ? `Setup ${side.toUpperCase()}: front bar ${r.arb_front.toFixed(0)} and rear bar ${r.arb_rear.toFixed(0)} N m/deg give ${r.roll_gradient_deg_per_g.toFixed(2)} deg/g and ${r.lltd_front_pct.toFixed(1)} % front.`
          : r.message });
      this.solve(side, true);
    } catch (e: any) { this.set({ message: e.message }); }
  }

  /** Setup values go into the Simulation tab's setup; camber and ride height are the car's alignment, so they are
   * set there (Kinematics, Alignment: the shims and rod turns), which is the geometry the simulation runs. Each
   * part is one undo step. */
  async sendToSimulation(side: SideId) {
    try {
      const S = side.toUpperCase();
      const r = await api<any>('/api/lab/apply', { changes: this.changes(side) });
      recordSetupChange(r.undo, `setup ${S} sent to the Simulation tab`);
      const al = this.alignmentChanges(side);
      let aligned = 0;
      const { alignApi } = await import('../align');
      for (const [axle, corner] of [['front', 'FL'], ['rear', 'RL']] as const) {
        if (!Object.keys(al[axle]).length) continue;
        if (await alignApi.act({ action: 'solve', corner, targets: al[axle] }, true, `Setup ${S}: ${axle} alignment set`)) aligned += Object.keys(al[axle]).length;
        else { this.set({ message: `Setup ${S}: the ${axle} alignment was refused. ${(await import('../align')).align.get().error ?? ''}` }); await this.load(); return; }
      }
      const n = r.changed.length;
      this.set({ message: n || aligned
        ? `Setup ${S} is now what the Simulation tab runs${n ? ` (${n} setup value${n > 1 ? 's' : ''}` : ' ('}${n && aligned ? ', ' : ''}${aligned ? `${aligned} alignment value${aligned > 1 ? 's' : ''} set on the car` : ''}). It is the lab's baseline from here on.`
        : 'Nothing to send: this setup is the Simulation setup already.' });
      await this.load();
    } catch (e: any) { this.set({ message: e.message }); }
  }
}

export const lab = new LabStore();
(window as any).__lab = lab;

export function useLab<T>(sel: (s: LabState) => T): T {
  const [v, setV] = useState(() => sel(lab.get()));
  useEffect(() => { const l = () => { const n = sel(lab.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = lab.sub(l); l(); return un; }, []);
  return v;
}

/** The sweep's values at a lateral acceleration (g, signed: + = left turn). A right turn is the mirrored left turn. */
export function at(r: LabResult, ay: number): LabPoint {
  const pts = r.points;
  const a = Math.min(Math.abs(ay), pts[pts.length - 1].ay_g);
  let i = 0;
  while (i < pts.length - 2 && pts[i + 1].ay_g < a) i++;
  const p = pts[i], q = pts[Math.min(i + 1, pts.length - 1)];
  const t = q.ay_g > p.ay_g ? (a - p.ay_g) / (q.ay_g - p.ay_g) : 0;
  const mix = (x: number, y: number) => x + (y - x) * t;
  const arr = (k: 'Fz' | 'travel_mm' | 'damper_mm' | 'camber_deg' | 'util' | 'arb_torque_Nm' | 'arb_twist_deg') => p[k].map((x, j) => mix(x, q[k][j]));
  const out: LabPoint = { ay_g: a, ax_g: p.ax_g, roll_deg: mix(p.roll_deg, q.roll_deg), pitch_deg: mix(p.pitch_deg, q.pitch_deg), heave_mm: mix(p.heave_mm, q.heave_mm),
    Fz: arr('Fz'), travel_mm: arr('travel_mm'), damper_mm: arr('damper_mm'), camber_deg: arr('camber_deg'), util: arr('util'),
    arb_torque_Nm: arr('arb_torque_Nm'), arb_twist_deg: arr('arb_twist_deg'), slip_front_deg: mix(p.slip_front_deg, q.slip_front_deg),
    slip_rear_deg: mix(p.slip_rear_deg, q.slip_rear_deg), sat_front: t > 0.5 ? q.sat_front : p.sat_front, sat_rear: t > 0.5 ? q.sat_rear : p.sat_rear,
    understeer_deg: mix(p.understeer_deg, q.understeer_deg) };
  if (ay < 0) {
    const sw = (v: number[]) => [v[1], v[0], v[3], v[2]];
    out.ay_g = -a; out.roll_deg = -out.roll_deg;
    out.Fz = sw(out.Fz); out.travel_mm = sw(out.travel_mm); out.damper_mm = sw(out.damper_mm); out.util = sw(out.util);
    out.camber_deg = sw(out.camber_deg).map((c) => -c);
    out.arb_torque_Nm = out.arb_torque_Nm.map((x) => -x); out.arb_twist_deg = out.arb_twist_deg.map((x) => -x);
  }
  return out;
}
