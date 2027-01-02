// Orthographic 2D views next to the 3D view: "Front view, instant centres" (the active axle, both corners) and
// "Side view, anti geometry" (the active corner). Drawn from the engine's points and its front / side view
// outputs (geometry2d.ts, the same numbers as the Properties panel); they follow every drag frame.
import { useEffect, useRef, useState } from 'preact/hooks';
import { cornerIC, icRows, type CornerIC } from '../geometry2d';
import { ghostPoints, useCmp } from '../compare';
import { kin } from '../kin';
import { AXLE_OF, CORNER_NAME, fmt, useStore, type Corner, type Model, type Points } from '../store';

const FAM: Record<string, string> = { lower: 'var(--link-lower)', upper: 'var(--link-upper)', tierod: 'var(--link-tierod)',
  rod: 'var(--link-rod)', rocker: 'var(--link-rod)', damper: 'var(--link-rod)', rocker_axis: 'var(--link-rod)',
  upright: 'var(--upright)', spindle: 'var(--upright)' };

type P2 = [number, number];
type Map2 = { x: (u: number) => number; y: (z: number) => number; k: number; box: [number, number, number, number] };

function useSize(): [any, { w: number; h: number }] {
  const ref = useRef<HTMLDivElement>(null);
  const [s, setS] = useState({ w: 300, h: 200 });
  useEffect(() => {
    const ro = new ResizeObserver(() => { const el = ref.current; if (el) setS({ w: el.clientWidth, h: el.clientHeight }); });
    if (ref.current) ro.observe(ref.current);
    return () => ro.disconnect();
  }, []);
  return [ref, s];
}

/** Fit a box (u right, z up; mm) into w x h pixels with a margin; u is mirrored when ``flip``. */
function fit(us: number[], zs: number[], w: number, h: number, flip: boolean): Map2 {
  let u0 = Math.min(...us), u1 = Math.max(...us), z0 = Math.min(...zs), z1 = Math.max(...zs);
  const pad = 0.08 * Math.max(u1 - u0, z1 - z0, 100);
  u0 -= pad; u1 += pad; z0 -= pad; z1 += pad;
  const k = Math.min((w - 16) / (u1 - u0), (h - 16) / (z1 - z0));
  const cu = (u0 + u1) / 2, cz = (z0 + z1) / 2;
  return { k, box: [u0, u1, z0, z1],
    x: (u) => w / 2 + (flip ? -1 : 1) * (u - cu) * k, y: (z) => h / 2 - (z - cz) * k };
}

/** Clip the ray from a towards b to the drawing box (for a centre far off the view). */
function toward(a: P2, b: P2, box: [number, number, number, number]): P2 {
  const [u0, u1, z0, z1] = box;
  const du = b[0] - a[0], dz = b[1] - a[1];
  let t = 1;
  if (b[0] < u0 && du) t = Math.min(t, (u0 - a[0]) / du); if (b[0] > u1 && du) t = Math.min(t, (u1 - a[0]) / du);
  if (b[1] < z0 && dz) t = Math.min(t, (z0 - a[1]) / dz); if (b[1] > z1 && dz) t = Math.min(t, (z1 - a[1]) / dz);
  return [a[0] + du * Math.max(0, t), a[1] + dz * Math.max(0, t)];
}
/** A construction line through ``p`` along ``d``, across the drawing box (a centre at infinity: parallel lines). */
function across(p: P2, d: P2, box: [number, number, number, number]): [P2, P2] {
  const n = Math.hypot(d[0], d[1]) || 1, e: P2 = [d[0] / n * 1e5, d[1] / n * 1e5];
  return [toward(p, [p[0] - e[0], p[1] - e[1]], box), toward(p, [p[0] + e[0], p[1] + e[1]], box)];
}
const inside = (p: P2, box: [number, number, number, number]) => p[0] >= box[0] && p[0] <= box[1] && p[1] >= box[2] && p[1] <= box[3];

/** The compared design (B) at its design pose: dashed, in the compare colour. */
function GhostLinks(p: { model: Model; c: Corner; m: Map2; proj: (q: number[]) => P2 }) {
  const ax = p.model.axles[AXLE_OF[p.c]];
  const pts = ghostPoints(p.model, p.c);
  const out: any[] = [];
  for (const l of ax.links) {
    const a = pts[l.a], b = pts[l.b];
    if (!a || !b) continue;
    const A = p.proj(a), B = p.proj(b);
    out.push(<line x1={p.m.x(A[0])} y1={p.m.y(A[1])} x2={p.m.x(B[0])} y2={p.m.y(B[1])} stroke="var(--compare)" stroke-width="1.3" stroke-dasharray="5 3" />);
  }
  return <g data-testid={`v2d-ghost-${p.c}`}>{out}</g>;
}

function Links(p: { model: Model; c: Corner; pts: Points; m: Map2; proj: (q: number[]) => P2 }) {
  const ax = p.model.axles[AXLE_OF[p.c]];
  const out: any[] = [];
  for (const l of ax.links) {
    const a = p.pts[l.a], b = p.pts[l.b];
    if (!a || !b) continue;
    const A = p.proj(a), B = p.proj(b);
    out.push(<line x1={p.m.x(A[0])} y1={p.m.y(A[1])} x2={p.m.x(B[0])} y2={p.m.y(B[1])} stroke={FAM[l.family] ?? 'var(--link-rod)'}
      stroke-width={l.family === 'damper' ? 4 : 2} stroke-linecap="round" />);
  }
  for (const [k, info] of Object.entries(ax.points)) {
    const q = p.pts[k];
    if (!q || k === 'CP') continue;
    const Q = p.proj(q), x = p.m.x(Q[0]), y = p.m.y(Q[1]);
    const col = FAM[info.family] ?? 'var(--upright)';
    out.push(info.kind === 'inboard' ? <rect x={x - 3} y={y - 3} width="6" height="6" fill="var(--point-fill)" stroke={col} stroke-width="1.5" />
      : <circle cx={x} cy={y} r="3" fill="var(--point-fill)" stroke={col} stroke-width="1.5" />);
  }
  return <g>{out}</g>;
}

function Marker(p: { x: number; y: number; kind: 'ic' | 'rc' }) {
  return p.kind === 'rc'
    ? <g stroke="var(--roll-centre)" stroke-width="1.5" fill="none"><circle cx={p.x} cy={p.y} r="6" /><path d={`M${p.x - 9} ${p.y}h18M${p.x} ${p.y - 9}v18`} /></g>
    : <g stroke="var(--accent)" stroke-width="1.5" fill="var(--surface)"><circle cx={p.x} cy={p.y} r="4" /></g>;
}

const SHORT: Record<string, string> = { fvic_y: 'IC y', fvic_z: 'IC z', svic_x: 'IC x', svic_z: 'IC z', krc_z: 'RC height' };

function Values(p: { rows: [string, string, string, string][]; keys: string[]; extra?: [string, string, string, string][] }) {
  const rows = [...p.rows.filter((r) => p.keys.includes(r[1])), ...(p.extra ?? [])]
    .map(([l, k, v, u]) => [SHORT[k] ?? l.replace(' (full share)', ''), k, v, u, l] as [string, string, string, string, string]);
  const full = p.rows.some((r) => p.keys.includes(r[1]) && r[0].includes('(full share)'));
  return <div class="v2d-values num">
    {rows.map(([l, k, v, u, long]) => <div title={long}><span>{l}</span><b data-testid={`v2d-${k}`}>{v}</b><i>{v === 'undriven' || v === 'at infinity' ? '' : u}</i></div>)}
    {full && <div class="muted" style={{ gridColumn: '1 / -1', display: 'block' }}>Anti values for this axle taking the whole force (full share)</div>}
  </div>;
}

function wheelOutline(pts: Points, R: number, W: number, spin: number, proj: (q: number[]) => P2): P2[] | null {
  const wc = pts.WC, sp = pts.SP;
  if (!wc || !sp) return null;
  const a = [sp[0] - wc[0], sp[1] - wc[1], sp[2] - wc[2]].map((x) => x * spin);
  const n = Math.hypot(...a); const A = a.map((x) => x / n);
  const C = proj(wc), Ap = proj([wc[0] + A[0], wc[1] + A[1], wc[2] + A[2]]);
  const au = Ap[0] - C[0], az = Ap[1] - C[1];
  const L = Math.hypot(au, az) || 1;
  const e: P2 = [au / L, az / L], r: P2 = [-e[1], e[0]];
  const s = L;                                    // in-plane length of the unit axis: W/2 projects to W/2 * s
  const corner = (i: number, j: number): P2 => [C[0] + i * e[0] * W / 2 * s + j * r[0] * R, C[1] + i * e[1] * W / 2 * s + j * r[1] * R];
  return [corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)];
}

export function FrontView() {
  const model = useStore((s) => s.model);
  const active = useStore((s) => s.active);
  const readouts = useStore((s) => s.readouts);
  const bump = useStore((s) => s.bump);
  const rack = useStore((s) => s.rack);
  const roll = useStore((s) => s.roll);
  useStore((s) => s.theme);
  const cmpModel = useCmp((s) => s.model);
  const [ref, size] = useSize();
  if (!model) return null;
  const axle = AXLE_OF[active];
  const cs: Corner[] = axle === 'front' ? ['FL', 'FR'] : ['RL', 'RR'];
  const proj = (q: number[]): P2 => [q[1], q[2]];
  const ics = cs.map((c) => cornerIC(model, c, readouts[c]));
  const us: number[] = [0], zs: number[] = [0];
  const W = model.axles[axle].wheel;
  for (const c of cs) for (const [k, q] of Object.entries(kin.points[c] ?? {})) if (q && k !== 'SP') { us.push(q[1]); zs.push(q[2]); }
  for (const c of cs) { const wc = kin.points[c]?.WC; if (wc) { us.push(wc[1] + Math.sign(wc[1]) * W.width_mm * 0.6); zs.push(wc[2] + W.radius_mm); } }
  const sym = Math.abs(bump[cs[0]] - bump[cs[1]]) < 1e-9 && (rack === 0 || !model.axles[axle].has_rack) && roll === 0;
  // the engine's kinematic roll centre: of the axle in symmetric heave (corner solves), or of the rolled car (vehicle
  // pose, body frame); a single wheel moved has neither, so none is drawn
  const rc = sym || roll !== 0 ? ics[0]?.krc : null;
  const rcRaw = sym || roll !== 0 ? readouts[cs[0]]?.krc_z_mm ?? null : null;
  if (rc) { us.push(rc.y); zs.push(rc.z); }
  const m = fit(us, zs, size.w, size.h, false);
  const ic0 = ics[cs.indexOf(active)];
  const body: any[] = [];
  const X = (p: P2) => m.x(p[0]), Y = (p: P2) => m.y(p[1]);
  // ground
  body.push(<line x1={0} x2={size.w} y1={m.y(0)} y2={m.y(0)} stroke="var(--ground-line)" stroke-width="1" />);
  body.push(<line x1={m.x(0)} x2={m.x(0)} y1={0} y2={size.h} stroke="var(--cube-edge)" stroke-width="1" stroke-dasharray="2 4" />);
  cs.forEach((c, i) => {
    const pts = kin.points[c];
    if (!pts) return;
    const out = wheelOutline(pts, W.radius_mm, W.tyre.section_width_mm, W.spin_sign, proj);
    if (out) body.push(<polygon points={out.map((p) => `${X(p)},${Y(p)}`).join(' ')} fill="var(--tyre)" fill-opacity="0.18" stroke="var(--tyre-edge)" stroke-width="1" />);
    const ic = ics[i];
    const cp = ic?.cp, icp = ic?.fvic;
    if (cp && ic?.fvicInfinity && ic.fvicDir) {
      // instant centre at infinity: the ball-joint and swing-arm lines are parallel
      const d: P2 = [ic.fvicDir.y, ic.fvicDir.z];
      for (const [k, col, dash] of [['UBJ', 'var(--text-3)', '4 3'], ['LBJ', 'var(--text-3)', '4 3'], ['CP', 'var(--roll-centre)', '']] as const) {
        const q = k === 'CP' ? [0, cp.y, cp.z] : pts[k]; if (!q) continue;
        const [a, b] = across([q[1], q[2]], d, m.box);
        body.push(<line x1={X(a)} y1={Y(a)} x2={X(b)} y2={Y(b)} stroke={col} stroke-width={k === 'CP' ? 1.2 : 1} stroke-dasharray={dash} />);
      }
      body.push(<text x={X([cp.y, cp.z]) + (cp.y > 0 ? -90 : 6)} y={Y([cp.y, cp.z]) - 8} class="v2d-t" data-testid={`v2d-ic-inf-${c}`}>IC at infinity</text>);
    }
    if (cp && icp) {
      // construction: both ball joints to the IC, then the swing-arm line from the contact patch through the IC
      for (const k of ['UBJ', 'LBJ']) {
        const q = pts[k]; if (!q) continue;
        const a: P2 = [q[1], q[2]], b = toward(a, [icp.y, icp.z], m.box);
        body.push(<line x1={X(a)} y1={Y(a)} x2={X(b)} y2={Y(b)} stroke="var(--text-3)" stroke-width="1" stroke-dasharray="4 3" />);
      }
      const a: P2 = [cp.y, cp.z];
      const dir: P2 = [icp.y - cp.y, icp.z - cp.z];
      const far: P2 = [cp.y + dir[0] * 3, cp.z + dir[1] * 3];
      const b = toward(a, far, m.box);
      body.push(<line x1={X(a)} y1={Y(a)} x2={X(b)} y2={Y(b)} stroke="var(--roll-centre)" stroke-width="1.2" />);
      const ip: P2 = [icp.y, icp.z];
      if (inside(ip, m.box)) body.push(<g data-testid={`v2d-ic-${c}`}><Marker x={X(ip)} y={Y(ip)} kind="ic" />
        <text x={X(ip) + 7} y={Y(ip) - 6} class="v2d-t">IC {c}</text></g>);
    }
    body.push(<Links model={model} c={c} pts={pts} m={m} proj={proj} />);
    if (cmpModel) body.push(<GhostLinks model={cmpModel} c={c} m={m} proj={proj} />);
  });
  if (rc) body.push(<g data-testid="v2d-rc"><Marker x={m.x(rc.y)} y={m.y(rc.z)} kind="rc" /><text x={m.x(rc.y) + 9} y={m.y(rc.z) + 14} class="v2d-t">RC</text></g>);
  const rows = icRows(ic0);
  const extra: [string, string, string, string][] = [['Roll-centre height', 'krc_z', rc ? fmt(rcRaw, 2) : 'one wheel moved', rc ? 'mm' : '']];
  const rcNote = roll !== 0 ? 'Roll centre of the rolled car, body frame (z above the static ground).'
    : !sym ? 'No roll centre: the two wheels are at different bumps. Use Roll for the rolled car.' : '';
  return <section class="v2d" aria-label="Front view, instant centres" data-testid="view-front">
    <div class="phead">Front view, instant centres<span class="muted" style={{ fontWeight: 400 }}>{axle === 'front' ? 'Front axle' : 'Rear axle'}, from the front</span></div>
    <div class="v2d-host" ref={ref}>
      <svg width={size.w} height={size.h} role="img" aria-label="Front view of the axle with instant centres and roll centre">{body}</svg>
    </div>
    <Values rows={rows} keys={['fvic_y', 'fvic_z']} extra={extra} />
    {rcNote && <div class="v2d-foot muted" data-testid="v2d-rc-note">{rcNote}</div>}
  </section>;
}

export function SideView() {
  const model = useStore((s) => s.model);
  const active = useStore((s) => s.active);
  const ro = useStore((s) => s.readouts[s.active]);
  useStore((s) => s.bump);
  useStore((s) => s.roll);
  useStore((s) => s.theme);
  const cmpModel = useCmp((s) => s.model);
  const [ref, size] = useSize();
  if (!model) return null;
  const c = active;
  const axle = AXLE_OF[c];
  const pts = kin.points[c];
  const W = model.axles[axle].wheel;
  const anti = model.axles[axle].anti;
  const ic: CornerIC | null = cornerIC(model, c, ro);
  const proj = (q: number[]): P2 => [q[0], q[2]];
  const us: number[] = [], zs: number[] = [0];
  for (const [k, q] of Object.entries(pts ?? {})) if (q && k !== 'SP') { us.push(q[0]); zs.push(q[2]); }
  const wc = pts?.WC;
  if (wc) { us.push(wc[0] - W.radius_mm, wc[0] + W.radius_mm); zs.push(wc[2] + W.radius_mm); }
  if (anti) zs.push(anti.cg_height_mm);
  const m = fit(us.length ? us : [0], zs, size.w, size.h, true);
  const X = (p: P2) => m.x(p[0]), Y = (p: P2) => m.y(p[1]);
  const body: any[] = [];
  body.push(<line x1={0} x2={size.w} y1={m.y(0)} y2={m.y(0)} stroke="var(--ground-line)" stroke-width="1" />);
  if (wc) body.push(<circle cx={m.x(wc[0])} cy={m.y(wc[2])} r={Math.abs(W.radius_mm * m.k)} fill="var(--tyre)" fill-opacity="0.15" stroke="var(--tyre-edge)" stroke-width="1" />);
  if (anti) {
    body.push(<line x1={0} x2={size.w} y1={m.y(anti.cg_height_mm)} y2={m.y(anti.cg_height_mm)} stroke="var(--text-3)" stroke-width="1" stroke-dasharray="6 4" />);
    body.push(<text x={8} y={m.y(anti.cg_height_mm) - 5} class="v2d-t muted">CG height {fmt(anti.cg_height_mm, 0)} mm</text>);
  }
  const cp = ic?.cp;
  if (cp && anti) {
    // 100 % line: from the contact patch towards the CG at slope H / L (the s03 tan-ratio form: % = 100 tan(theta) L / H)
    const s = axle === 'front' ? -1 : 1;
    const a: P2 = [cp.x, cp.z], far: P2 = [cp.x + s * anti.wheelbase_mm, cp.z + anti.cg_height_mm];
    const b = toward(a, far, m.box);
    body.push(<line x1={X(a)} y1={Y(a)} x2={X(b)} y2={Y(b)} stroke="var(--text-3)" stroke-width="1" stroke-dasharray="2 3" />);
    body.push(<text x={X(b) + (s > 0 ? -38 : 4)} y={Y(b) + 12} class="v2d-t muted">100 %</text>);
  }
  if (cp && ic?.svicInfinity && ic.svicDir) {
    const d: P2 = [ic.svicDir.x, ic.svicDir.z];
    for (const [from, col, dash] of [[[cp.x, cp.z] as P2, 'var(--accent)', ''], [wc ? [wc[0], wc[2]] as P2 : null, 'var(--text-3)', '5 3']] as [P2 | null, string, string][]) {
      if (!from) continue;
      const [a, b] = across(from, d, m.box);
      body.push(<line x1={X(a)} y1={Y(a)} x2={X(b)} y2={Y(b)} stroke={col} stroke-width="1.2" stroke-dasharray={dash} />);
    }
    body.push(<text x={8} y={14} class="v2d-t" data-testid="v2d-svic-inf">IC at infinity (parallel force lines)</text>);
  }
  if (cp && (ic?.svic || ic?.svicInfinity)) {
    const target: P2 = ic!.svic ? [ic!.svic.x, ic!.svic.z] : [cp.x, cp.z];
    for (const [from, dash, col] of [[[cp.x, cp.z] as P2, '', 'var(--accent)'], [wc ? [wc[0], wc[2]] as P2 : null, '5 3', 'var(--text-3)']] as [P2 | null, string, string][]) {
      if (!from || !ic!.svic) continue;
      const far: P2 = [from[0] + (target[0] - from[0]) * 3, from[1] + (target[1] - from[1]) * 3];
      const b = inside(target, m.box) ? target : toward(from, far, m.box);
      body.push(<line x1={X(from)} y1={Y(from)} x2={X(b)} y2={Y(b)} stroke={col} stroke-width="1.2" stroke-dasharray={dash} />);
    }
    if (ic!.svic) {
      const ip: P2 = [ic!.svic.x, ic!.svic.z];
      if (inside(ip, m.box)) body.push(<g data-testid="v2d-svic"><Marker x={X(ip)} y={Y(ip)} kind="ic" /><text x={X(ip) + 7} y={Y(ip) - 6} class="v2d-t">IC</text></g>);
      else {
        body.push(<text x={size.w - 8} y={14} text-anchor="end" class="v2d-t" data-testid="v2d-svic-off">IC off view at x {fmt(ip[0], 0)} mm</text>);
      }
    }
  }
  if (pts) body.push(<Links model={model} c={c} pts={pts} m={m} proj={proj} />);
  if (cmpModel) body.push(<GhostLinks model={cmpModel} c={c} m={m} proj={proj} />);
  const rows = icRows(ic);
  return <section class="v2d" aria-label="Side view, anti geometry" data-testid="view-side">
    <div class="phead">Side view, anti geometry<span class="muted" style={{ fontWeight: 400 }}>{CORNER_NAME[c]}, from the left</span></div>
    <div class="v2d-host" ref={ref}>
      <svg width={size.w} height={size.h} role="img" aria-label="Side view of the corner with the side-view instant centre and anti lines">{body}</svg>
      {!anti && <div class="v2d-note muted">No CG height or wheelbase in the file: anti percentages not computed.</div>}
    </div>
    <Values rows={rows} keys={['svic_x', 'svic_z', 'anti_braking', 'anti_driving']} />
    {anti && <div class="v2d-layout muted" data-testid="anti-layout">Layout: {anti.note}. Set vehicle.brake_reaction, drive_reaction and brake_front_fraction in the project or file.</div>}
  </section>;
}

export function Views2D() {
  return <div class="views2d" data-testid="views2d"><FrontView /><SideView /></div>;
}
