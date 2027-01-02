import { WheelRate } from './WheelRate';
import { useState } from 'preact/hooks';
import { MissingData } from './CarData';
import { Glyph, Icon } from '../icons';
import { kin } from '../kin';
import { AXLE_OF, CORNER_NAME, SIDE_OF, store, useStore, fmt, type Corner, type Vec3 } from '../store';
import { cornerIC, icRows } from '../geometry2d';
import { visuals } from '../visuals';
import { activates, moveFocus } from '../a11y';

const TREE_ITEM = '[role=treeitem]';
/** Keys of a tree row: Enter / Space selects (or opens), Right opens, Left closes, Up / Down move. */
function treeKeys(onClick?: () => void, chev?: 'down' | 'right' | null, onChev?: () => void) {
  return activates(onClick ?? onChev, (e) => {
    if (moveFocus(e, '.tree', TREE_ITEM)) return true;
    if (e.key === 'ArrowRight' && chev === 'right' && onChev) { e.preventDefault(); onChev(); return true; }
    if (e.key === 'ArrowLeft' && chev === 'down' && onChev) { e.preventDefault(); onChev(); return true; }
    return false;
  });
}

const BODY_LABEL: Record<string, string> = { upright: 'upright and wheel', lower_wishbone: 'lower wishbone', upper_wishbone: 'upper wishbone',
  tie_rod: 'tie rod', toe_link: 'toe link', pushrod: 'pushrod', pullrod: 'pullrod', rocker: 'rocker', damper: 'damper', damper_body: 'damper body', damper_shaft: 'damper shaft', rack: 'steering rack' };
export function bodyLabel(b: string): string {
  if (b === 'chassis') return 'Chassis';
  const [c, n] = b.split(':');
  return `${CORNER_NAME[c as Corner] ?? c}, ${BODY_LABEL[n] ?? n}`;
}

/** CAD parts in the model tree: grouped by body, with visibility, transparency and the body each part follows. */
function CadRows(p: { open: Record<string, boolean>; tog: (k: string) => void; q: string }) {
  const cad = useStore((s) => s.cad);
  const hidden = useStore((s) => s.cadHidden);
  const opac = useStore((s) => s.cadOpacity);
  const loading = useStore((s) => s.cadLoading);
  const sel = useStore((s) => s.partSel);
  const rows: any[] = [];
  const folder = <Icon name="box-multiple" size={16} stroke={1.6} style={{ stroke: 'var(--text-muted)' }} />;
  if (loading) { rows.push(<Row pad={16} icon={folder} name="CAD parts" meta="loading…" />); return <>{rows}</>; }
  if (!cad) return null;
  rows.push(<div class={'trow'} style={{ paddingLeft: '16px' }} data-testid="tree-cad">
    <span style={{ width: '12px', display: 'inline-flex' }} onClick={() => p.tog('cad')}><Icon name={p.open.cad ? 'chevron-down' : 'chevron-right'} size={12} stroke={2.2} class="chev" /></span>
    {folder}<span class="name">CAD parts</span>
    <span class="meta">{cad.parts.length} parts{cad.confirmed ? ', confirmed' : ''}</span>
    {!cad.confirmed && <button class="btn tbtn" data-testid="cad-confirm" title="Confirm the proposed part-to-body assignments" onClick={() => visuals.assign({}, true)}>Confirm</button>}
  </div>);
  if (!p.open.cad && !p.q) return <>{rows}</>;
  const groups = new Map<string, number[]>();
  cad.parts.forEach((pt, k) => { if (!p.q || pt.display.toLowerCase().includes(p.q)) { const g = groups.get(pt.body) ?? []; g.push(k); groups.set(pt.body, g); } });
  const order = [...groups.keys()].sort((a, b) => (a === 'chassis' ? -1 : b === 'chassis' ? 1 : a.localeCompare(b)));
  for (const b of order) {
    const ks = groups.get(b)!;
    const gk = `cadg:${b}`;
    const allHidden = ks.every((k) => hidden[k]);
    const togB = () => p.tog(gk);
    rows.push(<div class="trow" style={{ paddingLeft: '28px' }} data-testid={`tree-body-${b}`} role="treeitem" aria-expanded={!!(p.open[gk] || p.q)}
      {...treeKeys(undefined, p.open[gk] || p.q ? 'down' : 'right', togB)}>
      <span style={{ width: '12px', display: 'inline-flex' }} onClick={() => p.tog(gk)}><Icon name={p.open[gk] || p.q ? 'chevron-down' : 'chevron-right'} size={12} stroke={2.2} class="chev" /></span>
      <button class="iconbtn tiny" aria-label={`${allHidden ? 'Show' : 'Hide'} ${bodyLabel(b)}`} onClick={() => store.set((s) => ({ cadHidden: { ...s.cadHidden, ...Object.fromEntries(ks.map((k) => [k, !allHidden])) } }))}>
        <Icon name={allHidden ? 'eye-off' : 'eye'} size={14} /></button>
      <span class="name">{bodyLabel(b)}</span><span class="meta">{ks.length}</span>
    </div>);
    if (!p.open[gk] && !p.q) continue;
    for (const k of ks) {
      const pt = cad.parts[k];
      rows.push(<div class={'trow' + (sel === k ? ' sel' : '')} style={{ paddingLeft: '44px' }} title={pt.path} data-testid={`tree-part-${k}`}
        onClick={() => store.set({ partSel: k })} role="treeitem" aria-selected={sel === k} {...treeKeys(() => store.set({ partSel: k }))}>
        <button class="iconbtn tiny" aria-label={`${hidden[k] ? 'Show' : 'Hide'} ${pt.display}`} data-testid={`part-eye-${k}`}
          onClick={(e) => { e.stopPropagation(); store.set((s) => ({ cadHidden: { ...s.cadHidden, [k]: !s.cadHidden[k] } })); }}>
          <Icon name={hidden[k] ? 'eye-off' : 'eye'} size={14} /></button>
        <span class="name">{pt.display}</span>
        {(opac[k] ?? 1) < 1 && <span class="meta">{Math.round((1 - (opac[k] ?? 1)) * 100)} % see-through</span>}
      </div>);
    }
  }
  return <>{rows}</>;
}

export const FAMILY_COLOR: Record<string, string> = {
  lower: 'var(--link-lower)', upper: 'var(--link-upper)', tierod: 'var(--link-tierod)', rod: 'var(--link-rod)', upright: 'var(--upright)',
};
const TOPO: Record<string, string> = { double_wishbone: 'double wishbone' };

function Row(p: { pad: number; chev?: 'down' | 'right' | null; icon?: any; name: any; meta?: string; sel?: boolean; onClick?: () => void; onChev?: () => void; testid?: string }) {
  return <div class={'trow' + (p.sel ? ' sel' : '')} style={{ paddingLeft: `${p.pad}px` }} onClick={p.onClick} data-testid={p.testid}
    role="treeitem" aria-selected={!!p.sel} aria-expanded={p.chev ? p.chev === 'down' : undefined}
    {...(p.onClick || p.onChev ? treeKeys(p.onClick, p.chev, p.onChev) : {})}>
    <span style={{ width: '12px', display: 'inline-flex' }} onClick={(e) => { if (p.onChev) { e.stopPropagation(); p.onChev(); } }}>
      {p.chev && <Icon name={p.chev === 'down' ? 'chevron-down' : 'chevron-right'} size={12} stroke={2.2} class="chev" />}
    </span>
    {p.icon}
    <span class="name">{p.name}</span>
    {p.meta && <span class="meta">{p.meta}</span>}
  </div>;
}

export function ModelTree() {
  const model = useStore((s) => s.model);
  const sel = useStore((s) => s.selection);
  const [q, setQ] = useState('');
  const [open, setOpen] = useState<Record<string, boolean>>({ car: true, front: true, FL: true });
  if (!model) return <aside class="panel" style={{ flex: '0 0 268px' }} aria-label="Model"><div class="phead">Model</div><div class="empty">No car open.</div></aside>;
  const tog = (k: string) => setOpen((o) => ({ ...o, [k]: !o[k] }));
  const rows: any[] = [];
  const folder = <Icon name="folder" size={16} stroke={1.6} style={{ stroke: 'var(--text-muted)' }} />;
  const box = <Icon name="box" size={16} stroke={1.6} style={{ stroke: 'var(--text-muted)' }} />;
  const ql = q.trim().toLowerCase();
  rows.push(<Row pad={4} chev={open.car ? 'down' : 'right'} onChev={() => tog('car')} icon={folder} name={model.name} meta={model.edited ? 'edited' : ''} />);
  if (open.car) for (const ax of ['front', 'rear'] as const) {
    const a = model.axles[ax];
    rows.push(<Row pad={16} chev={open[ax] ? 'down' : 'right'} onChev={() => tog(ax)} icon={box} name={ax === 'front' ? 'Front axle' : 'Rear axle'}
      meta={`${TOPO[a.topology.suspension] ?? a.topology.suspension}${a.topology.rod ? `, ${a.topology.rod.kind}` : ''}`} />);
    if (!open[ax]) continue;
    for (const c of (ax === 'front' ? ['FL', 'FR'] : ['RL', 'RR']) as Corner[]) {
      const pts = Object.entries(a.points).filter(([k]) => k !== 'CP');
      rows.push(<Row pad={28} chev={open[c] ? 'down' : 'right'} onChev={() => tog(c)} icon={box} name={CORNER_NAME[c]}
        meta={SIDE_OF[c] === 'right' ? 'mirrored' : `${pts.length} points`} sel={sel?.type === 'corner' && sel.corner === c}
        onClick={() => store.set({ selection: { type: 'corner', corner: c }, active: c, highlight: [], partSel: null })} testid={`tree-${c}`} />);
      if (!open[c] && !ql) continue;
      for (const [k, p] of pts) {
        if (ql && !(`${k} ${p.label}`.toLowerCase().includes(ql))) continue;
        rows.push(<Row pad={44} icon={<Glyph kind={p.kind} color={FAMILY_COLOR[p.family] ?? 'var(--text-muted)'} />}
          name={<><b style={{ fontWeight: 600 }}>{k}</b>&nbsp; {p.label}</>} meta={a.edits[k] ? 'moved' : ''}
          sel={sel?.type === 'point' && sel.corner === c && sel.key === k}
          onClick={() => store.set({ selection: { type: 'point', corner: c, key: k }, active: c, partSel: null })} testid={`tree-${c}-${k}`} />);
      }
    }
  }
  const w = model.axles.front.wheel;
  rows.push(<Row pad={16} icon={folder} name="Tyres and wheels" meta={w.default ? 'default size' : `${fmt(w.tyre.section_width_mm, 0)}/${fmt(w.tyre.aspect_ratio * 100, 0)} R${fmt(w.tyre.rim_diameter_mm / 25.4, 0)}, ${w.rim.spokes} spokes`} />);
  rows.push(<CadRows open={open} tog={tog} q={ql} />);
  return <aside class="panel" style={{ flex: '0 0 268px' }} aria-label="Model">
    <div class="phead">Model</div>
    <div class="search"><Icon name="search" size={15} /><input placeholder="Find point or part" aria-label="Find in model" value={q} onInput={(e) => setQ((e.target as HTMLInputElement).value)} /></div>
    <div class="tree" data-testid="tree" role="tree" aria-label="Model tree">{rows}</div>
  </aside>;
}

/** Properties of a selected CAD part: the body it follows (proposal and reason), visibility and transparency. */
function PartProps(p: { k: number }) {
  const cad = useStore((s) => s.cad);
  const hidden = useStore((s) => s.cadHidden);
  const opac = useStore((s) => s.cadOpacity);
  const pt = cad?.parts[p.k];
  if (!cad || !pt) return null;
  return <div data-testid="part-props">
    <div class="who"><b>{pt.display}</b><span class="muted">CAD part, {pt.triangles.toLocaleString('en')} triangles</span></div>
    <div class="grid2">
      <div class="gh">Follows</div>
      <label class="gc l">Body</label>
      <select class="gin" aria-label={`Body of ${pt.display}`} data-testid={`part-body-${p.k}`} value={pt.body}
        onChange={(e) => visuals.assign({ [p.k]: (e.target as HTMLSelectElement).value })}>
        {cad.bodies.map((b) => <option value={b}>{bodyLabel(b)}</option>)}
      </select>
      <span class="gc l">Proposed</span><span class="gc wrap">{pt.proposal ? `${bodyLabel(pt.proposal.body)}: ${pt.proposal.reason}` : '-'}</span>
      <span class="gc l">Status</span><span class="gc wrap">{cad.confirmed ? 'Assignments confirmed' : 'Proposed, not yet confirmed'}</span>
      <div class="gh">Display</div>
      <label class="gc l">Visible</label>
      <select class="gin" aria-label={`Visibility of ${pt.display}`} value={hidden[p.k] ? 'no' : 'yes'}
        onChange={(e) => store.set((s) => ({ cadHidden: { ...s.cadHidden, [p.k]: (e.target as HTMLSelectElement).value === 'no' } }))}>
        <option value="yes">Shown</option><option value="no">Hidden</option></select>
      <label class="gc l">Transparency</label>
      <select class="gin" aria-label={`Transparency of ${pt.display}`} data-testid={`part-opacity-${p.k}`} value={String(opac[p.k] ?? 1)}
        onChange={(e) => { const v = parseFloat((e.target as HTMLSelectElement).value); store.set((s) => ({ cadOpacity: { ...s.cadOpacity, [p.k]: v } })); }}>
        <option value="1">Opaque</option><option value="0.5">50 % see-through</option><option value="0.2">80 % see-through</option></select>
      <div class="gh">Source</div>
      <span class="gc l">Instance</span><span class="gc wrap">{pt.path}{pt.occurrence > 1 ? ` (occurrence ${pt.occurrence})` : ''}</span>
    </div>
  </div>;
}

const RESULTS: [string, string, string, number][] = [
  ['Camber', 'camber_deg', 'deg', 3], ['Toe (+ in)', 'toe_deg', 'deg', 3], ['Caster', 'caster_deg', 'deg', 3],
  ['Kingpin inclination', 'kpi_deg', 'deg', 3], ['Scrub radius', 'scrub_radius_mm', 'mm', 2], ['Mechanical trail', 'trail_mm', 'mm', 2],
  ['Roll-centre height', 'krc_z_mm', 'mm', 2], ['Motion ratio', 'motion_ratio', '', 4], ['Wheel rate', 'wheel_rate_N_per_mm', 'N/mm', 2],
  ['Damper length', 'damper_length_mm', 'mm', 2], ['Bump camber', 'bump_camber_deg_per_m', 'deg/m', 2], ['Bump steer', 'bump_steer_deg_per_m', 'deg/m', 2],
  ['Half-track change', 'half_track_change_mm', 'mm', 2],
];

/** A coordinate as the field shows it: at least 3 decimals, more (up to 6, the files' 1e-6 mm) when the value needs
 * them, so what is shown reads back as the value. */
export function posText(v: number): string {
  for (let d = 3; d < 6; d++) if (Math.abs(parseFloat(v.toFixed(d)) - v) < 1e-9) return v.toFixed(d);
  return v.toFixed(6);
}

function PosInput(p: { value: number; edited: boolean; disabled: boolean; label: string; onCommit: (v: number) => void; testid: string }) {
  const [v, setV] = useState<string | null>(null);
  const shown = posText(p.value);
  return <input class={'gin num' + (p.edited ? ' edited' : '')} aria-label={p.label} data-testid={p.testid} disabled={p.disabled}
    value={v ?? shown} onFocus={() => setV(shown)} onInput={(e) => setV((e.target as HTMLInputElement).value)}
    onBlur={() => setV(null)}
    onKeyDown={(e) => {
      if (e.key === 'Enter') {
        // an unchanged field commits nothing: the text is compared with what was shown, never a rounded value
        const t = (e.target as HTMLInputElement).value.trim();
        const x = parseFloat(t);
        if (t !== shown && isFinite(x) && x !== p.value) p.onCommit(x);
        setV(null); (e.target as HTMLInputElement).blur();
      }
      if (e.key === 'Escape') { setV(null); (e.target as HTMLInputElement).blur(); }
    }} />;
}

export function Properties() {
  const model = useStore((s) => s.model);
  const sel = useStore((s) => s.selection);
  const active = useStore((s) => s.active);
  const readouts = useStore((s) => s.readouts);
  const src = useStore((s) => s.readoutSource);
  const report = useStore((s) => s.report);
  const bump = useStore((s) => s.bump);
  const rack = useStore((s) => s.rack);
  const roll = useStore((s) => s.roll);
  const preset = useStore((s) => s.preset);
  const partSel = useStore((s) => s.partSel);
  if (!model) return <aside class="panel props" aria-label="Properties"><div class="phead">Properties</div></aside>;
  if (partSel !== null && store.get().cad?.parts[partSel]) return <aside class="panel props" aria-label="Properties" data-testid="properties">
    <div class="phead">Properties</div><PartProps k={partSel} /></aside>;
  const corner: Corner = sel ? sel.corner : active;
  // a right corner set apart from its left one: never its left corner's values under its own name
  const al = (model as any).alignment;
  const asym: '' | 'approx' | 'refused' = al?.unlinked_right?.includes(corner) ? (al.symmetric ? 'approx' : 'refused') : '';
  const ax = model.axles[AXLE_OF[corner]];
  const ro = readouts[corner] ?? {};
  const mirror = SIDE_OF[corner] === 'right' ? -1 : 1;
  let who: any;
  let pos: any = null;
  if (sel?.type === 'point') {
    const p = ax.points[sel.key];
    // a point the alignment setup moved: the fields edit its CAD position (the setup applies on top)
    const xyz = ((p as any).cad_xyz ?? p.xyz) as Vec3;
    const commit = (i: number, v: number) => {
      const n: Vec3 = [...xyz] as Vec3;
      n[i] = i === 1 ? v * mirror : v;
      void kin.edit(AXLE_OF[corner], sel.key, n);
    };
    who = <div class="who"><b>{sel.key}, {p.label}</b><span class="muted">{CORNER_NAME[corner]} corner, {p.kind === 'inboard' ? 'on the chassis' : 'moves with the wheel'}</span></div>;
    const moved = (p as any).cad_xyz as Vec3 | undefined;
    pos = <div class="grid2">
      <div class="gh" data-testid="pos-head">{moved ? 'CAD position (mm), moved by the alignment setup' : 'Design position (mm)'}</div>
      {(['x, forward', 'y, left', 'z, up'] as const).map((l, i) => <>
        <label class="gc l">{l}</label>
        <PosInput value={i === 1 ? xyz[1] * mirror : xyz[i]} edited={!!ax.edits[sel.key]} disabled={!p.editable} label={`${sel.key} ${l}`}
          onCommit={(v) => commit(i, v)} testid={`pos-${'xyz'[i]}`} />
      </>)}
      {moved && <>
        <div class="gh">With the setup (mm)</div>
        <span class="gc l">x, y, z</span><span class="gc num" data-testid="pos-aligned">{fmt(p.xyz[0], 3)}, {fmt(p.xyz[1] * mirror, 3)}, {fmt(p.xyz[2], 3)}</span>
      </>}
      <div class="gh">Source</div>
      <span class="gc l">Sheet</span><span class="gc wrap">{p.sheet_id || '-'}{(p as any).sheet_label ? `, ${(p as any).sheet_label}` : ''}{p.source ? ` (${p.source})` : ''}</span>
      <span class="gc l">Frame</span><span class="gc wrap" data-testid="pos-frame">ISO 8855, {SIDE_OF[corner] === 'right' ? 'mirrored from the left' : 'left template'}{ax.offset[0] || ax.offset[2] ? `, axle offset x ${fmt(ax.offset[0], 1)} mm, z ${fmt(ax.offset[2], 1)} mm (added in the body frame)` : ''}</span>
      {p.note && <><span class="gc l">Note</span><span class="gc wrap">{p.note}</span></>}
      {SIDE_OF[corner] === 'right' && <span class="gc wrap muted" style={{ gridColumn: '1 / -1' }}>An edit moves both corners of the axle (the car is symmetric).</span>}
    </div>;
  } else {
    who = <div class="who"><b>{CORNER_NAME[corner]} corner{asym === 'approx' ? ', left setting' : ''}</b><span class="muted">{ax.name}</span>
      {asym && <span class="muted" data-testid="prop-asym">{asym === 'approx' ? 'Symmetric approximation: the values are the left corner\'s setting mirrored'
        : 'Set on its own and the model is symmetric: its values are in the Alignment panel'}</span>}</div>;
  }
  const flagged = new Set((report?.findings ?? []).filter((f) => f.where.corner === corner).map((f) => f.id));
  const flagKey: Record<string, string> = { bump_steer_deg_per_m: 'steering.bump_steer', kpi_deg: 'geometry.kpi', scrub_radius_mm: 'geometry.scrub_radius' };
  const poseText = roll ? `roll ${fmt(roll, 2)} deg` : `bump ${fmt(bump[corner], 2)} mm${ax.has_rack ? `, rack ${fmt(rack, 1)} mm` : ''}`;
  const errs = (report?.findings ?? []).filter((f) => f.where.corner === corner && f.severity === 'critical').length;
  const warns = (report?.findings ?? []).filter((f) => f.where.corner === corner && f.severity === 'warning').length;
  return <aside class="panel props" aria-label="Properties" data-testid="properties">
    <div class="phead">Properties</div>
    <MissingData />
    {who}
    {pos}
    {asym !== 'refused' && <div class="grid3">
      <div class="gh">Corner at {poseText} <span class="muted" style={{ fontWeight: 400 }}>({src[corner] ?? 'solving'})</span></div>
      {RESULTS.map(([k, key, u, d]) => {
        const v = ro[key];
        const flag = flagKey[key] && flagged.has(flagKey[key]);
        const assumed = !!ax.assumed && (key === 'bump_steer_deg_per_m' || key === 'toe_deg');
        const stale = assumed && ax.assumed!.state === 'stale';
        return <>
          <span class="gc" title={assumed ? ax.assumed!.note : undefined}>{k}{assumed ? <span class={stale ? 'vwarn' : 'muted'} data-testid={`prop-assumed-${key}`}>{stale ? ' (assumed, moved)' : ' (assumed)'}</span> : null}</span>
          <span class={'gc v num' + (flag ? ' flag' : '')} data-testid={`prop-${key}`}>{key === 'wheel_rate_N_per_mm' ? (v == null ? 'not set' : <WheelRate v={v as number} testid="prop-wr-warn" />) : fmt(v as number, d)}</span>
          <span class="gc u">{u}</span>
        </>;
      })}
      <div class="gh">Front and side view</div>
      {icRows(cornerIC(model, corner, ro)).map(([l, k, v, u]) => <>
        <span class="gc">{l}</span><span class="gc v num" data-testid={`prop-${k}`}>{v}</span><span class="gc u">{u}</span>
      </>)}
    </div>}
    <div class="foot">
      {report ? <>
        <div><Icon name="circle-x" class="sev-critical" />{errs} errors in this corner<a href="#" style={{ marginLeft: 'auto' }} onClick={(e) => { e.preventDefault(); store.set({ tab: 'checks' }); }}>Open checks</a></div>
        <div><Icon name="alert-triangle" class="sev-warning" />{warns} warnings ({model.presets ? (model as any).presets[preset].label : preset} limits)</div>
      </> : <div class="muted">Checks not run yet for these limits.</div>}
    </div>
  </aside>;
}
