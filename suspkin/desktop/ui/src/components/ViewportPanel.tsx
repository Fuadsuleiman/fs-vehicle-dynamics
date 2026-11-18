import { WheelRate, wheelRateTip } from './WheelRate';
import * as THREE from 'three';
import { useEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { cmp, ghostPoints, onCompareModel } from '../compare';
import { kin } from '../kin';
import { CORNER_NAME, persist, store, useStore, fmt } from '../store';
import { Viewport, type ViewName } from '../viewport/scene';
import { visuals } from '../visuals';
import { groundApi, groundOverlay } from '../ground';
import { Views2D } from './Views2D';
import { ForceLegend } from './Analysis';
import { activates } from '../a11y';

/** Readout box position beside the tyre that never covers the view toolbar (cube and buttons): the box moves to
 *  the left of the toolbar, or below it when there is no room. All rectangles in host pixels. */
export function placeReadout(want: { x: number; y: number }, box: { w: number; h: number }, host: { w: number; h: number },
  tool: { x: number; y: number; w: number; h: number } | null): { x: number; y: number } {
  let { x, y } = want;
  x = Math.max(4, Math.min(host.w - box.w - 4, x));
  y = Math.max(4, Math.min(host.h - box.h - 4, y));
  if (tool) {
    const gap = 6;
    const hit = x < tool.x + tool.w + gap && x + box.w > tool.x - gap && y < tool.y + tool.h + gap && y + box.h > tool.y - gap;
    if (hit) {
      const left = tool.x - gap - box.w;
      if (left >= 4) x = left;
      else y = Math.min(host.h - box.h - 4, tool.y + tool.h + gap);
    }
  }
  return { x, y };
}

/** Imperative handle on the viewport for the ribbon and keyboard. */
export const viewApi = {
  vp: null as Viewport | null,
  view(v: ViewName | 'fit') { this.vp?.view(v); },
};

const S = new THREE.Matrix4().makeScale(1, -1, 1);
const FACES: { name: string; label: string; n: [number, number, number]; x: [number, number, number]; y: [number, number, number]; view: ViewName }[] = [
  { name: 'front', label: 'Front', n: [1, 0, 0], x: [0, 1, 0], y: [0, 0, 1], view: 'front' },
  { name: 'back', label: 'Back', n: [-1, 0, 0], x: [0, -1, 0], y: [0, 0, 1], view: 'back' },
  { name: 'left', label: 'Left', n: [0, 1, 0], x: [-1, 0, 0], y: [0, 0, 1], view: 'left' },
  { name: 'right', label: 'Right', n: [0, -1, 0], x: [1, 0, 0], y: [0, 0, 1], view: 'right' },
  { name: 'top', label: 'Top', n: [0, 0, 1], x: [0, -1, 0], y: [1, 0, 0], view: 'top' },
  { name: 'bottom', label: 'Bottom', n: [0, 0, -1], x: [0, 1, 0], y: [1, 0, 0], view: 'bottom' },
];
function faceCss(f: typeof FACES[number]) {
  const F = new THREE.Matrix4().makeBasis(new THREE.Vector3(...f.x), new THREE.Vector3(...f.y), new THREE.Vector3(...f.n));
  F.setPosition(new THREE.Vector3(...f.n).multiplyScalar(25));
  // face element: local px (x right, y down) -> centre the 50 px square, then S F S
  const M = S.clone().multiply(F).multiply(S).multiply(new THREE.Matrix4().makeTranslation(-25, -25, 0));
  return `translate(25px, 25px) matrix3d(${M.elements.join(',')})`;
}

const LEGEND = [
  { v: '--link-lower', t: 'Lower wishbone' }, { v: '--link-upper', t: 'Upper wishbone' }, { v: '--link-tierod', t: 'Tie rod' },
  { v: '--link-rod', t: 'Pushrod, rocker, damper' }, { v: '--roll-centre', t: 'Roll centre' },
];

export function ViewportPanel() {
  const host = useRef<HTMLDivElement>(null);
  const cube = useRef<HTMLDivElement>(null);
  const ro = useRef<HTMLDivElement>(null);
  const lbl = useRef<HTMLDivElement>(null);
  const tools = useRef<HTMLDivElement>(null);
  const views2d = useStore((s) => s.views2d);
  const colourBy = useStore((s) => s.colourBy);
  const section = useStore((s) => s.section);
  const model = useStore((s) => s.model);
  const nav = useStore((s) => s.nav);
  const ortho = useStore((s) => s.ortho);
  const theme = useStore((s) => s.theme);
  const active = useStore((s) => s.active);
  const readouts = useStore((s) => s.readouts[s.active]);
  const source = useStore((s) => s.readoutSource[s.active]);
  const bump = useStore((s) => s.bump);
  const rack = useStore((s) => s.rack);
  const roll = useStore((s) => s.roll);
  const limit = useStore((s) => s.limit);
  const sel = useStore((s) => s.selection);
  const dragging = useStore((s) => s.dragging);

  useEffect(() => {
    const vp = new Viewport(host.current!);
    viewApi.vp = vp;
    (window as any).__vp = vp;
    kin.attach(vp);
    visuals.attach(vp, host.current!);
    // the compared design (File, Compare with…) as a ghost at its design pose
    const ghost = (m: any) => vp.setCompare(m ? (['FL', 'FR', 'RL', 'RR'] as const).map((c) => ({ pts: ghostPoints(m, c), links: m.axles[c[0] === 'F' ? 'front' : 'rear'].links })) : null);
    const offGhost = onCompareModel(ghost);
    ghost(cmp.get().model);
    const basePick = vp.onPick;
    vp.onPick = (h, e) => (groundApi.pickClick(h) || visuals.measureClick(h) ? false : basePick ? basePick(h, e) : false);
    groundOverlay.attach(vp, host.current!);
    const place = () => {
      // view cube follows the camera; readout box and point label follow their 3D anchors
      const q = vp.camera.quaternion.clone().invert();
      const R = new THREE.Matrix4().makeRotationFromQuaternion(q);
      const M = S.clone().multiply(R).multiply(S);
      if (cube.current) cube.current.style.transform = `matrix3d(${M.elements.join(',')})`;
      const s = store.get();
      const wc = vp.wheelCentre(s.active);
      if (ro.current) {
        if (wc && s.model) {
          const p = vp.toScreen(wc);
          const w = host.current!.clientWidth, h = host.current!.clientHeight;
          // beside the tyre, not over it: offset by the tyre's projected radius, on the side with room
          const r = s.model.axles[s.active === 'FL' || s.active === 'FR' ? 'front' : 'rear'].wheel.radius_mm;
          const top = vp.toScreen(wc.clone().setZ(wc.z + r));
          const rpx = Math.hypot(top.x - p.x, top.y - p.y);
          const bw = ro.current.offsetWidth || 200, bh = ro.current.offsetHeight || 150;
          const right = p.x + rpx + 16, left = p.x - rpx - 16 - bw;
          const want = { x: right + bw <= w ? right : left >= 4 ? left : p.x + 30, y: p.y - 70 };
          const hr = host.current!.getBoundingClientRect(), tr = tools.current?.getBoundingClientRect();
          const tool = tr ? { x: tr.left - hr.left, y: tr.top - hr.top, w: tr.width, h: tr.height } : null;
          const at = placeReadout(want, { w: bw, h: bh }, { w, h }, tool);
          ro.current.style.transform = `translate(${at.x}px, ${at.y}px)`;
          ro.current.style.visibility = 'visible';
        } else ro.current.style.visibility = 'hidden';
      }
      if (lbl.current) {
        const sl = s.selection;
        const p = sl?.type === 'point' ? vp.pointWorld(sl.corner, sl.key) : null;
        if (p) { const q2 = vp.toScreen(p); lbl.current.style.transform = `translate(${q2.x + 8}px, ${q2.y + 4}px)`; lbl.current.style.visibility = 'visible'; }
        else lbl.current.style.visibility = 'hidden';
      }
      visuals.onFrame();
      groundOverlay.onFrame();
    };
    vp.onFrame = place;
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement;
      if (t && (t.tagName === 'INPUT' || t.tagName === 'SELECT' || t.tagName === 'TEXTAREA')) return;
      if (e.key === 'f' || e.key === 'F') { vp.view('fit'); e.preventDefault(); }
      if (e.key === 'Escape' && store.get().playing) kin.stop();
      if (e.key === 'Escape' && store.get().measureMode) visuals.setMeasureMode(null);
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); void kin.undo(); }
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') { e.preventDefault(); void kin.redo(); }
    };
    window.addEventListener('keydown', onKey);
    return () => { offGhost(); window.removeEventListener('keydown', onKey); vp.dispose(); };
  }, []);

  useEffect(() => { if (viewApi.vp) viewApi.vp.nav = nav; }, [nav]);
  useEffect(() => { viewApi.vp?.setOrtho(ortho); }, [ortho]);
  const systemDark = useStore((s) => s.systemDark);
  useEffect(() => { requestAnimationFrame(() => viewApi.vp?.applyTheme()); }, [theme, systemDark]);
  useEffect(() => {
    const vp = viewApi.vp;
    if (!vp) return;
    if (sel?.type === 'point') vp.highlight(sel.corner, [], sel.key);
    else if (sel?.type === 'corner') vp.highlight(sel.corner, store.get().highlight.length ? store.get().highlight : ['wheel']);
    else vp.highlight(null, []);
  }, [sel, model]);

  const ax = model ? model.axles[active === 'FL' || active === 'FR' ? 'front' : 'rear'] : null;
  // a right corner set apart from its left one: the drawn values are the left corner's mirrored, never labelled as it
  const al = (model as any)?.alignment;
  const asym: '' | 'approx' | 'refused' = al?.unlinked_right?.includes(active) ? (al.symmetric ? 'approx' : 'refused') : '';
  const wf = model?.axles.front.wheel;
  const wheelNote = !wf ? '' : wf.tyre?.default ? 'Tyres and rims: default visual size (no wheel spec in the file)'
    : `Tyres ${fmt(wf.tyre.section_width_mm, 0)}/${fmt(wf.tyre.aspect_ratio * 100, 0)} R${fmt(wf.tyre.rim_diameter_mm / 25.4, 0)}, ${wf.rim.spokes} spokes (${wf.tyre.source.replace(/^wheel spec: /, '')})`;
  return <section class="panel" style={{ flex: 1, minHeight: 0 }} aria-label="Graphics">
    <div class="ptabs" role="tablist" aria-label="Views"><button role="tab" aria-selected={true}>Full car, 3D</button>
      <button role="tab" aria-selected={views2d} data-testid="toggle-2d" onClick={() => { store.set({ views2d: !views2d }); persist('views2d', !views2d); }}>Front and side views</button></div>
    <div class="vrow">
    <div class="viewport" ref={host} data-testid="viewport">
      {model && <div class="vp-info num">
        <div>Bump <b data-testid="info-bump">{fmt(bump[active], 2)}</b> mm at {CORNER_NAME[active].toLowerCase()}, rack {fmt(rack, 1)} mm, roll {fmt(roll, 2)} deg</div>
        <div class="sub">{dragging ? 'Dragging: values interpolated from the precomputed sweep' : source === 'exact' ? 'Exact solve' : source === 'interpolated' ? 'Interpolated from the precomputed sweep' : 'Solving'}</div>
      </div>}
      {model && colourBy === 'force' && <ForceLegend />}
      {model && colourBy !== 'force' && <div class="legend">
        {LEGEND.map((l) => <div><span class="sw" style={{ background: `var(${l.v})` }} />{l.t}</div>)}
        <div class="note">{wheelNote}</div>
      </div>}
      <div class="vtools" ref={tools} data-testid="vtools">
        <div class="cube-wrap"><div class="cube" ref={cube}>
          {FACES.map((f) => <div class={`face ${f.name}`} style={{ transform: faceCss(f) }} onClick={() => viewApi.view(f.view)} title={`${f.label} view`}
            role="button" aria-label={`${f.label} view`} data-testid={`cube-${f.name}`} {...activates(() => viewApi.view(f.view))}>{f.label}</div>)}
        </div></div>
        <div class="vbar" role="toolbar" aria-label="View">
          <button aria-label="Fit all (F)" title="Fit all (F)" onClick={() => viewApi.view('fit')}><Icon name="maximize" /></button>
          <button aria-label="Zoom in" title="Zoom in" onClick={() => { const vp = viewApi.vp!; vp.zoomAt(1.25, vp.target.clone()); }}><Icon name="zoom-in" /></button>
          <button aria-label="Zoom out" title="Zoom out" onClick={() => { const vp = viewApi.vp!; vp.zoomAt(0.8, vp.target.clone()); }}><Icon name="zoom-out" /></button>
          <button aria-label="Perspective or orthographic" aria-pressed={(ortho)} title={ortho ? 'Orthographic' : 'Perspective'} onClick={() => store.set({ ortho: !ortho })}><Icon name="perspective" /></button>
        </div>
      </div>
      <div class="readout num" ref={ro} style={{ left: 0, top: 0, visibility: 'hidden' }} data-testid="readout">
        {model && readouts && asym === 'refused' && <>
          <div class="h"><span>{CORNER_NAME[active]}</span><span data-testid="readout-source">set on its own</span></div>
          <div class="sub" data-testid="ro-asym" style={{ maxWidth: '230px', whiteSpace: 'normal' }}>This corner's alignment differs from the left corner's and the model is symmetric: its values are in the Alignment panel.</div>
        </>}
        {model && readouts && asym !== 'refused' && <>
          <div class="h"><span>{CORNER_NAME[active]}{asym === 'approx' ? ', left setting' : ''}</span><span data-testid="readout-source">{source === 'exact' ? 'exact' : source === 'interpolated' ? 'interpolated' : 'solving'}</span></div>
          {asym === 'approx' && <div class="sub" data-testid="ro-asym">Symmetric approximation: the left corner's setting</div>}
          <div class="r"><span>Bump</span><b data-testid="ro-bump">{fmt(readouts.bump_mm, 2)}</b><i>mm</i></div>
          <div class="r"><span>Motion ratio</span><b data-testid="ro-mr">{fmt(readouts.motion_ratio, 4)}</b><i /></div>
          <div class="r"><span>Wheel rate</span><b data-testid="ro-wr" title={readouts.wheel_rate_N_per_mm == null ? 'Spring rate not set: Car data' : wheelRateTip(readouts.wheel_rate_N_per_mm)}>{readouts.wheel_rate_N_per_mm == null ? 'not set' : <WheelRate v={readouts.wheel_rate_N_per_mm} />}</b><i>N/mm</i></div>
          <div class="r"><span>Camber</span><b data-testid="ro-camber">{fmt(readouts.camber_deg, 3)}</b><i>deg</i></div>
          <div class="r"><span>Toe (+ in)</span><b data-testid="ro-toe">{fmt(readouts.toe_deg, 3)}</b><i>deg</i></div>
          <div class="r"><span>Damper length</span><b data-testid="ro-damper">{fmt(readouts.damper_length_mm, 2)}</b><i>mm</i></div>
        </>}
      </div>
      <div class="ptlabel" ref={lbl} style={{ left: 0, top: 0, visibility: 'hidden' }}>{sel?.type === 'point' ? sel.key : ''}</div>
      {limit && <div class="limit" role="status" data-testid="limit"><Icon name="alert-triangle" />{limit}</div>}
      {!model && <div class="start"><div class="card"><div class="muted">Open a car to start.</div>
        <button class="btn" data-testid="show-start" onClick={() => store.set({ start: true })}>Start screen</button></div></div>}
      {model && section.on && <SectionBar />}
    </div>
    {model && views2d && <Views2D />}
    </div>
    {model && <MotionBar hasRack={!!ax && model.axles.front.has_rack} />}
  </section>;
}

function MotionBar(p: { hasRack: boolean }) {
  const motion = useStore((s) => s.motion);
  const active = useStore((s) => s.active);
  const bump = useStore((s) => s.bump[s.active]);
  const rack = useStore((s) => s.rack);
  const roll = useStore((s) => s.roll);
  const playing = useStore((s) => s.playing);
  useStore((s) => s.preset);
  useStore((s) => s.model?.generation);
  const R = motion === 'bump' ? kin.range() : motion === 'roll' ? kin.rollRange() : kin.rackRange();
  // bump: the car's real travel of this corner's axle plus a margin drawn as beyond-limit shading
  const sp = kin.span(active);
  const min = motion === 'bump' ? Math.floor((sp.lo - sp.margin) * 4) / 4 : -R;
  const max = motion === 'bump' ? Math.ceil((sp.hi + sp.margin) * 4) / 4 : R;
  const val = motion === 'bump' ? bump : motion === 'roll' ? roll : rack;
  const unit = motion === 'roll' ? 'deg' : 'mm';
  const set = (v: number, live: boolean) => {
    if (motion === 'bump') kin.setBump(active, v, live);
    else if (motion === 'roll') kin.setRoll(v, live);
    else kin.setRack(v, live);
  };
  const label = motion === 'bump' ? `Bump, ${CORNER_NAME[active].toLowerCase()}` : motion === 'roll' ? 'Roll' : 'Rack';
  const hint = motion === 'bump' ? bumpHint(sp) : motion === 'roll'
    ? `deg of ${-R} to ${R}, right side down positive` : `mm of ${-R} to ${R}, toward the left positive`;
  const pct = (x: number) => `${((x - min) / (max - min)) * 100}%`;
  const [tip, setTip] = useState('');
  return <div class="motionbar">
    <button class="play" aria-label={playing ? 'Stop' : 'Play'} onClick={() => kin.play()} data-testid="play"><Icon name={playing ? 'player-pause' : 'player-play'} size={14} /></button>
    <label for="motion-slider">{label}</label>
    <div class="slidewrap">
      {motion === 'bump' && <>
        <span class="beyond" data-testid="beyond-lo" title={`Beyond the rebound travel: ${sp.t?.rebound.text ?? 'preset design travel'}`} style={{ left: 0, width: pct(sp.lo) }} />
        {sp.t?.bump_stop_mm != null && <span class="stopmark" data-testid="bump-stop-mark" style={{ left: pct(sp.t.bump_stop_mm) }} />}
        <span class="beyond" data-testid="beyond-hi" title={`Beyond the bump travel: ${sp.t?.bump.text ?? 'preset design travel'}`} style={{ left: pct(sp.hi), right: 0 }} />
      </>}
      <input id="motion-slider" data-testid="slider" type="range" min={min} max={max} step={motion === 'roll' ? 0.05 : 0.25} value={val}
        title={tip} onMouseMove={(e) => {
          if (motion !== 'bump') { setTip(''); return; }
          const r = (e.currentTarget as HTMLInputElement).getBoundingClientRect();
          const x = min + (max - min) * (e.clientX - r.left) / Math.max(1, r.width);
          const bs = sp.t?.bump_stop_mm;
          if (bs != null && Math.abs(x - bs) < (max - min) / 60) { setTip(`The bump stop engages at ${fmt(bs, 1)} mm of bump`); return; }
          setTip(x > sp.hi ? `Beyond the bump travel: ${sp.t?.bump.text ?? 'preset design travel'} at ${fmt(sp.hi, 1)} mm`
            : x < sp.lo ? `Beyond the rebound travel: ${sp.t?.rebound.text ?? 'preset design travel'} at ${fmt(-sp.lo, 1)} mm` : '');
        }}
        onInput={(e) => set(parseFloat((e.target as HTMLInputElement).value), true)}
        onChange={(e) => set(parseFloat((e.target as HTMLInputElement).value), false)} disabled={motion === 'steer' && !p.hasRack} />
    </div>
    <input class="val num" aria-label={`${label} in ${unit}`} value={fmt(val, motion === 'roll' ? 2 : 2)} data-testid="slider-value"
      onKeyDown={(e) => { if (e.key === 'Enter') { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v)) set(v, false); } }} />
    <span class="hint">{hint}</span>
  </div>;
}

/** Where the bump travel comes from: 'bump 27.1 mm: damper fully compressed; rebound ...', or the preset. */
function bumpHint(sp: ReturnType<typeof kin.span>): string {
  const t = sp.t;
  if (!t || !t.known) return `preset design travel ${fmt(sp.dlo, 0)} to ${fmt(sp.dhi, 0)} mm: no damper stroke or bump stop given (Car data)`;
  const side = (n: string, a: { value_mm: number; text: string }) => `${n} ${fmt(a.value_mm, 1)} mm: ${a.text}`;
  const real = `${side('bump', t.bump)}; ${side('rebound', t.rebound)}`;
  return t.design_bump.source === 'design' ? `design travel ${fmt(sp.dlo, 1)} to ${fmt(sp.dhi, 1)} mm (project); car ${real}` : real;
}

function SectionBar() {
  const sec = useStore((s) => s.section);
  const [lo, hi] = visuals.sectionRange(sec.axis);
  return <div class="sectionbar" data-testid="section-bar">
    <span>Section</span>
    <select aria-label="Section plane normal" value={sec.axis} data-testid="section-axis" onChange={(e) => visuals.setSection(true, (e.target as HTMLSelectElement).value as any)}>
      <option value="x">Normal to x (cut across)</option><option value="y">Normal to y (cut along)</option><option value="z">Normal to z (cut level)</option>
    </select>
    <input type="range" aria-label="Section offset in mm" data-testid="section-offset" min={lo} max={hi} step={1} value={sec.offset}
      onInput={(e) => visuals.setSection(true, sec.axis, parseFloat((e.target as HTMLInputElement).value))} />
    <span class="num" style={{ width: '70px', textAlign: 'right' }}>{fmt(sec.offset, 0)} mm</span>
    <button class="iconbtn" aria-label="Close the section" onClick={() => visuals.setSection(false)}><Icon name="x" size={13} /></button>
  </div>;
}
