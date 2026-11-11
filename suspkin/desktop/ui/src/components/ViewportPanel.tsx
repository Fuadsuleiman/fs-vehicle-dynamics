import * as THREE from 'three';
import { useEffect, useRef } from 'preact/hooks';
import { Icon } from '../icons';
import { kin } from '../kin';
import { CORNER_NAME, store, useStore, fmt } from '../store';
import { Viewport, type ViewName } from '../viewport/scene';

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
          const right = p.x + rpx + 16, left = p.x - rpx - 16 - 200;
          const x = Math.max(4, Math.min(w - 200, right + 200 <= w ? right : left >= 4 ? left : p.x + 30));
          const y = Math.min(h - 150, Math.max(4, p.y - 70));
          ro.current.style.transform = `translate(${x}px, ${y}px)`;
          ro.current.style.visibility = 'visible';
        } else ro.current.style.visibility = 'hidden';
      }
      if (lbl.current) {
        const sl = s.selection;
        const p = sl?.type === 'point' ? vp.pointWorld(sl.corner, sl.key) : null;
        if (p) { const q2 = vp.toScreen(p); lbl.current.style.transform = `translate(${q2.x + 8}px, ${q2.y + 4}px)`; lbl.current.style.visibility = 'visible'; }
        else lbl.current.style.visibility = 'hidden';
      }
    };
    vp.onFrame = place;
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement;
      if (t && (t.tagName === 'INPUT' || t.tagName === 'SELECT' || t.tagName === 'TEXTAREA')) return;
      if (e.key === 'f' || e.key === 'F') { vp.view('fit'); e.preventDefault(); }
      if (e.key === 'Escape' && store.get().playing) kin.stop();
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); void kin.undo(); }
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') { e.preventDefault(); void kin.redo(); }
    };
    window.addEventListener('keydown', onKey);
    return () => { window.removeEventListener('keydown', onKey); vp.dispose(); };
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
  const wheelNote = model && (model.axles.front.wheel.default || model.axles.rear.wheel.default)
    ? 'Tyres: default visual size (no wheel spec in the file)' : model ? `Tyres: ${model.axles.front.wheel.source}` : '';
  return <section class="panel" style={{ flex: 1, minHeight: 0 }} aria-label="Graphics">
    <div class="ptabs" role="tablist" aria-label="Views"><button role="tab" aria-selected={true}>Full car, 3D</button></div>
    <div class="viewport" ref={host} data-testid="viewport">
      {model && <div class="vp-info num">
        <div>Bump <b data-testid="info-bump">{fmt(bump[active], 2)}</b> mm at {CORNER_NAME[active].toLowerCase()}, rack {fmt(rack, 1)} mm, roll {fmt(roll, 2)} deg</div>
        <div class="sub">{dragging ? 'Dragging: values interpolated from the precomputed sweep' : source === 'exact' ? 'Exact solve' : source === 'interpolated' ? 'Interpolated from the precomputed sweep' : 'Solving'}</div>
      </div>}
      {model && <div class="legend">
        {LEGEND.map((l) => <div><span class="sw" style={{ background: `var(${l.v})` }} />{l.t}</div>)}
        <div class="note">{wheelNote}</div>
      </div>}
      <div class="vtools">
        <div class="cube-wrap"><div class="cube" ref={cube}>
          {FACES.map((f) => <div class={`face ${f.name}`} style={{ transform: faceCss(f) }} onClick={() => viewApi.view(f.view)} title={`${f.label} view`}>{f.label}</div>)}
        </div></div>
        <div class="vbar" role="toolbar" aria-label="View">
          <button aria-label="Fit all (F)" title="Fit all (F)" onClick={() => viewApi.view('fit')}><Icon name="maximize" /></button>
          <button aria-label="Zoom in" title="Zoom in" onClick={() => { const vp = viewApi.vp!; vp.zoomAt(1.25, vp.target.clone()); }}><Icon name="zoom-in" /></button>
          <button aria-label="Zoom out" title="Zoom out" onClick={() => { const vp = viewApi.vp!; vp.zoomAt(0.8, vp.target.clone()); }}><Icon name="zoom-out" /></button>
          <button aria-label="Perspective or orthographic" aria-pressed={(ortho)} title={ortho ? 'Orthographic' : 'Perspective'} onClick={() => store.set({ ortho: !ortho })}><Icon name="perspective" /></button>
        </div>
      </div>
      <div class="readout num" ref={ro} style={{ left: 0, top: 0, visibility: 'hidden' }} data-testid="readout">
        {model && readouts && <>
          <div class="h"><span>{CORNER_NAME[active]}</span><span data-testid="readout-source">{source === 'exact' ? 'exact' : source === 'interpolated' ? 'interpolated' : 'solving'}</span></div>
          <div class="r"><span>Bump</span><b data-testid="ro-bump">{fmt(readouts.bump_mm, 2)}</b><i>mm</i></div>
          <div class="r"><span>Motion ratio</span><b data-testid="ro-mr">{fmt(readouts.motion_ratio, 4)}</b><i /></div>
          <div class="r"><span>Wheel rate</span><b data-testid="ro-wr">{readouts.wheel_rate_N_per_mm == null ? 'no spring' : fmt(readouts.wheel_rate_N_per_mm, 2)}</b><i>N/mm</i></div>
          <div class="r"><span>Camber</span><b data-testid="ro-camber">{fmt(readouts.camber_deg, 3)}</b><i>deg</i></div>
          <div class="r"><span>Toe (+ in)</span><b data-testid="ro-toe">{fmt(readouts.toe_deg, 3)}</b><i>deg</i></div>
          <div class="r"><span>Damper length</span><b data-testid="ro-damper">{fmt(readouts.damper_length_mm, 2)}</b><i>mm</i></div>
        </>}
      </div>
      <div class="ptlabel" ref={lbl} style={{ left: 0, top: 0, visibility: 'hidden' }}>{sel?.type === 'point' ? sel.key : ''}</div>
      {limit && <div class="limit" role="status" data-testid="limit"><Icon name="alert-triangle" />{limit}</div>}
      {!model && <div class="start"><div class="muted">Open a car to start.</div></div>}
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
  const R = motion === 'bump' ? kin.range() : motion === 'roll' ? kin.rollRange() : kin.rackRange();
  const val = motion === 'bump' ? bump : motion === 'roll' ? roll : rack;
  const unit = motion === 'roll' ? 'deg' : 'mm';
  const set = (v: number, live: boolean) => {
    if (motion === 'bump') kin.setBump(active, v, live);
    else if (motion === 'roll') kin.setRoll(v, live);
    else kin.setRack(v, live);
  };
  const label = motion === 'bump' ? `Bump, ${CORNER_NAME[active].toLowerCase()}` : motion === 'roll' ? 'Roll' : 'Rack';
  const hint = motion === 'bump' ? `${unit} of ${-R} to ${R}; design travel ${kin.travel()}` : motion === 'roll'
    ? `deg of ${-R} to ${R}, right side down positive` : `mm of ${-R} to ${R}, toward the left positive`;
  return <div class="motionbar">
    <button class="play" aria-label={playing ? 'Stop' : 'Play'} onClick={() => kin.play()} data-testid="play"><Icon name={playing ? 'player-pause' : 'player-play'} size={14} /></button>
    <label for="motion-slider">{label}</label>
    <input id="motion-slider" data-testid="slider" type="range" min={-R} max={R} step={motion === 'roll' ? 0.05 : 0.25} value={val}
      onInput={(e) => set(parseFloat((e.target as HTMLInputElement).value), true)}
      onChange={(e) => set(parseFloat((e.target as HTMLInputElement).value), false)} disabled={motion === 'steer' && !p.hasRack} />
    <input class="val num" aria-label={`${label} in ${unit}`} value={fmt(val, motion === 'roll' ? 2 : 2)} data-testid="slider-value"
      onKeyDown={(e) => { if (e.key === 'Enter') { const v = parseFloat((e.target as HTMLInputElement).value); if (isFinite(v)) set(v, false); } }} />
    <span class="hint">{hint}</span>
  </div>;
}
