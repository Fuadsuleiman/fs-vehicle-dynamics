// The guided tour: eight steps over the real workspace, each a spotlight on one region and a short card (what it
// is, one thing to try). Next / Back / Skip; arrow keys and Escape; focus stays in the card and returns where it was.
// Offered once after the first car opens (welcome.ts), and from File, Help, the title bar's help button and F1.
import { useLayoutEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { store, useStore } from '../store';
import { finishTour, startTour } from '../welcome';

type Step = { id: string; title: string; text: string; tryit: string; targets: string[]; prepare?: () => void };

export const TOUR: Step[] = [
  { id: 'file', title: 'File menu', targets: ['[data-testid="file-menu"]'],
    text: 'Open and save projects (Ctrl+S), compare with another design, export a report, and reopen recent files. Help and this tour are at the bottom.',
    tryit: 'Press F1 at any time to see this tour again.' },
  { id: 'kinematics', title: 'Kinematics ribbon', targets: ['[data-testid="tab-kinematics"]', '.ribbon'],
    text: 'The commands for the open car: motion (bump, roll, steer, play), the view, the analyses (2D views, clearance, forces, measure, section) and the results.',
    tryit: 'Choose Roll, then drag a tyre in the 3D view.' },
  { id: 'tabs', title: 'Checks and Simulation', targets: ['[data-testid="tab-checks"]', '[data-testid="tab-simulation"]'],
    text: 'Checks tests the setup against Formula Student, club race or road limits and explains each finding. Simulation runs skidpad, acceleration, autocross and track events with the car.',
    tryit: 'Open Checks and choose Run checks.' },
  { id: 'tree', title: 'Model tree', targets: ['aside[aria-label="Model"]'],
    text: 'The axles, the corners and every hardpoint of the car, by link family. The search field finds a point or a CAD part.',
    tryit: 'Select a point to see its coordinates in Properties.' },
  { id: 'view', title: '3D view', targets: ['section[aria-label="Graphics"]'],
    text: 'The car at the current pose. Drag a tyre to move that corner; the view cube and the buttons beside it fit, zoom and switch the projection. Mouse navigation follows your CAD tool (View tab).',
    tryit: 'Press F to fit the car, or click a face of the view cube.' },
  { id: 'props', title: 'Properties', targets: ['aside[aria-label="Properties"]'],
    text: 'The selected point or corner. Type new coordinates to move a hardpoint; the engine solves the corner again at once. Ctrl+Z undoes, Save writes your hardpoint files.',
    tryit: 'Select a point, change its z by a few mm and watch the camber curve.' },
  { id: 'results', title: 'Results and curves', targets: ['section[aria-label="Results"]'],
    text: 'Curves plots camber, toe, roll centre height and motion ratio over the travel. The other tabs hold the check findings, clearance, member forces and measurements.',
    tryit: 'Hover a curve to read the value at that travel.' },
  { id: 'status', title: 'Status bar', targets: ['[data-testid="statusbar"]'],
    text: 'What the engine is doing, the residual and condition of the last exact solve, the axis convention, the units and the active limits.',
    tryit: 'Watch it while you drag: interpolated values are confirmed by an exact solve on release.' },
];

type Rect = { x: number; y: number; w: number; h: number };
const PAD = 4;

function targetRect(st: Step): Rect | null {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const sel of st.targets) {
    const el = document.querySelector(sel);
    if (!el) continue;
    const r = el.getBoundingClientRect();
    if (!r.width || !r.height) continue;
    x0 = Math.min(x0, r.left); y0 = Math.min(y0, r.top); x1 = Math.max(x1, r.right); y1 = Math.max(y1, r.bottom);
  }
  if (!isFinite(x0)) return null;
  const W = window.innerWidth, H = window.innerHeight;
  x0 = Math.max(0, x0 - PAD); y0 = Math.max(0, y0 - PAD); x1 = Math.min(W, x1 + PAD); y1 = Math.min(H, y1 + PAD);
  return { x: x0, y: y0, w: x1 - x0, h: y1 - y0 };
}

/** The card beside the spotlight: below, above, right or left of it, whichever fits; else inside it, kept on screen. */
function cardPos(r: Rect | null, cw: number, ch: number): { left: number; top: number } {
  const W = window.innerWidth, H = window.innerHeight, m = 10;
  const clampX = (x: number) => Math.max(m, Math.min(W - cw - m, x));
  const clampY = (y: number) => Math.max(m, Math.min(H - ch - m, y));
  if (!r) return { left: (W - cw) / 2, top: (H - ch) / 2 };
  const sides = [
    { left: clampX(r.x), top: r.y + r.h + m },           // below
    { left: clampX(r.x), top: r.y - m - ch },            // above
    { left: r.x + r.w + m, top: clampY(r.y) },           // right
    { left: r.x - m - cw, top: clampY(r.y) },            // left
  ];
  for (const p of sides) if (p.left >= m && p.top >= m && p.left + cw <= W - m && p.top + ch <= H - m) return p;
  // nothing fits beside it (a large region in a small window): the place on screen that covers the least of it
  const cover = (p: { left: number; top: number }) => Math.max(0, Math.min(r.x + r.w, p.left + cw) - Math.max(r.x, p.left))
    * Math.max(0, Math.min(r.y + r.h, p.top + ch) - Math.max(r.y, p.top));
  const cands = sides.map((p) => ({ left: clampX(p.left), top: clampY(p.top) }));
  return cands.reduce((a, b) => (cover(b) < cover(a) ? b : a));
}

export function Tour() {
  const step = useStore((s) => s.tour);
  const theme = useStore((s) => s.theme);
  const card = useRef<HTMLDivElement>(null);
  const back = useRef<HTMLElement | null>(null);
  const [rect, setRect] = useState<Rect | null>(null);
  const [pos, setPos] = useState({ left: -9999, top: -9999 });
  const open = step !== null;
  const st = open ? TOUR[Math.min(step!, TOUR.length - 1)] : null;

  // remember where focus was (before the card takes it), and give it back when the tour ends
  useLayoutEffect(() => {
    if (!open) return;
    back.current = document.activeElement as HTMLElement | null;
    return () => { const b = back.current; if (b && document.contains(b)) b.focus(); };
  }, [open]);

  const measure = () => {
    if (!st) return;
    const r = targetRect(st);
    setRect(r);
    const c = card.current;
    if (c) setPos(cardPos(r, c.offsetWidth, c.offsetHeight));
  };
  useLayoutEffect(() => {
    if (!st) return;
    st.prepare?.();
    measure();
    const f = requestAnimationFrame(measure);       // after the layout settles (fonts, the ribbon)
    card.current?.querySelector<HTMLElement>('[data-autofocus]')?.focus();
    window.addEventListener('resize', measure);
    return () => { cancelAnimationFrame(f); window.removeEventListener('resize', measure); };
  }, [step, theme]);

  useLayoutEffect(() => {
    if (!open) return;
    // capture phase: the workspace's own keys (F to fit, Ctrl+Z) wait while the tour is open
    const onKey = (e: KeyboardEvent) => {
      const s = store.get().tour;
      if (s === null) return;
      if (e.key === 'Escape') { e.preventDefault(); e.stopImmediatePropagation(); finishTour(false); return; }
      if (e.key === 'ArrowRight') { e.preventDefault(); e.stopImmediatePropagation(); go(s + 1); return; }
      if (e.key === 'ArrowLeft') { e.preventDefault(); e.stopImmediatePropagation(); go(s - 1); return; }
      if (e.key === 'Tab' && card.current) {
        const f = [...card.current.querySelectorAll<HTMLElement>('button:not(:disabled)')];
        const i = f.indexOf(document.activeElement as HTMLElement);
        e.preventDefault(); e.stopImmediatePropagation();
        const n = e.shiftKey ? (i <= 0 ? f.length - 1 : i - 1) : (i < 0 || i === f.length - 1 ? 0 : i + 1);
        f[n]?.focus();
        return;
      }
      // anything else (F, Ctrl+Z, letters) stays with the tour while it is open, except F1 which restarts it
      if (e.key !== 'Enter' && e.key !== ' ' && e.key !== 'F1') e.stopImmediatePropagation();
    };
    window.addEventListener('keydown', onKey, true);
    return () => window.removeEventListener('keydown', onKey, true);
  }, [open]);

  if (!open || !st) return null;
  const i = step!;
  const last = i === TOUR.length - 1;
  function go(n: number) {
    if (n < 0) return;
    if (n >= TOUR.length) { finishTour(true); return; }
    store.set({ tour: n });
  }
  return <div class="tour" data-testid="tour">
    {rect ? <div class="tour-spot" style={{ left: `${rect.x}px`, top: `${rect.y}px`, width: `${rect.w}px`, height: `${rect.h}px` }} data-testid="tour-spot" />
      : <div class="tour-dim" />}
    <div class="tour-card" ref={card} role="dialog" aria-modal="true" aria-labelledby="tour-title" aria-describedby="tour-text"
      style={{ left: `${pos.left}px`, top: `${pos.top}px` }} data-testid="tour-card" data-step={st.id}>
      <div class="tour-head"><span id="tour-title" class="t">{st.title}</span>
        <span class="muted small" aria-live="polite" data-testid="tour-count">Step {i + 1} of {TOUR.length}</span></div>
      <div id="tour-text" class="tour-body">
        <p>{st.text}</p>
        <p class="tryit"><Icon name="bulb" size={15} /><span><b>Try:</b> {st.tryit}</span></p>
      </div>
      <div class="tour-foot">
        <button class="btn link" onClick={() => finishTour(false)} data-testid="tour-skip">Skip tour</button>
        <span class="sp" />
        <button class="btn" disabled={i === 0} onClick={() => go(i - 1)} data-testid="tour-back">Back</button>
        <button class="btn primary" data-autofocus onClick={() => go(i + 1)} data-testid="tour-next">{last ? 'Done' : 'Next'}</button>
      </div>
      <div class="muted small keys">Arrow keys move between steps, Esc closes the tour.</div>
    </div>
  </div>;
}

/** Run the tour from a menu, button or key, showing why when it cannot start. */
export function runTour() {
  startTour().catch((e: any) => store.set({ notice: e.message || String(e) }));
}

/** The one-time offer after the first car opens, and any message that must not go unseen. Non-modal. */
export function TourOffer() {
  const offer = useStore((s) => s.tourOffer);
  const tour = useStore((s) => s.tour);
  const notice = useStore((s) => s.notice);
  if (notice) {
    return <div class="toast" role="alert" data-testid="notice">
      <Icon name="alert-triangle" size={16} class="sev-warning" /><span class="msg">{notice}</span>
      <button class="iconbtn" aria-label="Close the message" onClick={() => store.set({ notice: null })}><Icon name="x" size={14} /></button>
    </div>;
  }
  if (!offer || tour !== null) return null;
  return <div class="toast" role="dialog" aria-modal="false" aria-labelledby="offer-t" data-testid="tour-offer">
    <Icon name="compass" size={18} />
    <div class="msg"><div id="offer-t" class="t">New to suspkin?</div>
      <div class="muted">A short tour shows where things are: {TOUR.length} steps, about a minute. Help, Guided tour or F1 brings it back later.</div></div>
    <div class="offer-btns">
      <button class="btn" data-testid="tour-offer-no" onClick={() => finishTour(false)}>Not now</button>
      <button class="btn primary" data-testid="tour-offer-yes" onClick={runTour}>Take the tour</button>
    </div>
  </div>;
}
