// A generic schematic of a double-wishbone corner (DESIGN.md: link-family colours, inboard points as squares, outboard
// as circles): where each hardpoint is on a car, named in plain words, so a user who does not know the abbreviations
// can find the one that is missing. Missing points are red, the selected one is highlighted, the found ones neutral;
// clicking a point selects its row. Front corners have a tie rod to a rack, rear corners a toe link to the chassis;
// the spring path follows the axle's topology (pushrod, pull rod, or a damper on a wishbone).
import { plainName, plainWhat, type Row } from '../stepimport';

type XY = [number, number];
type Layout = { pts: Record<string, XY>; parts: { label: string; at: XY; family: string; path: string }[] };

const P = (xy: XY) => `${xy[0]},${xy[1]}`;

/** Point positions and member drawings, seen from the front of the car, the wheel on the right. */
function layout(top: any, front: boolean): Layout {
  const rod = top?.rod?.type && top.rod.type !== 'none' ? top.rod.type : null;
  const pull = rod === 'pullrod';
  const pts: Record<string, XY> = {
    UF: [250, 150], UR: [300, 180], LF: [240, 340], LR: [290, 370],
    UBJ: [520, 160], LBJ: [530, 350], WC: [640, 255], SP: [590, 255], CP: [640, 440],
    TRO: [548, 300], TRI: [230, 280],
  };
  if (rod) {
    Object.assign(pts, pull
      ? { PO: [490, 178], PI: [360, 400], RA1: [300, 392], RA2: [325, 414], RD: [230, 424], DC: [90, 372] }
      : { PO: [470, 344], PI: [360, 70], RA1: [300, 90], RA2: [325, 112], RD: [230, 42], DC: [90, 110] });
  } else if (top?.damper?.attach && top.damper.attach !== 'none') {
    Object.assign(pts, { RD: [450, 352], DC: [390, 80] });
  }
  const parts: Layout['parts'] = [
    { label: 'Upper wishbone', at: [340, 207], family: 'upper', path: `M${P(pts.UF)} L${P(pts.UBJ)} L${P(pts.UR)} Z` },
    { label: 'Lower wishbone', at: [400, 398], family: 'lower', path: `M${P(pts.LF)} L${P(pts.LBJ)} L${P(pts.LR)} Z` },
    { label: 'Upright', at: [516, 228], family: 'upright', path: `M${P(pts.UBJ)} L${P(pts.LBJ)} M525,255 L${P(pts.WC)} M527,300 L${P(pts.TRO)}` },
    { label: front ? 'Tie rod' : 'Toe link', at: [370, 272], family: 'tierod', path: `M${P(pts.TRI)} L${P(pts.TRO)}` },
  ];
  if (rod) {
    parts.push({ label: pull ? 'Pull rod' : 'Pushrod', at: pull ? [470, 236] : [436, 222], family: 'rod', path: `M${P(pts.PO)} L${P(pts.PI)}` });
    parts.push({ label: 'Rocker', at: pull ? [330, 452] : [392, 100], family: 'rod', path: `M${P(pts.PI)} L${P(pts.RA1)} L${P(pts.RD)} Z M${P(pts.RA1)} L${P(pts.RA2)}` });
    parts.push({ label: 'Damper', at: pull ? [150, 380] : [130, 64], family: 'rod', path: `M${P(pts.RD)} L${P(pts.DC)}` });
  } else if (pts.RD) {
    parts.push({ label: 'Damper', at: [440, 200], family: 'rod', path: `M${P(pts.RD)} L${P(pts.DC)}` });
  }
  return { pts, parts };
}

const INBOARD = new Set(['LF', 'LR', 'UF', 'UR', 'TRI', 'RA1', 'RA2', 'DC']);
// where each label sits against its point (so neighbours do not overlap): dx, dy, text anchor
const LABEL_AT: Record<string, [number, number, 'start' | 'middle' | 'end']> = {
  UF: [-12, 4, 'end'], UR: [-12, 4, 'end'], LF: [-12, 4, 'end'], LR: [-12, 4, 'end'], UBJ: [12, -8, 'start'],
  LBJ: [12, 18, 'start'], WC: [0, -16, 'middle'], SP: [0, 22, 'middle'], CP: [-12, -8, 'end'], TRO: [10, 18, 'start'],
  TRI: [-18, 4, 'end'], PO: [-10, -10, 'end'], PI: [12, -4, 'start'], RA1: [-12, 4, 'end'], RA2: [-12, 10, 'end'],
  RD: [0, -12, 'middle'], DC: [0, 24, 'middle'],
};
const LABEL_PULL: Record<string, [number, number, 'start' | 'middle' | 'end']> = {
  PO: [12, -6, 'start'], PI: [12, 4, 'start'], RD: [0, 24, 'middle'], DC: [0, -12, 'middle'], RA2: [-12, 12, 'end'],
};

export function CornerDiagram(p: { rows: Row[]; selected: string | null; corner: string; top: any; onPick: (key: string) => void;
  onShow3d: () => void }) {
  const front = p.corner.startsWith('F');
  const L = layout(p.top, front);
  const byKey = Object.fromEntries(p.rows.map((r) => [r.key, r]));
  const sel = p.selected ? byKey[p.selected] : null;
  const keys = Object.keys(L.pts).filter((k) => byKey[k]);
  const missing = p.rows.filter((r) => r.status === 'missing').length;
  const side = p.corner.endsWith('L') ? 'left' : 'right';
  const state = (r: Row) => r.status === 'missing' ? 'missing' : r.status === 'skipped' ? 'skipped' : r.how === 'assumed' ? 'assumed' : 'found';
  return <div class="sw-diagram" data-testid="sw-diagram">
    <div class="sw-dcap small">
      <b>{front ? 'Front' : 'Rear'} {side} corner</b><span class="muted">, a generic double wishbone seen from the front of the car{side === 'right' ? ' (drawn as the left one)' : ''}</span>
      {missing > 0 && <span class="sw-dmiss" data-testid="sw-diagram-missing">{missing} missing, in red</span>}
    </div>
    <svg viewBox="0 0 720 470" role="img" aria-label={`Diagram of the ${front ? 'front' : 'rear'} corner with its hardpoints`}>
      <rect class="tyre" x="620" y="70" width="40" height="370" rx="16" />
      <line class="ground" x1="20" y1="440" x2="700" y2="440" />
      {L.parts.map((m) => <g class={`member ${m.family}`}>
        <path d={m.path} />
        <text x={m.at[0]} y={m.at[1]} text-anchor="middle">{m.label}</text>
      </g>)}
      <text class="partlabel" x="640" y="58" text-anchor="middle">Wheel</text>
      {keys.map((k) => {
        const r = byKey[k];
        const [x, y] = L.pts[k];
        const st = state(r);
        const [dx, dy, anchor] = (p.top?.rod?.type === 'pullrod' && LABEL_PULL[k]) || LABEL_AT[k] || [0, 20, 'middle'];
        const isSel = k === p.selected;
        return <g class={`hp ${st}${isSel ? ' sel' : ''}`} data-testid={`sw-dp-${k}`} role="button" tabIndex={0}
          aria-label={`${plainName(k, p.top)} (${k}), ${st}`} onClick={() => p.onPick(k)} onKeyDown={(e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); p.onPick(k); } }}>
          {isSel && <circle class="halo" cx={x} cy={y} r="13" />}
          {INBOARD.has(k) ? <rect x={x - 6} y={y - 6} width="12" height="12" /> : <circle cx={x} cy={y} r="6.5" />}
          <text x={x + dx} y={y + dy} text-anchor={anchor}>{plainName(k, p.top)}</text>
        </g>;
      })}
    </svg>
    <div class="sw-dsel small" data-testid="sw-diagram-sel">
      {sel ? <>
        <b>{plainName(sel.key, p.top)} ({sel.key})</b><span>: {plainWhat(sel.key, p.top)}.</span>
        <span class="muted"> {sel.status === 'missing' ? 'Not found in the CAD.' : sel.status === 'skipped' ? 'Skipped.' : sel.how === 'assumed' ? 'Assumed: the steering is not designed yet.' : 'Found.'}</span>
        {' '}<button class="btn tbtn" data-testid="sw-diagram-3d" onClick={p.onShow3d}>Show in 3D</button>
      </> : <span class="muted">Click a point to select it. Red points are not in the CAD.</span>}
    </div>
  </div>;
}
