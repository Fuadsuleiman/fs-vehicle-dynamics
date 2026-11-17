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
    UF: [210, 112], UR: [262, 136], LF: [190, 318], LR: [246, 344],
    UBJ: [470, 124], LBJ: [482, 330], WC: [548, 228], SP: [512, 228], CP: [548, 404],
    TRO: [500, 270], TRI: [176, 262],
  };
  if (rod) {
    Object.assign(pts, pull
      ? { PO: [438, 148], PI: [282, 380], RA1: [214, 384], RA2: [238, 404], RD: [176, 352], DC: [62, 330] }
      : { PO: [440, 312], PI: [282, 70], RA1: [214, 66], RA2: [238, 88], RD: [170, 46], DC: [58, 76] });
  } else if (top?.damper?.attach && top.damper.attach !== 'none') {
    Object.assign(pts, { RD: [420, 318], DC: [330, 64] });
  }
  const parts: Layout['parts'] = [
    { label: 'Upper wishbone', at: [330, 108], family: 'upper', path: `M${P(pts.UF)} L${P(pts.UBJ)} L${P(pts.UR)} Z` },
    { label: 'Lower wishbone', at: [330, 356], family: 'lower', path: `M${P(pts.LF)} L${P(pts.LBJ)} L${P(pts.LR)} Z` },
    { label: 'Upright', at: [446, 226], family: 'upright', path: `M${P(pts.UBJ)} L${P(pts.SP)} L${P(pts.LBJ)} M${P(pts.SP)} L${P(pts.TRO)}` },
    { label: front ? 'Tie rod' : 'Toe link', at: [330, 284], family: 'tierod', path: `M${P(pts.TRI)} L${P(pts.TRO)}` },
  ];
  if (rod) {
    parts.push({ label: pull ? 'Pull rod' : 'Pushrod', at: pull ? [372, 250] : [376, 196], family: 'rod', path: `M${P(pts.PO)} L${P(pts.PI)}` });
    parts.push({ label: 'Rocker', at: pull ? [246, 418] : [246, 30], family: 'rod',
      path: `M${P(pts.PI)} L${P(pts.RA1)} L${P(pts.RD)} Z` });
    parts.push({ label: 'Damper', at: pull ? [110, 360] : [108, 40], family: 'rod', path: `M${P(pts.RD)} L${P(pts.DC)}` });
  } else if (pts.RD) {
    parts.push({ label: 'Damper', at: [392, 190], family: 'rod', path: `M${P(pts.RD)} L${P(pts.DC)}` });
  }
  return { pts, parts };
}

const INBOARD = new Set(['LF', 'LR', 'UF', 'UR', 'TRI', 'RA1', 'RA2', 'DC']);
// where each label sits against its point (so neighbours do not overlap): dx, dy, text anchor
const LABEL_AT: Record<string, [number, number, 'start' | 'middle' | 'end']> = {
  UF: [-8, -12, 'end'], UR: [0, 22, 'middle'], LF: [-8, -10, 'end'], LR: [0, 22, 'middle'], UBJ: [0, -12, 'middle'],
  LBJ: [-10, 20, 'end'], WC: [12, -10, 'start'], SP: [-8, -12, 'end'], CP: [0, 22, 'middle'], TRO: [10, 20, 'start'],
  TRI: [-8, 20, 'end'], PO: [10, -8, 'start'], PI: [10, -8, 'start'], RA1: [-10, -8, 'end'], RA2: [10, 16, 'start'],
  RD: [-8, -10, 'end'], DC: [0, 20, 'middle'],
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
    <svg viewBox="0 0 620 440" role="img" aria-label={`Diagram of the ${front ? 'front' : 'rear'} corner with its hardpoints`}>
      <rect class="tyre" x="528" y="44" width="40" height="360" rx="14" />
      <line class="ground" x1="20" y1="404" x2="600" y2="404" />
      {L.parts.map((m) => <g class={`member ${m.family}`}>
        <path d={m.path} />
        <text x={m.at[0]} y={m.at[1]} text-anchor="middle">{m.label}</text>
      </g>)}
      <text class="partlabel" x="548" y="34" text-anchor="middle">Wheel</text>
      {keys.map((k) => {
        const r = byKey[k];
        const [x, y] = L.pts[k];
        const st = state(r);
        const [dx, dy, anchor] = LABEL_AT[k] ?? [0, 20, 'middle'];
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
