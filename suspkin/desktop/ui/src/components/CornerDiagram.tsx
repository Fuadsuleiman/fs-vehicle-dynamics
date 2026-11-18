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
  // the rod's outer end and a damper that is not on the rocker sit on the body their attach names
  const rodAt = top?.rod?.attach ?? (pull ? 'upper_wishbone' : 'lower_wishbone');
  const ON: Record<string, XY> = { lower_wishbone: [470, 347], upper_wishbone: [470, 158], upright: [524, 236] };
  const dmp = top?.damper?.attach && top.damper.attach !== 'none' ? String(top.damper.attach) : null;
  const onRocker = !!rod && (dmp === 'rocker' || dmp === null && !top?.damper);
  if (rod) {
    Object.assign(pts, pull
      ? { PO: ON[rodAt] ?? [490, 178], PI: [360, 400], RA1: [300, 392], RA2: [325, 414] }
      : { PO: ON[rodAt] ?? [470, 344], PI: [360, 70], RA1: [300, 90], RA2: [325, 112] });
    if (onRocker) Object.assign(pts, pull ? { RD: [230, 424], DC: [90, 372] } : { RD: [230, 42], DC: [90, 110] });
  }
  if (dmp && dmp !== 'rocker') {
    // damper on a wishbone or the upright: its moving end on that body, the chassis end above it
    const rd: XY = dmp === 'upper_wishbone' ? [430, 157] : dmp === 'upright' ? [523, 210] : [430, 346];
    Object.assign(pts, { RD: rd, DC: [rd[0] - 50, dmp === 'upper_wishbone' ? 40 : 80] });
  }
  // the topology says whether the steering link is a rack's tie rod or a fixed toe link
  const st = typeof top?.steering === 'string' ? top.steering : top?.steering?.type;
  const link = st === 'rack' ? 'Tie rod' : st === 'fixed_toe_link' ? 'Toe link (fixed, no steering)' : front ? 'Tie rod' : 'Toe link (fixed, no steering)';
  const parts: Layout['parts'] = [
    { label: 'Upper wishbone', at: [340, 207], family: 'upper', path: `M${P(pts.UF)} L${P(pts.UBJ)} L${P(pts.UR)} Z` },
    { label: 'Lower wishbone', at: [400, 398], family: 'lower', path: `M${P(pts.LF)} L${P(pts.LBJ)} L${P(pts.LR)} Z` },
    { label: 'Upright', at: [516, 228], family: 'upright', path: `M${P(pts.UBJ)} L${P(pts.LBJ)} M525,255 L${P(pts.WC)} M527,300 L${P(pts.TRO)}` },
    { label: link, at: [370, 272], family: 'tierod', path: `M${P(pts.TRI)} L${P(pts.TRO)}` },
  ];
  if (rod) {
    const mid: XY = [(pts.PO[0] + pts.PI[0]) / 2, (pts.PO[1] + pts.PI[1]) / 2];
    parts.push({ label: pull ? 'Pull rod' : 'Pushrod', at: [mid[0] + 34, mid[1] + (pull ? -20 : 10)], family: 'rod', path: `M${P(pts.PO)} L${P(pts.PI)}` });
    parts.push({ label: 'Rocker', at: pull ? [330, 452] : [392, 100], family: 'rod',
      path: onRocker ? `M${P(pts.PI)} L${P(pts.RA1)} L${P(pts.RD)} Z M${P(pts.RA1)} L${P(pts.RA2)}` : `M${P(pts.PI)} L${P(pts.RA1)} L${P(pts.RA2)}` });
  }
  if (pts.RD) {
    const at: XY = onRocker ? (pull ? [150, 380] : [130, 64]) : [(pts.RD[0] + pts.DC[0]) / 2 + 30, (pts.RD[1] + pts.DC[1]) / 2 - 6];
    parts.push({ label: 'Damper', at, family: 'rod', path: `M${P(pts.RD)} L${P(pts.DC)}` });
  }
  return { pts, parts };
}

/** What the diagram says about a point: where it came from, in words a user can act on. */
export function pointState(r: Row, top?: any, from?: string): { cls: string; word: string; text: string } {
  const toe = (typeof top?.steering === 'string' ? top.steering : top?.steering?.type) === 'fixed_toe_link';
  if (r.status === 'missing') return { cls: 'missing', word: 'missing', text: from ? `Not in ${from}.` : 'Not found in the CAD.' };
  if (r.status === 'skipped') return { cls: 'skipped', word: 'skipped', text: 'Skipped.' };
  if (r.how === 'assumed') return { cls: 'assumed', word: 'assumed', text: toe ? 'Assumed: the toe link (fixed, no steering) is not designed yet.' : 'Assumed: the steering is not designed yet.' };
  if (r.how === 'mirror') return { cls: 'typed', word: 'mirrored', text: `Mirrored from the other side${r.mirror ? ` (${r.mirror})` : ''}.` };
  if (r.how === 'file') return { cls: 'typed', word: from ? 'given' : 'filled', text: from ? `Read from ${from}.` : 'Filled from a file.' };
  if (r.how === 'hand' || r.source === 'typed' || r.pick_status === 'typed') return { cls: 'typed', word: 'typed', text: 'Typed by you.' };
  if (r.source === 'picked' && r.how === 'surface') return { cls: 'unsure', word: 'picked on a surface', text: 'Picked by you on a surface, not a joint centre: check it.' };
  if (r.source === 'picked') return { cls: 'found', word: 'picked', text: `Picked by you in 3D${r.note ? ` (${r.note})` : ''}.` };
  if (r.status === 'proposed' && r.confidence && r.confidence !== 'high')
    return { cls: 'unsure', word: `proposed, ${r.confidence} confidence`, text: `Proposed at ${r.confidence} confidence: check it in 3D.` };
  if (r.status === 'proposed') return { cls: 'found', word: 'found, not confirmed yet', text: 'Found in the CAD, not confirmed yet.' };
  return { cls: 'found', word: r.confidence && r.confidence !== 'high' ? `found, ${r.confidence} confidence` : 'found',
    text: r.confidence && r.confidence !== 'high' ? `Found in the CAD at ${r.confidence} confidence.` : 'Found in the CAD.' };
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
  onShow3d?: () => void; /** where the points come from when not the CAD ('the workbook') */ from?: string }) {
  const front = p.corner.startsWith('F');
  const L = layout(p.top, front);
  const byKey = Object.fromEntries(p.rows.map((r) => [r.key, r]));
  const sel = p.selected ? byKey[p.selected] : null;
  const keys = Object.keys(L.pts).filter((k) => byKey[k]);
  const missing = p.rows.filter((r) => r.status === 'missing').length;
  const side = p.corner.endsWith('L') ? 'left' : 'right';
  return <div class="sw-diagram" data-testid="sw-diagram">
    <div class="sw-dcap small">
      <span><b>{front ? 'Front' : 'Rear'} {side} corner</b><span class="muted">, a generic double wishbone seen from the front of the car{side === 'right' ? ' (drawn as the left one)' : ''}</span></span>
      {missing > 0 && <span class="sw-dmiss" data-testid="sw-diagram-missing">{missing} missing, in red</span>}
    </div>
    <svg viewBox="0 0 720 470" role="group" aria-label={`Diagram of the ${front ? 'front' : 'rear'} ${side} corner: click a point to select it`}>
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
        const st = pointState(r, p.top, p.from);
        const [dx, dy, anchor] = (p.top?.rod?.type === 'pullrod' && LABEL_PULL[k]) || LABEL_AT[k] || [0, 20, 'middle'];
        const isSel = k === p.selected;
        return <g class={`hp ${st.cls}${isSel ? ' sel' : ''}`} data-testid={`sw-dp-${k}`} data-state={st.word} role="button" tabIndex={0}
          aria-label={`${plainName(k, p.top)} (${k}), ${st.word}`} onClick={() => p.onPick(k)} onKeyDown={(e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); p.onPick(k); } }}>
          {isSel && <circle class="halo" cx={x} cy={y} r="13" />}
          {INBOARD.has(k) ? <rect x={x - 6} y={y - 6} width="12" height="12" /> : <circle cx={x} cy={y} r="6.5" />}
          <text x={x + dx} y={y + dy} text-anchor={anchor}>{plainName(k, p.top, true)}</text>
        </g>;
      })}
    </svg>
    <div class="sw-dsel small" data-testid="sw-diagram-sel">
      {sel ? <>
        <b>{plainName(sel.key, p.top)} ({sel.key})</b><span>: {plainWhat(sel.key, p.top)}.</span>
        <span class="muted" data-testid="sw-diagram-state"> {pointState(sel, p.top, p.from).text}</span>
        {p.onShow3d && <>{' '}<button class="btn tbtn" data-testid="sw-diagram-3d" onClick={p.onShow3d}>Show in 3D</button></>}
      </> : <span class="muted" data-testid="sw-diagram-key">{p.from ? `Click a point to select it. Red: not in ${p.from} (or a problem in its row). Hollow: given. Dashed: assumed or skipped.`
        : 'Click a point to select it. Red: not in the CAD. Orange ring: proposed below high confidence, check it. Hollow: typed, mirrored or filled. Dashed: assumed or skipped.'}</span>}
    </div>
  </div>;
}
