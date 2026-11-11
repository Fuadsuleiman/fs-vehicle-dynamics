// Front- and side-view values of a corner for the 2D views and the Properties panel: one function, so both show
// exactly the same engine numbers. The engine gives them on the corner's left template (outputs/instant.py,
// sweeps.py columns fvic_*, svic_*, krc_*, anti_*); here they are only moved into the body frame of the drawing
// (axle offset added, y mirrored for a right corner), never recomputed.
import { AXLE_OF, SIDE_OF, fmt, type Corner, type Model, type Readouts } from './store';

export type Anti = { key: string; label: string; value: number | null; share: 'full' | 'given' };
export type CornerIC = {
  fvic: { y: number; z: number } | null; fvicInfinity: boolean;
  svic: { x: number; z: number } | null; svicInfinity: boolean;
  cp: { x: number; y: number; z: number } | null; wc: { x: number; y: number; z: number } | null;
  krc: { y: number; z: number } | null;
  /** Direction (front: y, z; side: x, z) of the swing-arm / force line when the instant centre is at infinity. */
  fvicDir: { y: number; z: number } | null; svicDir: { x: number; z: number } | null;
  braking: Anti; driving: Anti;
};

const v = (r: Readouts, k: string) => (r[k] == null || !isFinite(r[k] as number) ? null : (r[k] as number));

export function cornerIC(model: Model, c: Corner, r: Readouts | undefined): CornerIC | null {
  if (!r) return null;
  // corner solves are on the left template (axle offset added, right side mirrored here); a vehicle (roll) pose
  // sends its values in the body frame already (ic_frame_vehicle)
  const veh = !!r.ic_frame_vehicle;
  const ax = AXLE_OF[c], off = veh ? [0, 0, 0] : model.axles[ax].offset, sy = !veh && SIDE_OF[c] === 'right' ? -1 : 1;
  const fy = v(r, 'fvic_y_mm'), fz = v(r, 'fvic_z_mm'), sx = v(r, 'svic_x_mm'), sz = v(r, 'svic_z_mm');
  const cx = v(r, 'cp_x_mm'), cy = v(r, 'cp_y_mm'), cz = v(r, 'cp_z_mm');
  const wx = v(r, 'wc_x_mm'), wy = v(r, 'wc_y_mm'), wz = v(r, 'wc_z_mm');
  const ky = v(r, 'krc_y_mm'), kz = v(r, 'krc_z_mm');
  const front = ax === 'front';
  const anti = (kind: 'braking' | 'driving'): Anti => {
    const given = v(r, `anti_${kind}_pct`), full = v(r, `anti_${kind}_full_share_pct`);
    const label = kind === 'braking' ? (front ? 'Anti-dive' : 'Anti-rise') : (front ? 'Anti-lift' : 'Anti-squat');
    return { key: `anti_${kind}`, label, value: given ?? full, share: given != null ? 'given' : 'full' };
  };
  return {
    fvic: fy != null && fz != null && !r.fvic_at_infinity ? { y: sy * (fy + off[1]), z: fz + off[2] } : null,
    fvicInfinity: !!r.fvic_at_infinity,
    svic: sx != null && sz != null && !r.svic_at_infinity ? { x: sx + off[0], z: sz + off[2] } : null,
    svicInfinity: !!r.svic_at_infinity,
    cp: cx != null && cy != null && cz != null ? { x: cx + off[0], y: sy * (cy + off[1]), z: cz + off[2] } : null,
    wc: wx != null && wy != null && wz != null ? { x: wx + off[0], y: sy * (wy + off[1]), z: wz + off[2] } : null,
    krc: ky != null && kz != null ? { y: ky, z: kz + off[2] } : null,
    // at infinity: homogeneous direction (Y_P w - v_z, Z_P w + v_y) with w = 0, i.e. (-v_z, v_y) ~ (-1, v_y / v_z);
    // side view (v_z, -v_x) ~ (1, -v_x / v_z) (outputs/instant.py)
    fvicDir: r.fvic_at_infinity && v(r, 'swing_arm_slope') != null ? { y: -sy, z: v(r, 'swing_arm_slope')! } : null,
    svicDir: r.svic_at_infinity && v(r, 'pitch_arm_slope') != null ? { x: 1, z: -v(r, 'pitch_arm_slope')! } : null,
    braking: anti('braking'), driving: anti('driving'),
  };
}

/** The rows both the Properties panel and the 2D views show: [label, testid key, value, unit]. */
export function icRows(ic: CornerIC | null): [string, string, string, string][] {
  const f = (x: number | null | undefined) => fmt(x ?? null, 2);
  return [
    ['Front-view IC y', 'fvic_y', ic?.fvicInfinity ? 'at infinity' : f(ic?.fvic?.y), ic?.fvicInfinity ? '' : 'mm'],
    ['Front-view IC z', 'fvic_z', ic?.fvicInfinity ? 'at infinity' : f(ic?.fvic?.z), ic?.fvicInfinity ? '' : 'mm'],
    ['Side-view IC x', 'svic_x', ic?.svicInfinity ? 'at infinity' : f(ic?.svic?.x), ic?.svicInfinity ? '' : 'mm'],
    ['Side-view IC z', 'svic_z', ic?.svicInfinity ? 'at infinity' : f(ic?.svic?.z), ic?.svicInfinity ? '' : 'mm'],
    [`${ic?.braking.label ?? 'Anti-dive'}${ic?.braking.share === 'full' ? ' (full share)' : ''}`, 'anti_braking', f(ic?.braking.value), '%'],
    [`${ic?.driving.label ?? 'Anti-lift'}${ic?.driving.share === 'full' ? ' (full share)' : ''}`, 'anti_driving', ic?.driving.value == null ? 'undriven' : f(ic.driving.value), ic?.driving.value == null ? '' : '%'],
  ];
}
