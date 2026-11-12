// Axial-force colouring of links: a diverging purple (compression) to orange (tension) ramp after ColorBrewer
// PuOr, which stays distinct under the common colour-vision deficiencies. Stops are CSS tokens (styles.css,
// DESIGN.md) so the ramp is darker than the light viewport and lighter than the dark one.
import * as THREE from 'three';

/** Ramp stops from full compression to full tension. */
export const FORCE_STOPS = ['--force-c2', '--force-c1', '--force-0', '--force-t1', '--force-t2'];

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

/** End of the symmetric scale: the largest |force| rounded up to a 1-2-5 step of about a tenth of it (3619 N
 *  gives 4000 N), so the strongest link reaches the end colours and the others keep visible colour. */
export function niceMax(max: number): number {
  if (!(max > 0) || !isFinite(max)) return 1000;
  const t = max / 10, p = Math.pow(10, Math.floor(Math.log10(t)));
  const step = [1, 2, 5, 10].map((m) => m * p).find((x) => x >= t)!;
  return Math.ceil(max / step - 1e-9) * step;
}

/** Colour of an axial force (N, tension +) on a symmetric scale of +-scale. */
export function forceColor(axial: number, scale: number, out = new THREE.Color()): THREE.Color {
  const s = Math.max(-1, Math.min(1, axial / scale));         // -1 compression ... +1 tension
  const x = (s + 1) * 2;                                       // 0 ... 4 across the five stops
  const i = Math.min(3, Math.floor(x));
  return out.copy(css(FORCE_STOPS[i])).lerp(css(FORCE_STOPS[i + 1]), x - i);
}

/** CSS linear-gradient of the ramp (legend). */
export function forceGradient(): string {
  return `linear-gradient(to right, ${FORCE_STOPS.map((v) => `var(${v})`).join(', ')})`;
}

/** Plain-language axial force. */
export function forceText(n: number | null | undefined): string {
  if (n == null || !isFinite(n)) return '-';
  const a = Math.abs(n);
  return `${a < 0.5 ? '0' : (n > 0 ? '+' : '-') + a.toFixed(0)} N${a < 0.5 ? '' : n > 0 ? ' tension' : ' compression'}`;
}
