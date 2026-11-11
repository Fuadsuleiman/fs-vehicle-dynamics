// Parametric tyre and rim (three.js), shared by the kinematics viewport and any replay view.
//
// Sizes come from the engine's wheel description (server/visuals.py wheel_geometry: tyre file, tyre block, rims
// preset or a labelled default). The orientation is never computed here from angles: the group is placed at the
// engine's wheel centre with its local +Y on the engine's outboard spin axis, spin_sign (SP - WC) / |SP - WC|, so
// camber and toe at every pose are exactly the engine's.
import * as THREE from 'three';
import type { RimSpec, TyreSpec } from '../store';

export type MatFn = (cssVar: string, opts?: THREE.MeshStandardMaterialParameters) => THREE.Material;

function cssColor(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

/** Default material factory (CSS token colours; call applyTheme on the returned materials to recolour). */
export function defaultMat(cssVar: string, opts: THREE.MeshStandardMaterialParameters = {}): THREE.Material {
  const m = new THREE.MeshStandardMaterial({ roughness: 0.55, metalness: 0.05, ...opts });
  m.userData.var = cssVar;
  m.color.copy(cssColor(cssVar));
  return m;
}

/** Tyre cross-section (radius, axial) from the bead to the tread and back: section width W, outer radius R, bead
 *  (rim) radius rb. The sidewall bulges to W/2 at 40 % of the section height; the tread is 80 % of W, crowned. */
export function tyreProfile(t: TyreSpec, beadHalfWidth: number): THREE.Vector2[] {
  const R = t.outer_radius_mm, W = t.section_width_mm, rb = t.rim_diameter_mm / 2;
  const h = Math.max(10, R - rb), cr = Math.min(h * 0.22, W * 0.12), yt = W * 0.4;
  const half: THREE.Vector2[] = [];
  const n = 16;
  for (let i = 0; i <= n; i++) {                     // sidewall: bead -> widest (45 % up) -> shoulder start
    const u = i / n;
    const r = rb + u * (h - cr);
    const y = u <= 0.45 ? beadHalfWidth + (W / 2 - beadHalfWidth) * Math.sin(u / 0.45 * Math.PI / 2)
      : W / 2 - (W / 2 - (yt + cr * 0.3)) * Math.pow((u - 0.45) / 0.55, 1.6);
    half.push(new THREE.Vector2(r, y));
  }
  const y0 = half[half.length - 1].y;
  for (let i = 1; i <= 6; i++) {                     // shoulder: quarter round onto the tread
    const a = i / 6 * Math.PI / 2;
    half.push(new THREE.Vector2(R - cr + Math.sin(a) * cr, yt + (y0 - yt) * Math.cos(a)));
  }
  const pts: THREE.Vector2[] = [];
  for (let i = 0; i < half.length; i++) pts.push(new THREE.Vector2(half[i].x, -half[i].y));
  for (let i = 1; i < 8; i++) {                      // crowned tread
    const y = -yt + i / 8 * 2 * yt;
    pts.push(new THREE.Vector2(R + 1.5 * (1 - Math.pow(y / yt, 2)), y));
  }
  for (let i = half.length - 1; i >= 0; i--) pts.push(new THREE.Vector2(half[i].x, half[i].y));
  return pts;
}

/** Rim cross-section: flanges at the bead radius, bead seats, drop centre at the barrel radius; ``offset`` moves
 *  the rim centre plane outboard. */
export function rimProfile(r: RimSpec): THREE.Vector2[] {
  const rf = r.diameter_mm / 2, rb = Math.min(r.barrel_radius_mm, rf - 6), w = r.width_mm / 2, o = r.offset_mm;
  const p = [
    [rf + 12, -w], [rf + 6, -w + 6], [rf, -w + 10], [rf, -w + 26], [rb, -w + 40], [rb, w - 40], [rf, w - 26], [rf, w - 10],
    [rf + 6, w - 6], [rf + 12, w],
  ];
  return p.map(([x, y]) => new THREE.Vector2(x, y + o));
}

export type WheelParts = { group: THREE.Group; tyre: THREE.Mesh; rim: THREE.Group; spec: { tyre: TyreSpec; rim: RimSpec } };

/** A wheel: tyre and rim with ``spokes`` spokes and a hub, local +Y outboard along the spin axis, origin at the
 *  wheel centre. */
export function buildWheel(spec: { tyre: TyreSpec; rim: RimSpec }, mat: MatFn = defaultMat, segments = 72): WheelParts {
  const group = new THREE.Group();
  group.name = 'wheel';
  const t = spec.tyre, r = spec.rim;
  const tyreGeom = new THREE.LatheGeometry(tyreProfile(t, Math.min(r.width_mm / 2, t.section_width_mm / 2 - 4)), segments);
  const tyre = new THREE.Mesh(tyreGeom, mat('--tyre', { transparent: true, opacity: 0.6, side: THREE.DoubleSide, depthWrite: false, roughness: 0.9 }));
  tyre.name = 'tyre';
  tyre.renderOrder = 2;
  group.add(tyre);
  const rim = new THREE.Group();
  rim.name = 'rim';
  const rimMat = mat('--rim', { metalness: 0.35, roughness: 0.4, side: THREE.DoubleSide, transparent: true, opacity: 0.9 });
  rim.add(new THREE.Mesh(new THREE.LatheGeometry(rimProfile(r), segments), rimMat));
  // wheel face near the outboard edge of the barrel: hub, spokes, centre bore
  const faceY = r.offset_mm + r.width_mm * 0.18;
  const rb = Math.min(r.barrel_radius_mm, r.diameter_mm / 2 - 6);
  const hubR = Math.max(35, rb * 0.28);
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(hubR, hubR, 28, 32, 1, false), rimMat);
  hub.position.y = faceY;
  rim.add(hub);
  const n = Math.max(0, Math.round(r.spokes));
  const spokeLen = rb - hubR + 4;
  const spokeGeom = new THREE.BoxGeometry(Math.max(14, rb * 0.13), 16, spokeLen);
  for (let i = 0; i < n; i++) {
    const a = i / n * Math.PI * 2;
    const s = new THREE.Mesh(spokeGeom, rimMat);
    const rad = hubR + spokeLen / 2 - 2;
    s.position.set(Math.cos(a) * rad, faceY + 4, Math.sin(a) * rad);
    s.rotation.y = -a + Math.PI / 2;
    rim.add(s);
  }
  group.add(rim);
  return { group, tyre, rim, spec };
}

const UP = new THREE.Vector3(0, 1, 0);

/** Place a wheel at the engine's wheel centre with local +Y on its outboard spin axis (spin_sign (SP - WC)). */
export function placeWheel(obj: THREE.Object3D, wc: ArrayLike<number>, sp: ArrayLike<number>, spinSign: number) {
  const d = new THREE.Vector3(sp[0] - wc[0], sp[1] - wc[1], sp[2] - wc[2]).multiplyScalar(spinSign).normalize();
  obj.position.set(wc[0], wc[1], wc[2]);
  obj.quaternion.setFromUnitVectors(UP, d);
}

/** Camber and left-wheel toe (deg) of a placed wheel's outboard axis, by the engine's definitions
 *  (outputs/wheel.py): camber atan2(-a.z, |a_xy|), toe atan2(a.x, a.y). For tests and readouts of the drawing. */
export function wheelAngles(obj: THREE.Object3D, mirrored = false): { camber: number; toe: number } {
  const a = UP.clone().applyQuaternion(obj.getWorldQuaternion(new THREE.Quaternion()));
  if (mirrored) a.y = -a.y;
  const deg = 180 / Math.PI;
  return { camber: Math.atan2(-a.z, Math.hypot(a.x, a.y)) * deg, toe: Math.atan2(a.x, a.y) * deg };
}
