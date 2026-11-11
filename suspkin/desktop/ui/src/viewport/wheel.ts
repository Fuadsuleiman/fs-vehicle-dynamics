// Parametric tyre and rim (three.js), shared by the kinematics viewport and any replay view.
//
// Sizes come from the engine's wheel description (server/visuals.py wheel_geometry: tyre file, tyre block, rims
// preset or a labelled default). The orientation is never computed here from angles: the group is placed at the
// engine's wheel centre with its local +Y on the engine's outboard spin axis, spin_sign (SP - WC) / |SP - WC|, so
// camber and toe at every pose are exactly the engine's.
import * as THREE from 'three';
import type { RimSpec, TyreSpec } from '../store';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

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

export type WheelParts = { group: THREE.Group; tyre: THREE.LOD; rim: THREE.LOD; spec: { tyre: TyreSpec; rim: RimSpec } };

/** Segments around the wheel near the camera and beyond ``FAR_MM`` (THREE.LOD picks one per frame). */
export const WHEEL_SEGMENTS = { near: 48, far: 18 };
export const FAR_MM = 3500;

const geomCache = new Map<string, { tyre: THREE.BufferGeometry; rim: THREE.BufferGeometry }>();

/** Tyre and rim geometry of a wheel spec at a segment count, shared by every wheel with that spec (the four
 *  corners of a car usually need two). The rim is one geometry: barrel, hub and spokes merged (one draw call). */
export function wheelGeometry(spec: { tyre: TyreSpec; rim: RimSpec }, segments: number) {
  const key = JSON.stringify([spec.tyre, spec.rim, segments]);
  let g = geomCache.get(key);
  if (g) return g;
  const t = spec.tyre, r = spec.rim;
  const tyre = new THREE.LatheGeometry(tyreProfile(t, Math.min(r.width_mm / 2, t.section_width_mm / 2 - 4)), segments);
  const parts: THREE.BufferGeometry[] = [new THREE.LatheGeometry(rimProfile(r), segments)];
  // wheel face near the outboard edge of the barrel: hub and spokes
  const faceY = r.offset_mm + r.width_mm * 0.18;
  const rb = Math.min(r.barrel_radius_mm, r.diameter_mm / 2 - 6);
  const hubR = Math.max(35, rb * 0.28);
  parts.push(new THREE.CylinderGeometry(hubR, hubR, 28, Math.max(12, Math.round(segments / 2)), 1, false).translate(0, faceY, 0));
  const n = Math.max(0, Math.round(r.spokes));
  const spokeLen = rb - hubR + 4;
  for (let i = 0; i < n; i++) {
    const a = i / n * Math.PI * 2;
    const rad = hubR + spokeLen / 2 - 2;
    const b = new THREE.BoxGeometry(Math.max(14, rb * 0.13), 16, spokeLen);
    b.applyMatrix4(new THREE.Matrix4().makeRotationY(-a + Math.PI / 2).setPosition(Math.cos(a) * rad, faceY + 4, Math.sin(a) * rad));
    parts.push(b);
  }
  const flat = parts.map((p) => (p.index ? p.toNonIndexed() : p));
  for (const p of flat) { p.deleteAttribute('uv'); if (!p.getAttribute('normal')) p.computeVertexNormals(); }
  const rim = mergeGeometries(flat, false)!;
  rim.userData.spokes = n;
  g = { tyre, rim };
  geomCache.set(key, g);
  return g;
}

/** A wheel: tyre and rim with ``spokes`` spokes and a hub, local +Y outboard along the spin axis, origin at the
 *  wheel centre. Geometry is shared between wheels of one spec; fewer segments beyond FAR_MM from the camera.
 *  The tyre is single-sided and see-through (the linkage reads through it), the rim opaque. */
export function buildWheel(spec: { tyre: TyreSpec; rim: RimSpec }, mat: MatFn = defaultMat): WheelParts {
  const group = new THREE.Group();
  group.name = 'wheel';
  const near = wheelGeometry(spec, WHEEL_SEGMENTS.near), far = wheelGeometry(spec, WHEEL_SEGMENTS.far);
  const tyreMat = mat('--tyre', { transparent: true, opacity: 0.6, side: THREE.FrontSide, depthWrite: false, roughness: 0.9 });
  const rimMat = mat('--rim', { metalness: 0.35, roughness: 0.4, side: THREE.DoubleSide });
  const tyre = new THREE.LOD();
  tyre.name = 'tyre';
  const tn = new THREE.Mesh(near.tyre, tyreMat); tn.name = 'tyre-mesh'; tn.renderOrder = 2;
  const tf = new THREE.Mesh(far.tyre, tyreMat); tf.renderOrder = 2;
  tyre.addLevel(tn, 0); tyre.addLevel(tf, FAR_MM);
  const rim = new THREE.LOD();
  rim.name = 'rim';
  rim.userData.spokes = near.rim.userData.spokes;
  rim.addLevel(new THREE.Mesh(near.rim, rimMat), 0); rim.addLevel(new THREE.Mesh(far.rim, rimMat), FAR_MM);
  group.add(tyre, rim);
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
