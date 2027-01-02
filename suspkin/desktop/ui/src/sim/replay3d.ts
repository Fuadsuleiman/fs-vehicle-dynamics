// 3D replay of a simulation run: the track, the car body at each frame and the four corners drawn from the engine's
// corner point tables (interpolated at the frame's bump and rack), wheels spinning. World frame: x, y on the
// ground, z up (m); the body frame is ISO 8855 (x forward, y left, z up) with the engine's origin.
import * as THREE from 'three';
import type { Replay, RoadSurface, TrackGeo } from './simapi';

const FAMILY_VAR: Record<string, string> = {
  lower: '--link-lower', upper: '--link-upper', tierod: '--link-tierod', rod: '--link-rod', rocker: '--link-rod',
  damper: '--link-rod', rocker_axis: '--link-rod', upright: '--upright', spindle: '--upright',
};
const RADIUS: Record<string, number> = { lower: 0.008, upper: 0.008, tierod: 0.007, rod: 0.008, rocker: 0.007, damper: 0.014,
  rocker_axis: 0.003, upright: 0.011, spindle: 0.009 };
const CORNERS = ['FL', 'FR', 'RL', 'RR'] as const;
const Y = new THREE.Vector3(0, 1, 0);

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

type CornerVis = { links: { mesh: THREE.Mesh; a: number; b: number; na: string; nb: string }[]; wheel: THREE.Group; spin: THREE.Group };
export type CameraMode = 'track' | 'follow' | 'chase' | 'top';

/** Cone positions (x, y, m) of a track: the FS skidpad from the rules layout (16 cones inside each inner circle, 13
 *  outside each outer circle away from the crossing, the entry and exit lanes), otherwise both edges every few metres. */
export function conePositions(t: TrackGeo): number[][] {
  const out: number[][] = [];
  const info = t.info ?? {};
  if (Array.isArray(info.cones)) return info.cones as number[][];     // a manoeuvre's own cones (lanes, slalom)
  if (t.kind === 'skidpad' && Array.isArray(info.centres_m)) {
    const ri = (info.inner_d_m ?? 15.25) / 2, ro = (info.outer_d_m ?? 21.25) / 2;
    const C: number[][] = info.centres_m;
    for (const c of C) {
      for (let k = 0; k < 16; k++) { const a = (2 * Math.PI * k) / 16; out.push([c[0] + ri * Math.cos(a), c[1] + ri * Math.sin(a)]); }
      // outer circle: the arc that lies outside the other circle's outer circle
      const other = C.find((o) => o !== c)!;
      const arc: number[] = [];
      for (let k = 0; k < 720; k++) {
        const a = (2 * Math.PI * k) / 720;
        const x = c[0] + ro * Math.cos(a), y = c[1] + ro * Math.sin(a);
        if (Math.hypot(x - other[0], y - other[1]) > ro + 1.0 && Math.abs(x) > 2.0) arc.push(a);
      }
      if (arc.length) {
        // the arc can wrap through angle 0: order it from its start
        let start = 0;
        for (let k = 1; k < arc.length; k++) if (arc[k] - arc[k - 1] > 0.05) { start = k; break; }
        const ord = [...arc.slice(start), ...arc.slice(0, start).map((a) => a + 2 * Math.PI)];
        for (let k = 0; k < 13; k++) {
          const a = ord[0] + ((ord[ord.length - 1] - ord[0]) * k) / 12;
          out.push([c[0] + ro * Math.cos(a), c[1] + ro * Math.sin(a)]);
        }
      }
    }
    // entry and exit lanes, 3 m wide, up to the outer circles
    const xs = Math.min(...t.x), xe = Math.max(...t.x);
    for (const side of [-1.5, 1.5]) {
      for (let x = xs; x <= -ro + 0.5; x += 3) out.push([x, side]);
      for (let x = ro - 0.5; x <= xe; x += 3) out.push([x, side]);
    }
    return out;
  }
  if (t.kind === 'rig') return out;
  const step = t.kind === 'accel' || (t.length_m ?? 0) > 400 ? 5 : 3;
  for (const edge of [t.left, t.right]) {
    let acc = step;
    for (let i = 1; i < edge.length; i++) {
      acc += Math.hypot(edge[i][0] - edge[i - 1][0], edge[i][1] - edge[i - 1][1]);
      if (acc >= step) { out.push(edge[i]); acc = 0; }
    }
  }
  return out.slice(0, 4000);
}

/** The ground grid's small cell (m) for a track of this size (m): 1 m for a Formula Student course, coarser for a
 *  circuit, so the grid never has more than about 400 lines each way. */
export function gridCell(size: number): number {
  return size <= 400 ? 1 : size <= 2000 ? 5 : size <= 4000 ? 10 : 20;
}

export class ReplayView {
  host: HTMLElement;
  renderer: THREE.WebGLRenderer;
  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(40, 1, 0.05, 3000);
  world = new THREE.Group();
  trackG = new THREE.Group();
  roadG = new THREE.Group();
  postsG = new THREE.Group();
  posts: THREE.Mesh[] = [];
  postXY: number[][] | null = null;
  car = new THREE.Group();
  body = new THREE.Group();
  corners: CornerVis[] = [];
  replay: Replay | null = null;
  mode: CameraMode = 'track';
  az = -1.95; el = 0.95; dist = 7; zoom = 1;
  bounds = { cx: 0, cy: 0, size: 40 };
  conePos: number[][] = [];
  private trail: THREE.Mesh[] = [];
  private marker: THREE.Mesh | null = null;
  private camYaw: number | null = null;
  private lastT: number | null = null;
  private lastFrame: [number, number, number] | null = null;
  private lastK = 0;
  /** Called when the length of arrow per kN changed (zoom, camera, arrow size): the key quotes it. */
  onScale: (() => void) | null = null;
  private mats = new Map<string, THREE.MeshStandardMaterial>();
  private cyl = new THREE.CylinderGeometry(1, 1, 1, 10);
  private drag: { x: number; y: number } | null = null;
  private dirty = true;
  private pose = { X: new THREE.Vector3(), q: new THREE.Quaternion(), yaw: 0 };
  renders = 0;
  // wheel force arrows (docs/dynamics.md, "Wheel forces on the replay"): per wheel a load arrow standing outboard of
  // the tyre, the tyre's horizontal force lying on the ground from the contact patch, and its grip ellipse
  private forceG = new THREE.Group();
  private forceVis: { fz: THREE.Group; fh: THREE.Group; ring: THREE.Mesh; fhMat: THREE.MeshBasicMaterial }[] = [];
  private forcesOn = true;
  private forceScale = 1;
  /** the forces drawn at the frame shown: load, horizontal force and share of the grip in use, per wheel */
  wheelForces: { Fz: number; Fh: number; used: number | null }[] = [];
  static readonly M_PER_KN = 0.4;

  constructor(host: HTMLElement) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    host.prepend(this.renderer.domElement);
    this.renderer.domElement.setAttribute('aria-label', '3D replay of the run');
    this.camera.up.set(0, 0, 1);
    this.scene.add(this.world);
    this.world.add(this.trackG, this.roadG, this.postsG, this.car);
    this.car.add(this.body);
    const hemi = new THREE.HemisphereLight(0xffffff, 0x8a8f96, 1.6);
    hemi.position.set(0, 0, 1);
    const sun = new THREE.DirectionalLight(0xffffff, 1.4);
    sun.position.set(-3, -4, 8);
    this.scene.add(hemi, sun);
    const el = this.renderer.domElement;
    el.addEventListener('pointerdown', (e) => { this.drag = { x: e.clientX, y: e.clientY }; el.setPointerCapture(e.pointerId); });
    el.addEventListener('pointermove', (e) => {
      if (!this.drag) return;
      this.az -= (e.clientX - this.drag.x) * 0.008;
      this.el = Math.min(1.45, Math.max(0.05, this.el + (e.clientY - this.drag.y) * 0.006));
      this.drag = { x: e.clientX, y: e.clientY };
      this.dirty = true;
    });
    el.addEventListener('pointerup', () => { this.drag = null; });
    el.addEventListener('wheel', (e) => { e.preventDefault(); this.zoom = Math.min(8, Math.max(0.1, this.zoom * (1 + Math.sign(e.deltaY) * 0.1))); this.refreshForces(); }, { passive: false });
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    const loop = () => { if (this.dirty) this.render(); requestAnimationFrame(loop); };
    requestAnimationFrame(loop);
    this.buildForces();
  }

  resize() {
    const w = Math.max(10, this.host.clientWidth), h = Math.max(10, this.host.clientHeight);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  mat(v: string, opts: Partial<THREE.MeshStandardMaterialParameters> = {}) {
    const k = v + JSON.stringify(opts);
    let m = this.mats.get(k);
    if (!m) { m = new THREE.MeshStandardMaterial({ color: css(v), roughness: 0.75, metalness: 0.05, ...opts }); (m as any).userData.v = v; this.mats.set(k, m); }
    return m;
  }

  /** Re-read the theme colours (light / dark). */
  /** One arrow: a unit shaft and head along +Y, placed and scaled by ``aim``. */
  private arrow(mat: THREE.Material): THREE.Group {
    const g = new THREE.Group();
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 14).translate(0, 0.5, 0), mat);
    const head = new THREE.Mesh(new THREE.ConeGeometry(1, 1, 18).translate(0, 0.5, 0), mat);
    g.add(shaft, head);
    g.visible = false;
    return g;
  }

  private aim(g: THREE.Group, from: THREE.Vector3, dir: THREE.Vector3, len: number, radius: number) {
    g.visible = len > 0.012;
    if (!g.visible) return;
    const headLen = Math.min(4.5 * radius, 0.4 * len);
    g.position.copy(from);
    g.quaternion.setFromUnitVectors(Y, dir);
    g.children[0].scale.set(radius, Math.max(len - headLen, 1e-4), radius);
    g.children[1].position.set(0, len - headLen, 0);
    g.children[1].scale.set(2.3 * radius, headLen, 2.3 * radius);
  }

  private buildForces() {
    // drawn over the car (no depth test): a force that hides behind a wheel cannot be read
    const over = { depthTest: false, depthWrite: false, transparent: true };
    const circle = new THREE.RingGeometry(0.95, 1, 96);            // a band, so the ellipse reads at any zoom
    const load = new THREE.MeshBasicMaterial({ color: css('--text-2'), ...over });
    (load as any).userData = { v: '--text-2' };
    const ringMat = new THREE.MeshBasicMaterial({ color: css('--text-3'), side: THREE.DoubleSide, opacity: 0.9, ...over });
    (ringMat as any).userData = { v: '--text-3' };
    this.forceColours();
    for (let k = 0; k < 4; k++) {
      const fhMat = new THREE.MeshBasicMaterial({ color: css('--ok'), ...over });
      const vis = { fz: this.arrow(load), fh: this.arrow(fhMat), ring: new THREE.Mesh(circle, ringMat), fhMat };
      vis.ring.visible = false;
      vis.ring.renderOrder = 20;
      vis.fz.children.forEach((c) => { c.renderOrder = 21; });
      vis.fh.children.forEach((c) => { c.renderOrder = 22; });
      this.forceG.add(vis.fz, vis.fh, vis.ring);
      this.forceVis.push(vis);
      this.wheelForces.push({ Fz: 0, Fh: 0, used: null });
    }
    this.world.add(this.forceG);
  }

  /** Show or hide the wheel force arrows; ``scale`` multiplies their size (1 = 0.4 m per kN). */
  setForces(on: boolean, scale = this.forceScale) { this.forcesOn = on; this.forceScale = scale; this.refreshForces(); }

  /** Place the arrows again for the frame on screen: their size follows the zoom and the camera. */
  private refreshForces() {
    if (this.replay && this.lastFrame) this.showForces(this.replay, this.lastFrame[0], this.lastFrame[1], this.lastFrame[2]);
    this.dirty = true;
  }

  private forceColours() { const T = this.tmp; T.ok.copy(css('--ok')); T.warn.copy(css('--warning')); T.bad.copy(css('--error')); }

  private tmp = { w: new THREE.Vector3(), a: new THREE.Vector3(), ex: new THREE.Vector3(), ey: new THREE.Vector3(), o: new THREE.Vector3(), d: new THREE.Vector3(),
    up: new THREE.Vector3(0, 0, 1), bl: new THREE.Vector3(), qw: new THREE.Quaternion(), ok: new THREE.Color(), warn: new THREE.Color(), bad: new THREE.Color() };

  /** Place the arrows of frame ``i``..``j`` (blend ``u``): called by ``show`` once the wheels are placed. */
  private showForces(r: Replay, i: number, j: number, u: number) {
    const f = r.forces;
    this.forceG.visible = this.forcesOn && !!f;
    if (!f || !this.forcesOn) return;
    const T = this.tmp;
    const k = this.metresPerKN() / 1000;                           // m per N
    if (k !== this.lastK) { this.lastK = k; queueMicrotask(() => this.onScale?.()); }
    // the grip ellipses belong to a close view: from the whole track four of them are a blot around the car;
    // a car on the 4-post rig makes no tyre force to compare with its grip
    const rings = this.mode !== 'track' && !r.posts_mm?.length;
    const fat = Math.max(1, this.camDistance() / 11);             // and as thick as they are long
    const lerp = (a: number, b: number) => a + (b - a) * u;
    T.bl.set(0, 1, 0).applyQuaternion(this.pose.q);
    this.car.updateMatrixWorld(true);
    const half = 0.5 * (r.geometry.tyre_width_m ?? 0.2);
    this.forceVis.forEach((vis, n) => {
      const cv = this.corners[n];
      cv.wheel.getWorldPosition(T.w);
      // the wheel's left and forward directions on the ground, from its spin axis
      T.a.set(0, 1, 0).applyQuaternion(cv.wheel.getWorldQuaternion(T.qw));
      T.a.z = 0;
      if (T.a.lengthSq() < 1e-9) T.a.copy(T.bl);
      T.a.normalize();
      if (T.a.dot(T.bl) < 0) T.a.negate();
      T.ey.copy(T.a);
      T.ex.set(T.ey.y, -T.ey.x, 0);
      const Fx = lerp(f.Fx[i][n], f.Fx[j][n]), Fy = lerp(f.Fy[i][n], f.Fy[j][n]), Fz = Math.max(lerp(f.Fz[i][n], f.Fz[j][n]), 0);
      const out = n % 2 === 0 ? 1 : -1;                              // FL and RL stand to the left of their tyre
      T.o.set(T.w.x, T.w.y, 0.004).addScaledVector(T.ey, out * (half + 0.07));
      this.aim(vis.fz, T.o, T.up, Fz * k, 0.026 * fat);
      const Fh = Math.hypot(Fx, Fy);
      T.d.copy(T.ex).multiplyScalar(Fx).addScaledVector(T.ey, Fy);
      if (Fh > 1e-6) T.d.multiplyScalar(1 / Fh);
      T.o.set(T.w.x, T.w.y, 0.03);
      this.aim(vis.fh, T.o, T.d, Fh * k, 0.032 * fat);
      let used: number | null = null;
      if (f.cap_x && f.cap_y) {
        const cx = lerp(f.cap_x[i][n], f.cap_x[j][n]), cy = lerp(f.cap_y[i][n], f.cap_y[j][n]);
        const has = cx > 1 && cy > 1;
        vis.ring.visible = has && rings;
        if (has) used = Math.hypot(Fx / cx, Fy / cy);
        if (vis.ring.visible) {
          vis.ring.position.set(T.w.x, T.w.y, 0.02);
          vis.ring.rotation.z = Math.atan2(T.ex.y, T.ex.x);
          vis.ring.scale.set(cx * k, cy * k, 1);
        }
      } else vis.ring.visible = false;
      // green while there is grip in hand, amber from three quarters of it, red at the limit
      const c = vis.fhMat.color;
      if (used === null) c.copy(T.ok);
      else if (used < 0.75) c.copy(T.ok).lerp(T.warn, Math.max(0, (used - 0.5) / 0.25));
      else c.copy(T.warn).lerp(T.bad, Math.min(1, (used - 0.75) / 0.25));
      this.wheelForces[n] = { Fz, Fh, used };
    });
  }

  retheme() {
    this.mats.forEach((m) => m.color.copy(css((m as any).userData.v)));
    this.world.traverse((o: any) => { if (o.material?.userData?.v) o.material.color.copy(css(o.material.userData.v)); });
    this.forceColours();
    this.refreshForces();
  }

  setTrack(t: TrackGeo | null) {
    this.trackG.clear();
    if (!t) { this.dirty = true; return; }
    const lineMat = (v: string, dashed = false) => {
      const m = dashed ? new THREE.LineDashedMaterial({ color: css(v), dashSize: 0.6, gapSize: 0.6 }) : new THREE.LineBasicMaterial({ color: css(v) });
      (m as any).userData.v = v;
      return m;
    };
    const poly = (pts: number[][], v: string, dashed = false) => {
      const g = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], p[1], 0.003)));
      const l = new THREE.Line(g, lineMat(v, dashed));
      if (dashed) l.computeLineDistances();
      this.trackG.add(l);
    };
    this.setSurface(t.surface ?? null);
    // surface strip between the edges (below a road surface, which carries the bumps, kerbs and roughness)
    const n = Math.min(t.left.length, t.right.length);
    const pos: number[] = [];
    for (let i = 0; i + 1 < n; i++) {
      const a = t.left[i], b = t.right[i], c = t.left[i + 1], d = t.right[i + 1];
      pos.push(a[0], a[1], 0, b[0], b[1], 0, c[0], c[1], 0, b[0], b[1], 0, d[0], d[1], 0, c[0], c[1], 0);
    }
    const sg = new THREE.BufferGeometry();
    if (t.surface) for (let k = 2; k < pos.length; k += 3) pos[k] = -0.004;
    sg.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    sg.computeVertexNormals();
    const sm = new THREE.MeshStandardMaterial({ color: css('--chassis-fill'), roughness: 1, side: THREE.DoubleSide });
    (sm as any).userData.v = '--chassis-fill';
    this.trackG.add(new THREE.Mesh(sg, sm));
    poly(t.left, '--ground-line');
    poly(t.right, '--ground-line');
    // the centreline, dashed (an optimised track's x, y are its racing line, drawn by setLine)
    poly(t.centreline ?? t.x.map((x, i) => [x, t.y[i]]), '--ground-hatch', true);
    // ground grid
    let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    t.x.forEach((x, i) => { xmin = Math.min(xmin, x); xmax = Math.max(xmax, x); ymin = Math.min(ymin, t.y[i]); ymax = Math.max(ymax, t.y[i]); });
    const size = Math.max(xmax - xmin, ymax - ymin) + 40;
    this.bounds = { cx: (xmin + xmax) / 2, cy: (ymin + ymax) / 2, size: Math.max(xmax - xmin, ymax - ymin, 10) };
    // ground: a 1 m grid with a 5 m major grid, so motion and turning read in every camera. A circuit of
    // kilometres gets a coarser one (5 and 25 m, then 10 and 50 m): a 1 m grid over it is a million lines that
    // hide the track
    const minor = gridCell(size);
    const major = 5 * minor;
    const nM = Math.ceil(size / major);
    for (const [cell, v] of [[minor, '--border-subtle'], [major, '--ground-hatch']] as [number, string][]) {
      const div = Math.ceil((nM * major) / cell);
      const grid = new THREE.GridHelper(div * cell, div, css(v), css(v));
      grid.rotation.x = Math.PI / 2;
      grid.position.set(Math.round((xmin + xmax) / (2 * major)) * major, Math.round((ymin + ymax) / (2 * major)) * major, cell === minor ? -0.003 : -0.002);
      const gm = grid.material as THREE.LineBasicMaterial;
      gm.userData = { v };
      if (cell === major) { gm.transparent = true; gm.opacity = 0.45; }
      this.trackG.add(grid);
    }
    // cones
    this.conePos = conePositions(t);
    if (this.conePos.length) {
      const cg = new THREE.ConeGeometry(0.114, 0.325, 12);
      cg.translate(0, 0.1625, 0);
      cg.rotateX(Math.PI / 2);
      const cm = new THREE.MeshStandardMaterial({ color: css('--cone'), roughness: 0.6 });
      (cm as any).userData.v = '--cone';
      const im = new THREE.InstancedMesh(cg, cm, this.conePos.length);
      const M = new THREE.Matrix4();
      this.conePos.forEach((p, i) => { M.makeTranslation(p[0], p[1], 0); im.setMatrixAt(i, M); });
      im.instanceMatrix.needsUpdate = true;
      im.name = 'cones';
      this.trackG.add(im);
    }
    // start / timing lines
    const tm = t.timing ?? {};
    const gates: number[] = tm.kind === 'skidpad' ? [tm.entry_m] : (tm.gates_m ?? []);
    for (const g of gates) {
      const i = this.nearestS(t, g);
      if (i < 0) continue;
      poly([t.left[i], t.right[i]], '--accent');
    }
    this.dirty = true;
  }

  lineG = new THREE.Group();
  /** Points of the drawn racing line (0 when none). */
  lineN = 0;

  /** The optimised driving line on the track: a 0.32 m ribbon in the accent colour (null: none). */
  setLine(pts: number[][] | null) {
    this.lineG.clear();
    if (!this.lineG.parent) this.world.add(this.lineG);
    this.lineN = 0;
    if (pts && pts.length >= 2) {
      const pos: number[] = [];
      const w = 0.16;
      const side = (i: number) => {
        const a = pts[Math.max(i - 1, 0)], b = pts[Math.min(i + 1, pts.length - 1)];
        const dx = b[0] - a[0], dy = b[1] - a[1], l = Math.hypot(dx, dy) || 1;
        return [-dy / l * w, dx / l * w];
      };
      for (let i = 0; i + 1 < pts.length; i++) {
        const [nx, ny] = side(i), [mx, my] = side(i + 1), p = pts[i], q = pts[i + 1];
        pos.push(p[0] + nx, p[1] + ny, 0.006, p[0] - nx, p[1] - ny, 0.006, q[0] + mx, q[1] + my, 0.006,
          p[0] - nx, p[1] - ny, 0.006, q[0] - mx, q[1] - my, 0.006, q[0] + mx, q[1] + my, 0.006);
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      const m = new THREE.MeshBasicMaterial({ color: css('--accent'), side: THREE.DoubleSide });
      (m as any).userData.v = '--accent';
      const mesh = new THREE.Mesh(g, m);
      mesh.name = 'racing-line';
      this.lineG.add(mesh);
      this.lineN = pts.length;
    }
    this.dirty = true;
  }

  /** The road surface (bumps, kerbs, camber, roughness) as a mesh at true scale, shaded from the track colour (low)
   *  to the darker ground-line colour (high), so a 30 mm bump reads in the follow and chase cameras. */
  setSurface(surf: RoadSurface | null) {
    this.roadG.children.forEach((c: any) => { c.geometry?.dispose(); c.material?.dispose(); });
    this.roadG.clear();
    if (!surf || !surf.x?.length) { this.dirty = true; return; }
    const ns = surf.x.length, nl = surf.x[0].length;
    const pos = new Float32Array(ns * nl * 3), col = new Float32Array(ns * nl * 3);
    let zmin = Infinity, zmax = -Infinity;
    for (const row of surf.z_mm) for (const z of row) { zmin = Math.min(zmin, z); zmax = Math.max(zmax, z); }
    const span = Math.max(zmax - zmin, 1);
    const lo = css('--chassis-fill'), hi = css('--ground-line');
    const c = new THREE.Color();
    for (let i = 0; i < ns; i++) for (let j = 0; j < nl; j++) {
      const k = (i * nl + j) * 3;
      const z = surf.z_mm[i][j];
      pos[k] = surf.x[i][j]; pos[k + 1] = surf.y[i][j]; pos[k + 2] = z / 1000 + 0.001;
      c.copy(lo).lerp(hi, Math.min(Math.max((z - zmin) / span, 0), 1) * 0.85);
      col[k] = c.r; col[k + 1] = c.g; col[k + 2] = c.b;
    }
    const idx: number[] = [];
    for (let i = 0; i + 1 < ns; i++) for (let j = 0; j + 1 < nl; j++) {
      const a = i * nl + j, b = a + 1, d = a + nl, e = d + 1;
      idx.push(a, d, b, b, d, e);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    g.setIndex(idx);
    g.computeVertexNormals();
    const m = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, side: THREE.DoubleSide });
    const mesh = new THREE.Mesh(g, m);
    mesh.name = 'road-surface';
    this.roadG.add(mesh);
    this.dirty = true;
  }

  private nearestS(t: TrackGeo, s: number): number {
    let acc = 0;
    for (let i = 1; i < t.x.length; i++) {
      acc += Math.hypot(t.x[i] - t.x[i - 1], t.y[i] - t.y[i - 1]);
      if (acc >= s) return i;
    }
    return -1;
  }

  setReplay(r: Replay | null) {
    this.replay = r;
    this.body.clear();
    this.car.children.filter((c) => c !== this.body).forEach((c) => this.car.remove(c));
    this.corners = [];
    this.trail.forEach((l) => { this.world.remove(l); l.geometry.dispose(); (l.material as THREE.Material).dispose(); });
    this.trail = [];
    if (this.marker) { this.world.remove(this.marker); this.marker.geometry.dispose(); (this.marker.material as THREE.Material).dispose(); this.marker = null; }
    this.camYaw = null; this.lastT = null; this.lastFrame = null;
    this.postsG.children.forEach((c: any) => { c.geometry?.dispose(); });
    this.postsG.clear();
    this.posts = [];
    this.postXY = null;
    if (r?.surface) this.setSurface(r.surface);
    if (!r || !r.geometry?.x_axle_m) { this.dirty = true; return; }
    if (r.posts_mm?.length) {
      // the 4-post rig: a post under each wheel, its top at the post height
      const pg = new THREE.BoxGeometry(0.5, 0.38, 0.4);
      for (let k = 0; k < 4; k++) {
        const m = new THREE.Mesh(pg, this.mat('--rocker-fill'));
        const ed = new THREE.LineSegments(new THREE.EdgesGeometry(pg), new THREE.LineBasicMaterial({ color: css('--chassis-edge') }));
        m.add(ed);
        m.name = `post-${CORNERS[k]}`;
        this.postsG.add(m);
        this.posts.push(m);
      }
    }
    const g = r.geometry;
    // the car's path: a 0.35 m ribbon in three segments that fade with age (last 1.5 s, 1.5 to 5 s, older)
    const nX = r.X.length;
    const tp = new Float32Array(nX * 2 * 3);
    for (let i = 0; i < nX; i++) {
      const a = r.X[Math.max(i - 1, 0)], b = r.X[Math.min(i + 1, nX - 1)];
      let dx = b[0] - a[0], dy = b[1] - a[1];
      const L = Math.hypot(dx, dy) || 1;
      dx /= L; dy /= L;
      const x = r.X[i];
      tp.set([x[0] - dy * 0.175, x[1] + dx * 0.175, 0.02, x[0] + dy * 0.175, x[1] - dx * 0.175, 0.02], 6 * i);
    }
    const idx: number[] = [];
    for (let i = 0; i + 1 < nX; i++) idx.push(2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2);
    for (const op of [0.9, 0.5, 0.2]) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(tp, 3));
      geo.setIndex(idx);
      geo.setDrawRange(0, 0);
      const m = new THREE.MeshBasicMaterial({ color: css('--accent'), transparent: true, opacity: op, side: THREE.DoubleSide, depthWrite: false });
      (m as any).userData.v = '--accent';
      const l = new THREE.Mesh(geo, m);
      l.frustumCulled = false;
      this.trail.push(l);
      this.world.add(l);
    }
    // a ring under the car so it reads at track scale
    const mk = new THREE.Mesh(new THREE.RingGeometry(1.0, 1.25, 40), new THREE.MeshBasicMaterial({ color: css('--accent'), transparent: true, opacity: 0.8, side: THREE.DoubleSide }));
    (mk.material as any).userData.v = '--accent';
    this.marker = mk;
    if (!r.posts_mm?.length) this.world.add(mk);           // no ring on the 4-post rig: the posts carry the car
    const xf = g.x_axle_m[0], xr = g.x_axle_m[1];
    // body: a tapered tub between the axles (drawn in the body frame, relative to the CG)
    const cg = g.r_cg_m;
    const tub = new THREE.Mesh(new THREE.BoxGeometry(xf - xr + 0.55, 0.42, 0.26), this.mat('--chassis-fill', { transparent: true, opacity: 0.92 }));
    tub.position.set((xf + xr) / 2 + 0.1 - cg[0], 0 - cg[1], 0.27 - cg[2]);
    const nose = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.3, 0.16), this.mat('--chassis-fill'));
    nose.position.set(xf + 0.55 - cg[0], -cg[1], 0.2 - cg[2]);
    const hoop = new THREE.Mesh(new THREE.TorusGeometry(0.22, 0.018, 8, 20, Math.PI), this.mat('--chassis-edge'));
    hoop.rotation.x = Math.PI / 2; hoop.rotation.y = Math.PI / 2;
    hoop.position.set(xr + 0.55 - cg[0], -cg[1], 0.42 - cg[2]);
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(tub.geometry), new THREE.LineBasicMaterial({ color: css('--chassis-edge') }));
    edges.position.copy(tub.position);
    this.body.add(tub, nose, hoop, edges);
    for (const c of CORNERS) {
      const ax = c[0] === 'F' ? 'front' : 'rear';
      const tab = r.tables[ax];
      if (!tab) continue;
      const idx = (k: string) => tab.names.indexOf(k);
      const links = r.links.filter((l) => idx(l.a) >= 0 && idx(l.b) >= 0).map((l) => {
        const m = new THREE.Mesh(this.cyl, this.mat(FAMILY_VAR[l.family] ?? '--upright'));
        (m as any).userData.r = RADIUS[l.family] ?? 0.008;
        this.car.add(m);
        return { mesh: m, a: idx(l.a), b: idx(l.b), na: l.a, nb: l.b };   // names: force colouring (sim/linkforce.ts)
      });
      const wheel = new THREE.Group();
      const spin = new THREE.Group();
      const R = g.tyre_R0_m ?? 0.24, W = g.tyre_width_m ?? 0.2;
      const tyre = new THREE.Mesh(new THREE.CylinderGeometry(R, R, W, 32, 1, true), this.mat('--tyre', { side: THREE.DoubleSide }));
      const rim = new THREE.Mesh(new THREE.CylinderGeometry(R * 0.66, R * 0.66, W * 0.9, 24), this.mat('--rim'));
      const mark = new THREE.Mesh(new THREE.BoxGeometry(R * 1.2, W * 0.96, 0.03), this.mat('--upright'));
      mark.position.x = 0;
      spin.add(tyre, rim, mark);
      wheel.add(spin);
      this.car.add(wheel);
      this.corners.push({ links, wheel, spin });
    }
    this.dirty = true;
  }

  /** Points of a corner at bump s (mm) and template rack r (mm): bilinear in the table (m, body frame). */
  cornerPoints(ax: 'front' | 'rear', s: number, r: number, mirror: boolean): THREE.Vector3[] {
    const tab = this.replay!.tables[ax];
    const ss = tab.s_mm, rr = tab.rack_mm;
    const fi = (grid: number[], v: number) => {
      if (grid.length < 2) return [0, 0, 0] as const;
      const t = Math.min(Math.max((v - grid[0]) / (grid[1] - grid[0]), 0), grid.length - 1.000001);
      const i = Math.floor(t);
      return [i, Math.min(i + 1, grid.length - 1), t - i] as const;
    };
    const [i0, i1, ti] = fi(ss, s);
    const [j0, j1, tj] = rr.length > 1 ? fi(rr, r) : [0, 0, 0] as const;
    const P = tab.points_mm;
    const out: THREE.Vector3[] = [];
    for (let k = 0; k < tab.names.length; k++) {
      const v = [0, 1, 2].map((d) => (1 - tj) * ((1 - ti) * P[j0][i0][k][d] + ti * P[j0][i1][k][d]) + tj * ((1 - ti) * P[j1][i0][k][d] + ti * P[j1][i1][k][d]));
      out.push(new THREE.Vector3(v[0] / 1000, (mirror ? -v[1] : v[1]) / 1000, v[2] / 1000));
    }
    return out;
  }

  /** Show the frame at time t (s), interpolating between replay frames. */
  show(t: number) {
    const r = this.replay;
    if (!r || !r.t.length || !this.corners.length) return;
    let i = 0;
    const T = r.t;
    let lo = 0, hi = T.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (T[m] <= t) lo = m; else hi = m; }
    i = lo;
    const j = Math.min(i + 1, T.length - 1);
    const u = j > i ? Math.min(Math.max((t - T[i]) / (T[j] - T[i]), 0), 1) : 0;
    const lerp = (a: number, b: number) => a + (b - a) * u;
    const X = new THREE.Vector3(...[0, 1, 2].map((k) => lerp(r.X[i][k], r.X[j][k])) as [number, number, number]);
    const qa = new THREE.Quaternion(r.q[i][1], r.q[i][2], r.q[i][3], r.q[i][0]);
    const qb = new THREE.Quaternion(r.q[j][1], r.q[j][2], r.q[j][3], r.q[j][0]);
    const q = qa.clone().slerp(qb, u);
    this.pose.X.copy(X); this.pose.q.copy(q);
    const e = new THREE.Euler().setFromQuaternion(q, 'ZYX');
    this.pose.yaw = e.z;
    const cg = new THREE.Vector3(...(r.geometry.r_cg_m as [number, number, number]));
    // the car group sits at the CG with the body attitude; corner points are body-frame relative to the engine origin
    this.car.position.copy(X);
    this.car.quaternion.copy(q);
    if (this.marker) this.marker.position.set(X.x, X.y, 0.015);
    if (this.trail.length === 3) {
      const back = (dt: number) => { let lo = 0, hi = i; const tt = t - dt; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (T[m] <= tt) lo = m; else hi = m; } return T[lo] <= tt ? lo : 0; };
      const a = back(1.5), b = back(5.0);
      this.trail[0].geometry.setDrawRange(6 * a, 6 * (i - a));
      this.trail[1].geometry.setDrawRange(6 * b, 6 * (a - b));
      this.trail[2].geometry.setDrawRange(0, 6 * b);
    }
    // chase camera yaw: a first-order lag on the body yaw (snaps on a jump in time)
    const dts = this.lastT === null ? 1e9 : Math.abs(t - this.lastT);
    this.lastT = t;
    if (this.camYaw === null || dts > 0.5) this.camYaw = this.pose.yaw;
    else {
      let d = this.pose.yaw - this.camYaw;
      d = Math.atan2(Math.sin(d), Math.cos(d));
      this.camYaw += d * (1 - Math.exp(-dts / 0.6));
    }
    const rack = lerp(r.rack_mm[i], r.rack_mm[j]);
    CORNERS.forEach((c, k) => {
      const ax = c[0] === 'F' ? 'front' : 'rear';
      const right = c[1] === 'R';
      const s = lerp(r.s_mm[i][k], r.s_mm[j][k]);
      const pts = this.cornerPoints(ax, s, ax === 'front' ? (right ? -rack : rack) : 0, right).map((p) => p.sub(cg));
      const vis = this.corners[k];
      for (const l of vis.links) {
        const a = pts[l.a], b = pts[l.b];
        const d = b.clone().sub(a);
        const len = d.length();
        l.mesh.position.copy(a).addScaledVector(d, 0.5);
        l.mesh.quaternion.setFromUnitVectors(Y, d.clone().normalize());
        const rad = (l.mesh as any).userData.r;
        l.mesh.scale.set(rad, Math.max(len, 1e-4), rad);
      }
      const names = r.tables[ax].names;
      const wc = pts[names.indexOf('WC')], sp = pts[names.indexOf('SP')];
      if (wc && sp) {
        const axis = wc.clone().sub(sp).normalize();
        vis.wheel.position.copy(wc);
        vis.wheel.quaternion.setFromUnitVectors(Y, axis);
        const ang = lerp(r.spin[i][k], r.spin[j][k]);
        vis.spin.rotation.y = right ? -ang : ang;
      }
    });
    if (this.posts.length === 4 && r.posts_mm) {
      if (!this.postXY) {
        // the posts stand where the wheels stand (the car does not travel on the rig)
        this.car.updateMatrixWorld(true);
        this.postXY = this.corners.map((v) => { const w = v.wheel.getWorldPosition(new THREE.Vector3()); return [w.x, w.y]; });
      }
      this.posts.forEach((m, k) => {
        const z = lerp(r.posts_mm![i][k], r.posts_mm![j][k]) / 1000;
        m.position.set(this.postXY![k][0], this.postXY![k][1], z - 0.2);
      });
    }
    if (this.marker) this.marker.visible = this.mode === 'track';  // the ring that finds the car on the whole track
    this.lastFrame = [i, j, u];
    this.showForces(r, i, j, u);
    this.dirty = true;
  }

  /** Camera: 'track' frames the whole track from a three-quarter view (orbit with the mouse), 'follow' keeps the
   *  car centred with a fixed (north-up) heading, 'chase' sits behind the car and turns with it after a lag,
   *  'top' looks straight down with the car's nose up the screen. */
  setMode(m: CameraMode) {
    if (m === this.mode) return;
    this.mode = m;
    this.zoom = 1;
    if (m === 'track') { this.az = -1.95; this.el = 0.95; }
    if (m === 'follow') { this.az = -Math.PI / 2; this.el = 1.05; }
    if (m === 'chase') { this.el = 0.55; this.camYaw = null; }
    if (m === 'top') this.camYaw = null;
    this.dirty = true;
  }

  /** Distance of the camera from what it looks at (m) in the current mode. */
  camDistance(): number {
    if (this.mode === 'chase') return 9 * this.zoom;
    if (this.mode === 'follow') return 14 * this.zoom;
    if (this.mode === 'top') return 7.5 * this.zoom;
    const vfov = (this.camera.fov * Math.PI) / 180;
    const hfov = 2 * Math.atan(Math.tan(vfov / 2) * this.camera.aspect);
    return ((this.bounds.size / 2 + 4) / Math.tan(Math.min(vfov, hfov) / 2)) * this.zoom;
  }

  /** Metres of arrow per kN as drawn now: the arrows grow with the camera's distance so they can be read from the
   *  whole-track view as well as from behind the car. */
  metresPerKN(): number { return ReplayView.M_PER_KN * this.forceScale * Math.max(1, this.camDistance() / 11); }

  render() {
    this.dirty = false;
    this.camera.up.set(0, 0, 1);
    const car = this.pose.X.clone();
    const orbit = (target: THREE.Vector3, d: number, az: number, el: number) => {
      this.camera.position.set(target.x + d * Math.cos(el) * Math.cos(az), target.y + d * Math.cos(el) * Math.sin(az), target.z + d * Math.sin(el));
      this.camera.lookAt(target);
    };
    if (this.mode === 'chase') {
      const yaw = this.camYaw ?? this.pose.yaw;
      const back = new THREE.Vector3(-Math.cos(yaw), -Math.sin(yaw), 0);
      const d = 9 * this.zoom;
      this.camera.position.copy(car).addScaledVector(back, d * Math.cos(this.el)).add(new THREE.Vector3(0, 0, d * Math.sin(this.el)));
      this.camera.lookAt(car.clone().addScaledVector(back, -2.5));
    } else if (this.mode === 'top') {
      // from above, nose up: the view the force arrows and grip ellipses are read in
      const yaw = this.pose.yaw;
      this.camera.up.set(Math.cos(yaw), Math.sin(yaw), 0);
      this.camera.position.set(car.x, car.y, this.camDistance());
      this.camera.lookAt(car.x, car.y, 0);
    } else if (this.mode === 'follow') {
      orbit(car, 14 * this.zoom, this.az, this.el);
    } else {
      const b = this.bounds;
      const vfov = (this.camera.fov * Math.PI) / 180;
      const hfov = 2 * Math.atan(Math.tan(vfov / 2) * this.camera.aspect);
      const half = b.size / 2 + 4;
      const d = (half / Math.tan(Math.min(vfov, hfov) / 2)) * this.zoom;
      orbit(new THREE.Vector3(b.cx, b.cy, 0), d, this.az, this.el);
    }
    this.renderer.render(this.scene, this.camera);
    this.renders++;
  }

  /** What is drawn on wheel k (0 FL … 3 RR): for tests. ``load`` and ``force`` are arrow lengths (m, 0 when hidden),
   *  ``dir`` the tyre force arrow's direction on the ground, ``ring`` the grip ellipse's semi-axes (m) or null. */
  forceArrows() {
    const len = (g: THREE.Group) => (g.visible && this.forceG.visible ? g.children[1].position.y + g.children[1].scale.y : 0);
    return this.forceVis.map((v) => {
      const d = new THREE.Vector3(0, 1, 0).applyQuaternion(v.fh.quaternion);
      return { load: len(v.fz), force: len(v.fh), dir: [d.x, d.y], colour: '#' + v.fhMat.color.getHexString(),
        ring: v.ring.visible && this.forceG.visible ? [v.ring.scale.x, v.ring.scale.y] : null };
    });
  }

  /** Screen position (px) of a ground point (m): for tests. */
  groundScreen(x: number, y: number): [number, number] {
    const v = new THREE.Vector3(x, y, 0).project(this.camera);
    const w = this.renderer.domElement.clientWidth, h = this.renderer.domElement.clientHeight;
    return [(v.x + 1) / 2 * w, (1 - v.y) / 2 * h];
  }

  /** Screen position (px, from the top left of the canvas) of the car's CG: for tests. */
  carScreen(): [number, number] {
    const v = this.pose.X.clone().project(this.camera);
    const w = this.renderer.domElement.clientWidth, h = this.renderer.domElement.clientHeight;
    return [(v.x + 1) / 2 * w, (1 - v.y) / 2 * h];
  }

  /** Road-wheel steer of the drawn wheel k (0 FL … 3 RR) relative to the body, deg, left turn + (the heading of its
   *  spin axis, as the engine's steer channel; the toe channel is toe-in +, so steer_FL = −toe_FL, steer_FR = toe_FR). */
  wheelSteerDeg(k: number): number {
    const vis = this.corners[k];
    if (!vis) return NaN;
    const a = Y.clone().applyQuaternion(vis.wheel.quaternion);
    const right = k % 2 === 1;
    // left wheel: axis points +y; a nose-left rotation turns it to −x
    const steer = right ? Math.atan2(a.x, -a.y) : Math.atan2(-a.x, a.y);
    return (steer * 180) / Math.PI;
  }

  dispose() { this.renderer.dispose(); this.renderer.domElement.remove(); }
}
