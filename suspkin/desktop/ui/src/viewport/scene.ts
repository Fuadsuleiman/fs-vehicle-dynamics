// three.js viewport: the full car drawn from engine points (ISO 8855 body frame, mm; z up). No kinematics here:
// every position comes from the server (exact solves or rows of its precomputed tables).
import * as THREE from 'three';
import type { AxleModel, Corner, Model, Points, Transforms, Vec3 } from '../store';
import { AXLE_OF, CORNERS, SIDE_OF } from '../store';
import { navAction, type NavAction, type NavPreset } from './nav';
import { buildWheel, placeWheel } from './wheel';
import { CadLayer } from './cad';
import { applySectionTheme, capOn, capped, sectionPlane, type SectionAxis } from './section';

const FAMILY_VAR: Record<string, string> = {
  lower: '--link-lower', upper: '--link-upper', tierod: '--link-tierod', rod: '--link-rod', rocker: '--link-rod',
  damper: '--link-rod', rocker_axis: '--link-rod', upright: '--upright', spindle: '--upright',
};
const RADIUS: Record<string, number> = { lower: 8, upper: 8, tierod: 7, rod: 8, rocker: 7, damper: 15, rocker_axis: 3,
  upright: 11, spindle: 9 };

const UP = new THREE.Vector3(0, 1, 0);
const Z = new THREE.Vector3(0, 0, 1);

function cssColor(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

type LinkVis = { mesh: THREE.Mesh; a: string; b: string; family: string };
type CornerVis = {
  group: THREE.Group; links: LinkVis[]; points: Map<string, THREE.Mesh>; upright: THREE.Mesh; tyre: THREE.Group;
  cp: THREE.Mesh; pts: Points; ghost: THREE.LineSegments; spinSign: number;
};

export type PickHit = { kind: 'wheel' | 'point' | 'link' | 'cad'; corner: Corner; key?: string; point: THREE.Vector3;
  part?: number; vertex?: THREE.Vector3; local?: THREE.Vector3 };

export type ViewName = 'front' | 'back' | 'left' | 'right' | 'top' | 'bottom' | 'iso';
const VIEWS: Record<ViewName, { dir: Vec3; up: Vec3 }> = {
  front: { dir: [1, 0, 0], up: [0, 0, 1] }, back: { dir: [-1, 0, 0], up: [0, 0, 1] },
  left: { dir: [0, 1, 0], up: [0, 0, 1] }, right: { dir: [0, -1, 0], up: [0, 0, 1] },
  top: { dir: [0, 0, 1], up: [1, 0, 0] }, bottom: { dir: [0, 0, -1], up: [1, 0, 0] },
  iso: { dir: [0.62, 0.58, 0.53], up: [0, 0, 1] },
};

export class Viewport {
  host: HTMLElement;
  renderer: THREE.WebGLRenderer;
  scene = new THREE.Scene();
  persp: THREE.PerspectiveCamera;
  orthoCam: THREE.OrthographicCamera;
  camera: THREE.PerspectiveCamera | THREE.OrthographicCamera;
  target = new THREE.Vector3();
  frustumH = 3000;
  car = new THREE.Group();
  ground = new THREE.Group();
  corners: Partial<Record<Corner, CornerVis>> = {};
  rc: Record<'front' | 'rear', THREE.Group> = { front: new THREE.Group(), rear: new THREE.Group() };
  model: Model | null = null;
  nav: NavPreset = 'creo';
  /** CAD parts around the linkage (body frame, inside the car group). */
  cad = new CadLayer();
  /** Overlays in the body frame (clearance dimensions) and in the world (measurements). */
  carOverlay = new THREE.Group();
  worldOverlay = new THREE.Group();
  section: { on: boolean; axis: SectionAxis; offset: number } = { on: false, axis: 'x', offset: 0 };
  onHover: ((h: PickHit | null, e: PointerEvent) => void) | null = null;
  private linkColour: ((corner: Corner, a: string, b: string) => THREE.Color | null) | null = null;
  private ownMats = new Map<THREE.Mesh, THREE.MeshStandardMaterial>();
  private dirty = true;
  private anim: { t0: number; dur: number; from: any; to: any } | null = null;
  private drag: { action: NavAction; x: number; y: number; pivot: THREE.Vector3 } | null = null;
  private mats = new Map<string, THREE.MeshStandardMaterial>();
  private ghostMats = new Set<THREE.LineBasicMaterial>();
  private hiMat: THREE.MeshStandardMaterial;
  private highlighted = new Set<THREE.Mesh>();
  private ray = new THREE.Raycaster();
  onPick: ((h: PickHit | null, e: PointerEvent) => boolean) | null = null;   // true = the caller takes the drag
  onFrame: (() => void) | null = null;
  /** Clicks also hit CAD parts (the measuring tool). */
  pickCad = false;
  onCamera: (() => void) | null = null;
  /** frameTimes: intervals between frames that were actually drawn while ``record`` (an idle animation frame,
   *  with nothing to draw, is not a frame); lastRenderMs: command submission only, not the GPU's work. */
  perf = { renders: 0, lastRenderMs: 0, frameTimes: [] as number[], record: false, lastT: 0 };
  private geomCyl = new THREE.CylinderGeometry(1, 1, 1, 14, 1, false);
  private geomBox = new THREE.BoxGeometry(16, 16, 16);
  private geomSph = new THREE.SphereGeometry(9.5, 18, 14);

  constructor(host: HTMLElement) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    host.prepend(this.renderer.domElement);
    this.renderer.domElement.tabIndex = 0;
    this.renderer.domElement.setAttribute('aria-label', '3D view of the car');
    this.persp = new THREE.PerspectiveCamera(30, 1, 5, 60000);
    this.orthoCam = new THREE.OrthographicCamera(-1, 1, 1, -1, -100000, 100000);
    for (const c of [this.persp, this.orthoCam]) c.up.set(0, 0, 1);
    this.camera = this.persp;
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a939c, 1.1));
    const dl = new THREE.DirectionalLight(0xffffff, 1.2);
    dl.position.set(2000, 1500, 3000);
    this.scene.add(dl);
    this.scene.add(this.ground, this.car);
    this.car.matrixAutoUpdate = false;
    this.car.add(this.rc.front, this.rc.rear, this.cad.group, this.carOverlay);
    this.scene.add(this.worldOverlay);
    this.renderer.localClippingEnabled = true;
    // one draw call per frame for all CAD parts needs WEBGL_multi_draw; without it, merged meshes per body
    this.cad.multiDraw = this.renderer.extensions.has('WEBGL_multi_draw');
    this.hiMat = new THREE.MeshStandardMaterial({ roughness: 0.5 });
    this.applyTheme();
    const ro = new ResizeObserver(() => this.resize());
    ro.observe(host);
    this.resize();
    this.bindPointer();
    const loop = (t: number) => {
      if (this.anim) this.stepAnim(t);
      // level of detail: the coarse CAD mesh while the view or the car moves, the full one 300 ms after
      const lod = this.drag || this.anim || performance.now() < this.movingUntil ? 1 : 0;
      if (lod !== this.cad.lod && this.cad.coarse) { this.cad.setLod(lod); this.dirty = true; }
      if (this.dirty) {
        this.cad.flush();
        if (this.perf.record && this.perf.lastT) this.perf.frameTimes.push(t - this.perf.lastT);
        this.perf.lastT = this.perf.record ? t : 0;
        const t0 = performance.now();
        this.renderer.render(this.scene, this.camera);
        this.perf.lastRenderMs = performance.now() - t0;
        this.perf.renders++;
        this.dirty = false;
        this.onFrame?.();
      }
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  request() { this.dirty = true; }

  /** Draw now (video export: the frame is complete before it is captured). */
  renderNow() {
    this.cad.flush();
    this.car.updateMatrixWorld(true);
    this.renderer.render(this.scene, this.camera);
    this.onFrame?.();
  }

  private movingUntil = 0;
  /** Something moves (camera or car): draw the coarse level of detail for a moment. */
  moving() { this.movingUntil = performance.now() + 300; }

  private resize() {
    const w = Math.max(1, this.host.clientWidth), h = Math.max(1, this.host.clientHeight);
    this.renderer.setSize(w, h);
    this.persp.aspect = w / h;
    this.persp.updateProjectionMatrix();
    this.updateOrtho();
    this.request();
  }

  private updateOrtho() {
    const w = Math.max(1, this.host.clientWidth), h = Math.max(1, this.host.clientHeight);
    const fh = this.frustumH, fw = fh * w / h;
    Object.assign(this.orthoCam, { left: -fw / 2, right: fw / 2, top: fh / 2, bottom: -fh / 2 });
    this.orthoCam.updateProjectionMatrix();
  }

  // ------------------------------------------------------------------ theme and materials
  private mat(varName: string, opts: THREE.MeshStandardMaterialParameters = {}) {
    const key = varName + JSON.stringify(opts);
    let m = this.mats.get(key);
    if (!m) {
      m = capped(new THREE.MeshStandardMaterial({ roughness: 0.55, metalness: 0.05, ...opts }));
      m.userData.var = varName;
      m.userData.side = m.side;
      if (this.section?.on) this.clipMat(m);
      m.color.copy(cssColor(varName));
      this.mats.set(key, m);
    }
    return m;
  }

  applyTheme() {
    for (const m of this.mats.values()) m.color.copy(cssColor(m.userData.var));
    for (const m of this.ghostMats) m.color.copy(cssColor(m.userData.var));
    this.hiMat.color.copy(cssColor('--accent'));
    this.hiMat.emissive.copy(cssColor('--accent')).multiplyScalar(0.35);
    this.cad.applyTheme();
    applySectionTheme();
    this.recolourLinks();
    this.buildGround();
    this.request();
  }

  private buildGround() {
    this.ground.clear();
    const plane = new THREE.Mesh(new THREE.PlaneGeometry(9000, 5000),
      new THREE.MeshBasicMaterial({ color: cssColor('--chassis-fill'), transparent: true, opacity: 0.55, depthWrite: false }));
    plane.position.set(-800, 0, -0.5);
    plane.renderOrder = -1;
    const grid = new THREE.GridHelper(5000, 50, cssColor('--ground-line'), cssColor('--ground-hatch'));
    grid.rotation.x = Math.PI / 2;
    grid.position.set(-800, 0, 0);
    (grid.material as THREE.Material).transparent = true;
    (grid.material as THREE.Material).opacity = 0.18;
    plane.userData.ground = true;
    this.ground.add(plane, grid);
  }

  // ------------------------------------------------------------------ model
  setModel(model: Model) {
    this.model = model;
    for (const c of Object.values(this.corners)) this.car.remove(c!.group);
    this.corners = {};
    for (const c of CORNERS) this.corners[c] = this.buildCorner(c, model.axles[AXLE_OF[c]]);
    this.buildRC();
    this.request();
  }

  private buildCorner(corner: Corner, ax: AxleModel): CornerVis {
    const group = new THREE.Group();
    group.name = corner;
    const links: LinkVis[] = [];
    for (const l of ax.links) {
      const fam = l.family;
      const mesh = new THREE.Mesh(this.geomCyl, this.mat(FAMILY_VAR[fam] ?? '--link-rod'));
      mesh.userData = { kind: 'link', corner, key: `${l.a}-${l.b}`, family: fam === 'rocker' || fam === 'damper' || fam === 'rocker_axis' ? 'rod' : fam };
      group.add(mesh);
      links.push({ mesh, a: l.a, b: l.b, family: fam });
    }
    const points = new Map<string, THREE.Mesh>();
    for (const [k, p] of Object.entries(ax.points)) {
      const fam = p.family;
      const mesh = new THREE.Mesh(p.kind === 'inboard' ? this.geomBox : this.geomSph,
        this.mat(fam === 'upright' ? '--upright' : FAMILY_VAR[fam] ?? '--link-rod', { roughness: 0.4 }));
      mesh.userData = { kind: 'point', corner, key: k, family: fam };
      if (k === 'CP') mesh.visible = false;
      group.add(mesh);
      points.set(k, mesh);
    }
    const upright = new THREE.Mesh(new THREE.BufferGeometry(), this.mat('--upright', { side: THREE.DoubleSide, transparent: true, opacity: 0.45 }));
    upright.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(9), 3));
    upright.userData = { kind: 'link', corner, key: 'upright', family: 'upright' };
    group.add(upright);
    // wheel: parametric tyre and rim from the engine's wheel description (tyre file, tyre block, rims preset or a
    // labelled default), placed on the engine's spin axis at every pose (wheel.ts)
    const tyre = buildWheel({ tyre: ax.wheel.tyre, rim: ax.wheel.rim }, (v, o) => this.mat(v, o)).group;
    tyre.traverse((o) => { Object.assign(o.userData, { kind: 'wheel', corner }); });
    group.add(tyre);
    const cp = new THREE.Mesh(new THREE.CircleGeometry(22, 32), this.mat('--tyre-edge', { transparent: true, opacity: 0.5 }));
    cp.userData = { kind: 'wheel', corner };
    group.add(cp);
    this.car.add(group);
    const pts: Points = {};
    const mirror = SIDE_OF[corner] === 'right';
    for (const [k, p] of Object.entries(ax.points)) pts[k] = [p.xyz[0] + ax.offset[0], (mirror ? -1 : 1) * p.xyz[1], p.xyz[2] + ax.offset[2]];
    // faint lines of the design pose, shown while the corner is away from it
    const seg: number[] = [];
    for (const l of ax.links) { const a = pts[l.a], b = pts[l.b]; if (a && b) seg.push(...a, ...b); }
    const ghostGeom = new THREE.BufferGeometry();
    ghostGeom.setAttribute('position', new THREE.Float32BufferAttribute(seg, 3));
    const gm = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.85, depthWrite: false, depthTest: false });
    gm.userData.var = '--accent';
    gm.color.copy(cssColor('--accent'));
    this.ghostMats.add(gm);
    const ghost = new THREE.LineSegments(ghostGeom, gm);
    ghost.visible = false;
    group.add(ghost);
    const vis: CornerVis = { group, links, points, upright, tyre, cp, pts: {}, ghost, spinSign: ax.wheel.spin_sign ?? -1 };
    this.applyPoints(vis, pts);
    return vis;
  }

  private buildRC() {
    for (const ax of ['front', 'rear'] as const) {
      const g = this.rc[ax];
      g.clear();
      const m = this.mat('--roll-centre');
      const ring = new THREE.Mesh(new THREE.TorusGeometry(16, 2.2, 8, 32), m);
      ring.rotation.y = Math.PI / 2;
      const bar1 = new THREE.Mesh(new THREE.BoxGeometry(2, 50, 3), m);
      const bar2 = new THREE.Mesh(new THREE.BoxGeometry(2, 3, 50), m);
      g.add(ring, bar1, bar2);
      g.visible = false;
    }
  }

  /** Roll-centre marker of an axle (body frame, mm); null hides it. */
  setRC(axle: 'front' | 'rear', x: number | null, y: number | null, z: number | null) {
    const g = this.rc[axle];
    g.visible = x !== null && y !== null && z !== null;
    if (g.visible) g.position.set(x!, y!, z!);
    this.request();
  }

  /** Points of a corner in the body frame (mm), right corners already mirrored. */
  setCornerPoints(corner: Corner, pts: Points) {
    const v = this.corners[corner];
    if (!v) return;
    if (this.cad.coarse) this.moving();
    this.applyPoints(v, pts);
    this.request();
  }

  private applyPoints(v: CornerVis, pts: Points) {
    v.pts = pts;
    const A = new THREE.Vector3(), B = new THREE.Vector3(), D = new THREE.Vector3();
    for (const l of v.links) {
      const a = pts[l.a], b = pts[l.b];
      if (!a || !b) { l.mesh.visible = false; continue; }
      l.mesh.visible = true;
      A.set(a[0], a[1], a[2]); B.set(b[0], b[1], b[2]);
      D.subVectors(B, A);
      const len = D.length();
      l.mesh.position.addVectors(A, B).multiplyScalar(0.5);
      l.mesh.quaternion.setFromUnitVectors(UP, D.normalize());
      const r = RADIUS[l.family] ?? 5;
      l.mesh.scale.set(r, Math.max(len, 0.001), r);
    }
    for (const [k, m] of v.points) {
      const p = pts[k];
      m.visible = !!p && k !== 'CP';
      if (p) m.position.set(p[0], p[1], p[2]);
    }
    const tri = ['LBJ', 'UBJ', 'TRO'].map((k) => pts[k]);
    const pos = v.upright.geometry.getAttribute('position') as THREE.BufferAttribute;
    if (tri.every(Boolean)) {
      tri.forEach((p, i) => pos.setXYZ(i, p![0], p![1], p![2]));
      pos.needsUpdate = true;
      v.upright.geometry.computeBoundingSphere();
      v.upright.visible = true;
    } else v.upright.visible = false;
    const wc = pts.WC, sp = pts.SP;
    if (wc && sp) {
      placeWheel(v.tyre, wc, sp, v.spinSign);
      v.tyre.visible = true;
    } else v.tyre.visible = false;
    const cp = pts.CP;
    v.cp.visible = !!cp;
    if (cp) v.cp.position.set(cp[0], cp[1], cp[2] + 0.6);
  }

  /** Body transforms of a corner (design -> pose, body frame, already mirrored for a right corner): the CAD parts
   *  of each body follow them. */
  setCornerTransforms(corner: Corner, tr: Transforms | null | undefined) {
    if (!tr) return;
    const M = new THREE.Matrix4();
    for (const [b, m] of Object.entries(tr)) {
      if (!m) continue;
      M.set(...(m as [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number]));
      this.cad.setBody(`${corner}:${b}`, M);
    }
    this.request();
  }

  /** Colour every link by a function (corner, end a, end b) -> colour, or back to the link families (null). */
  setLinkColours(fn: ((corner: Corner, a: string, b: string) => THREE.Color | null) | null) {
    this.linkColour = fn;
    this.recolourLinks();
    this.request();
  }

  private recolourLinks() {
    for (const [c, v] of Object.entries(this.corners)) for (const l of v!.links) {
      const col = this.linkColour?.(c as Corner, l.a, l.b) ?? null;
      const base = this.mat(FAMILY_VAR[l.family] ?? '--link-rod');
      let target: THREE.Material = base;
      if (col) {
        let m = this.ownMats.get(l.mesh);
        if (!m) { m = capped(base.clone()); m.userData = { ...base.userData }; this.ownMats.set(l.mesh, m); if (this.section.on) this.clipMat(m); }
        m.color.copy(col);
        target = m;
      }
      if (this.highlighted.has(l.mesh)) l.mesh.userData.baseMat = target; else l.mesh.material = target;
    }
  }

  private clipMat(m: THREE.Material) {
    const on = this.section.on;
    m.clippingPlanes = on ? [sectionPlane(this.section.axis, this.section.offset, this.car)] : null;
    if (on) m.side = THREE.DoubleSide; else m.side = m.userData.side ?? m.side;
    m.needsUpdate = true;
  }

  /** Section view: a clipping plane normal to x, y or z at ``offset`` (mm, body frame); cut solids are capped. */
  setSection(on: boolean, axis: SectionAxis = this.section.axis, offset = this.section.offset) {
    this.section = { on, axis, offset };
    capOn.value = on ? 1 : 0;
    const planes = on ? [sectionPlane(axis, offset, this.car)] : null;
    for (const m of [...this.mats.values(), ...this.ownMats.values(), this.hiMat]) this.clipMat(m);
    this.cad.setClipping(planes);
    this.request();
  }

  /** Body-frame bounding box of the car (links, wheels and CAD parts). */
  bodyBox(): THREE.Box3 {
    const inv = this.car.matrixWorld.clone().invert();
    return this.box().applyMatrix4(inv);
  }

  /** PNG of the view at ``scale`` x its CSS size (2 = a 2x snapshot). */
  async snapshot(scale = 2): Promise<Blob> {
    const pr = this.renderer.getPixelRatio();
    this.renderer.setPixelRatio(scale);
    this.renderer.setSize(Math.max(1, this.host.clientWidth), Math.max(1, this.host.clientHeight));
    this.renderer.render(this.scene, this.camera);
    const blob = await new Promise<Blob>((res, rej) => this.renderer.domElement.toBlob((b) => (b ? res(b) : rej(new Error('no PNG'))), 'image/png'));
    this.renderer.setPixelRatio(pr);
    this.resize();
    return blob;
  }

  /** The compared design (B) as dashed lines and small dots at its design pose, in the body frame; null removes it. */
  private compareG: THREE.Group | null = null;
  setCompare(groups: { pts: Points; links: { a: string; b: string }[] }[] | null) {
    if (this.compareG) {
      this.car.remove(this.compareG);
      this.compareG.traverse((o: any) => {
        o.geometry?.dispose?.();
        if (o.material) { this.ghostMats.delete(o.material); o.material.dispose(); }
      });
      this.compareG = null;
    }
    if (groups) {
      const g = new THREE.Group();
      g.name = 'compare';
      const lm = new THREE.LineDashedMaterial({ dashSize: 14, gapSize: 8, transparent: true, opacity: 0.9 });
      lm.userData.var = '--compare';
      lm.color.copy(cssColor('--compare'));
      this.ghostMats.add(lm as any);
      const pm = new THREE.PointsMaterial({ size: 4, sizeAttenuation: false, transparent: true, opacity: 0.8 });
      (pm as any).userData.var = '--compare';
      pm.color.copy(cssColor('--compare'));
      this.ghostMats.add(pm as any);
      for (const c of groups) {
        const seg: number[] = [], dots: number[] = [];
        for (const l of c.links) { const a = c.pts[l.a], b = c.pts[l.b]; if (a && b) seg.push(...a, ...b); }
        for (const [k, p] of Object.entries(c.pts)) if (p && k !== 'CP' && k !== 'SP') dots.push(...p);
        const lg = new THREE.BufferGeometry();
        lg.setAttribute('position', new THREE.Float32BufferAttribute(seg, 3));
        const ls = new THREE.LineSegments(lg, lm);
        ls.computeLineDistances();
        ls.renderOrder = 5;
        const pg = new THREE.BufferGeometry();
        pg.setAttribute('position', new THREE.Float32BufferAttribute(dots, 3));
        const pp = new THREE.Points(pg, pm);
        pp.renderOrder = 5;
        g.add(ls, pp);
      }
      this.compareG = g;
      this.car.add(g);
    }
    this.request();
  }

  /** Show the faint design-pose lines of a corner. */
  setGhost(corner: Corner, on: boolean) {
    const v = this.corners[corner];
    if (v && v.ghost.visible !== on) { v.ghost.visible = on; this.request(); }
  }

  /** Body -> world transform (row-major 4x4 from the server; the ground stays at z = 0); null = identity. */
  setTransform(m: (number | null)[] | null) {
    const M = new THREE.Matrix4();
    if (m && m.every((x) => x !== null)) M.set(...(m as number[]) as [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number]);
    this.car.matrix.copy(M);
    this.car.matrixWorldNeedsUpdate = true;
    this.request();
  }

  /** Highlight a set of meshes: corner and families ('lower', 'upper', 'tierod', 'rod', 'upright', 'wheel', 'all') or one point. */
  highlight(corner: Corner | null, families: string[], pointKey?: string) {
    for (const m of this.highlighted) { m.material = m.userData.baseMat; delete m.userData.baseMat; }
    this.highlighted.clear();
    if (!corner) { this.request(); return; }
    const v = this.corners[corner];
    if (!v) return;
    const add = (m: THREE.Mesh) => { m.userData.baseMat ??= m.material; m.material = this.hiMat; this.highlighted.add(m); };
    for (const l of v.links) if (families.includes('all') || families.includes(l.mesh.userData.family)) add(l.mesh);
    for (const [k, m] of v.points) if (k === pointKey || families.includes('all') || (families.includes(m.userData.family) && m.userData.family !== 'upright')) add(m);
    if (families.includes('upright') || families.includes('all')) add(v.upright);
    this.request();
  }

  wheelCentre(corner: Corner): THREE.Vector3 | null {
    const p = this.corners[corner]?.pts.WC;
    if (!p) return null;
    return new THREE.Vector3(p[0], p[1], p[2]).applyMatrix4(this.car.matrixWorld);
  }

  pointWorld(corner: Corner, key: string): THREE.Vector3 | null {
    const p = this.corners[corner]?.pts[key];
    return p ? new THREE.Vector3(p[0], p[1], p[2]).applyMatrix4(this.car.matrixWorld) : null;
  }

  /** World point -> CSS pixels in the host. */
  toScreen(p: THREE.Vector3): { x: number; y: number } {
    const v = p.clone().project(this.camera);
    return { x: (v.x + 1) / 2 * this.host.clientWidth, y: (1 - v.y) / 2 * this.host.clientHeight };
  }

  /** Screen pixels per mm of world +z at a point (for the vertical wheel drag): the projected direction. */
  screenZ(p: THREE.Vector3): { x: number; y: number } {
    const a = this.toScreen(p), b = this.toScreen(p.clone().addScaledVector(Z, 100));
    return { x: (b.x - a.x) / 100, y: (b.y - a.y) / 100 };
  }

  // ------------------------------------------------------------------ picking and navigation
  private ndc(e: { clientX: number; clientY: number }) {
    const r = this.renderer.domElement.getBoundingClientRect();
    return new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  }

  /** The hardpoint drawn nearest the cursor within ``px`` screen pixels (in front of the section plane). */
  pointNear(e: { clientX: number; clientY: number }, px = 10): PickHit | null {
    const r = this.renderer.domElement.getBoundingClientRect();
    const x = e.clientX - r.left, y = e.clientY - r.top;
    const pl = this.section.on ? sectionPlane(this.section.axis, this.section.offset, this.car) : null;
    let best: PickHit | null = null, bd = px;
    const w = new THREE.Vector3();
    for (const [c, v] of Object.entries(this.corners)) for (const [k, m] of v!.points) {
      if (!m.visible) continue;
      m.getWorldPosition(w);
      if (pl && pl.distanceToPoint(w) < 0) continue;
      const q = this.toScreen(w);
      const d = Math.hypot(q.x - x, q.y - y);
      if (d < bd) { bd = d; best = { kind: 'point', corner: c as Corner, key: k, point: w.clone() }; }
    }
    return best;
  }

  pick(e: { clientX: number; clientY: number }, withCad = false, throughWheels = false): PickHit | null {
    // measuring with CAD parts shown: a hardpoint under the cursor wins over the part drawn in front of it
    if (withCad) { const p = this.pointNear(e); if (p) return p; }
    this.ray.setFromCamera(this.ndc(e), this.camera);
    const objs: THREE.Object3D[] = [];
    for (const v of Object.values(this.corners)) objs.push(v!.group);
    if (withCad) objs.push(...this.cad.pickables());
    // the full CAD batch is picked even while the coarse level is drawn
    let hits = this.ray.intersectObjects(objs, true).filter((h) => (h.object.visible || h.object === this.cad.batch) && (h.object as any).userData?.kind);
    if (this.section.on) {
      const pl = sectionPlane(this.section.axis, this.section.offset, this.car);
      hits = hits.filter((h) => pl.distanceToPoint(h.point) >= 0);
    }
    // measuring and hover: see the links and points through the (transparent) tyre and rim
    if (throughWheels && hits.some((h) => h.object.userData.kind === 'point' || h.object.userData.kind === 'link')) {
      hits = hits.filter((h) => h.object.userData.kind !== 'wheel');
    }
    if (withCad && hits[0]?.object.userData.kind === 'cad') {
      const ci = this.cad.hitInfo(hits[0]);
      if (ci) return { kind: 'cad', corner: 'FL', point: ci.point, part: ci.part, vertex: ci.vertex, local: ci.local };
    }
    // the nearest hit wins (the tyre in front of the upright is grabbed for a drag); a point beats a link or tyre
    // surface at the same depth
    const near = hits[0];
    const best = near && (hits.find((h) => h.object.userData.kind === 'point' && h.distance < near.distance + 12) ?? near);
    if (!best) return null;
    const u = best.object.userData;
    return { kind: u.kind, corner: u.corner, key: u.key, point: best.point.clone() };
  }

  private pivotAt(e: { clientX: number; clientY: number }): THREE.Vector3 {
    this.ray.setFromCamera(this.ndc(e), this.camera);
    const objs: THREE.Object3D[] = [this.car];
    const hit = this.ray.intersectObjects(objs, true).find((h) => h.object.visible);
    if (hit) return hit.point.clone();
    const dir = new THREE.Vector3();
    this.camera.getWorldDirection(dir);
    const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(dir, this.target);
    const p = new THREE.Vector3();
    return this.ray.ray.intersectPlane(plane, p) ?? this.target.clone();
  }

  private bindPointer() {
    const el = this.renderer.domElement;
    el.addEventListener('contextmenu', (e) => e.preventDefault());
    el.addEventListener('mousedown', (e) => { if (e.button === 1) e.preventDefault(); });
    el.addEventListener('pointerdown', (e) => {
      el.focus();
      const act = navAction(this.nav, e.buttons, e.shiftKey, e.ctrlKey);
      if (act) {
        this.anim = null;
        this.drag = { action: act, x: e.clientX, y: e.clientY, pivot: this.pivotAt(e) };
        el.setPointerCapture(e.pointerId);
        e.preventDefault();
        return;
      }
      if (e.button === 0 && this.onPick) {
        if (this.onPick(this.pick(e, this.pickCad, this.pickCad), e)) el.setPointerCapture(e.pointerId);
      }
    });
    let hoverQueued = false;
    el.addEventListener('pointermove', (e) => {
      if (!this.drag && e.buttons === 0 && this.onHover && !hoverQueued) {
        hoverQueued = true;
        requestAnimationFrame(() => { hoverQueued = false; this.onHover?.(this.pick(e, false, true), e); });
      }
      if (!this.drag) return;
      const act = navAction(this.nav, e.buttons, e.shiftKey, e.ctrlKey);
      if (act && act !== this.drag.action) this.drag.action = act;
      const dx = e.clientX - this.drag.x, dy = e.clientY - this.drag.y;
      this.drag.x = e.clientX; this.drag.y = e.clientY;
      if (this.drag.action === 'rotate') this.rotate(dx, dy, this.drag.pivot);
      else if (this.drag.action === 'pan') this.pan(dx, dy, this.drag.pivot);
      else if (this.drag.action === 'zoom') this.zoomAt(Math.exp(-dy * 0.006), this.drag.pivot);
    });
    const end = (e: PointerEvent) => { if (this.drag) { this.drag = null; try { el.releasePointerCapture(e.pointerId); } catch { /* */ } } };
    el.addEventListener('pointerup', (e) => { if (this.drag && (e.buttons & 4) === 0) end(e); });
    el.addEventListener('pointercancel', end);
    el.addEventListener('wheel', (e) => {
      e.preventDefault();
      this.anim = null;
      this.zoomAt(Math.exp(-e.deltaY * 0.0015), this.pivotAt(e));
    }, { passive: false });
  }

  rotate(dx: number, dy: number, pivot: THREE.Vector3) {
    const k = 0.008;
    const qz = new THREE.Quaternion().setFromAxisAngle(Z, -dx * k);
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
    right.applyQuaternion(qz);
    const qr = new THREE.Quaternion().setFromAxisAngle(right, -dy * k);
    const q = qr.multiply(qz);
    for (const c of [this.persp, this.orthoCam]) {
      c.position.sub(pivot).applyQuaternion(q).add(pivot);
      c.quaternion.premultiply(q);
    }
    this.target.sub(pivot).applyQuaternion(q).add(pivot);
    this.changed();
  }

  private wpp(pivot: THREE.Vector3): number {
    if (this.camera === this.orthoCam) return this.frustumH / this.orthoCam.zoom / this.host.clientHeight;
    const dir = new THREE.Vector3();
    this.persp.getWorldDirection(dir);
    const d = Math.max(10, pivot.clone().sub(this.persp.position).dot(dir));
    return 2 * d * Math.tan(THREE.MathUtils.degToRad(this.persp.fov / 2)) / this.host.clientHeight;
  }

  pan(dx: number, dy: number, pivot: THREE.Vector3) {
    const s = this.wpp(pivot);
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion);
    const d = right.multiplyScalar(-dx * s).add(up.multiplyScalar(dy * s));
    for (const c of [this.persp, this.orthoCam]) c.position.add(d);
    this.target.add(d);
    this.changed();
  }

  zoomAt(f: number, p: THREE.Vector3) {
    if (this.camera === this.orthoCam) {
      const c = this.orthoCam;
      const before = p.clone().project(c);
      c.zoom = THREE.MathUtils.clamp(c.zoom * f, 0.02, 200);
      c.updateProjectionMatrix();
      const after = before.clone().unproject(c);
      const shift = p.clone().sub(after);
      c.position.add(shift);
      this.persp.position.add(shift);
      this.target.add(shift);
    } else {
      const c = this.persp;
      const np = p.clone().add(c.position.clone().sub(p).divideScalar(f));
      if (np.distanceTo(p) < 20 && f > 1) return;
      const d = np.clone().sub(c.position);
      c.position.copy(np);
      this.orthoCam.position.add(d);
      this.target.copy(p.clone().add(this.target.clone().sub(p).divideScalar(f)));
    }
    this.changed();
  }

  private changed() { this.moving(); this.request(); this.onCamera?.(); }

  setOrtho(on: boolean) {
    const dist = this.target.distanceTo(this.camera.position);
    const tanH = Math.tan(THREE.MathUtils.degToRad(this.persp.fov / 2));
    if (on && this.camera !== this.orthoCam) {
      this.frustumH = 2 * dist * tanH;
      this.orthoCam.zoom = 1;
      this.orthoCam.position.copy(this.persp.position);
      this.orthoCam.quaternion.copy(this.persp.quaternion);
      this.updateOrtho();
      this.camera = this.orthoCam;
    } else if (!on && this.camera !== this.persp) {
      const h = this.frustumH / this.orthoCam.zoom;
      const dir = new THREE.Vector3();
      this.orthoCam.getWorldDirection(dir);
      const d = h / (2 * tanH);
      this.persp.quaternion.copy(this.orthoCam.quaternion);
      this.persp.position.copy(this.target).addScaledVector(dir, -d);
      this.camera = this.persp;
    }
    this.changed();
  }


  private poseFor(dir: THREE.Vector3, up: THREE.Vector3, box?: THREE.Box3) {
    // fit the bounding box itself (not its sphere): project its corners onto the view axes and choose the distance
    // at which every corner is inside the frustum with a 4 % margin
    const b = box ?? this.box();
    const c = b.getCenter(new THREE.Vector3());
    const tanH = Math.tan(THREE.MathUtils.degToRad(this.persp.fov / 2));
    const aspect = Math.max(0.3, this.host.clientWidth / Math.max(1, this.host.clientHeight));
    const back = dir.clone().normalize();
    const m = new THREE.Matrix4().lookAt(back, new THREE.Vector3(), up);
    const q = new THREE.Quaternion().setFromRotationMatrix(m);
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(q), upv = new THREE.Vector3(0, 1, 0).applyQuaternion(q);
    let dist = 1, hx = 1, hy = 1;
    for (let i = 0; i < 8; i++) {
      const p = new THREE.Vector3(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z).sub(c);
      const x = Math.abs(p.dot(right)), y = Math.abs(p.dot(upv)), z = p.dot(back);
      dist = Math.max(dist, z + x / (tanH * aspect), z + y / tanH);
      hx = Math.max(hx, x); hy = Math.max(hy, y);
    }
    dist *= 1.04;
    const pos = c.clone().addScaledVector(back, dist);
    const fh = 2 * Math.max(hy, hx / aspect) * 1.04;
    return { pos, q, target: c, fh: this.camera === this.orthoCam ? fh : 2 * dist * tanH, zoom: 1 };
  }

  private box(): THREE.Box3 {
    const box = new THREE.Box3();
    this.car.updateMatrixWorld(true);
    for (const v of Object.values(this.corners)) box.expandByObject(v!.group);
    if (this.cad.batch && this.cad.group.visible) {
      const b = new THREE.Box3();
      for (const p of this.cad.parts) { b.set(new THREE.Vector3(...p.bbox[0]), new THREE.Vector3(...p.bbox[1])).applyMatrix4(this.car.matrixWorld); box.union(b); }
    }
    if (box.isEmpty()) box.set(new THREE.Vector3(-2000, -800, 0), new THREE.Vector3(500, 800, 600));
    return box;
  }

  /** Ease to a view of one corner (the wheel and its links fill the view). */
  viewCorner(corner: Corner, name: ViewName, animate = true) {
    const v = this.corners[corner];
    if (!v) return;
    this.car.updateMatrixWorld(true);
    const box = new THREE.Box3().expandByObject(v.group);
    box.expandByScalar(0.08 * box.getSize(new THREE.Vector3()).length());   // room for the overlays
    const to = this.poseFor(new THREE.Vector3(...VIEWS[name].dir), new THREE.Vector3(...VIEWS[name].up), box);
    const from = { pos: this.camera.position.clone(), q: this.camera.quaternion.clone(), target: this.target.clone(),
      fh: this.frustumH, zoom: this.orthoCam.zoom };
    this.anim = { t0: animate ? performance.now() : 0, dur: animate ? 380 : 0, from, to };
    if (!animate) this.stepAnim(1); else this.request();
  }

  /** Ease the camera to a standard view (Fit keeps the current direction). */
  view(name: ViewName | 'fit', animate = true) {
    let dir: THREE.Vector3, up: THREE.Vector3;
    if (name === 'fit') {
      dir = new THREE.Vector3(); this.camera.getWorldDirection(dir); dir.negate();
      up = new THREE.Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion);
    } else {
      dir = new THREE.Vector3(...VIEWS[name].dir); up = new THREE.Vector3(...VIEWS[name].up);
    }
    const to = this.poseFor(dir, up);
    const from = { pos: this.camera.position.clone(), q: this.camera.quaternion.clone(), target: this.target.clone(),
      fh: this.frustumH, zoom: this.orthoCam.zoom };
    if (!animate) { this.anim = { t0: 0, dur: 0, from, to }; this.stepAnim(1); return; }
    this.anim = { t0: performance.now(), dur: 380, from, to };
    this.request();
  }

  private stepAnim(t: number) {
    const a = this.anim!;
    const u = a.dur ? Math.min(1, (t - a.t0) / a.dur) : 1;
    const e = u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2;
    const q = a.from.q.clone().slerp(a.to.q, e);
    const target = a.from.target.clone().lerp(a.to.target, e);
    // distance along the view: interpolate the persp distance and the ortho height
    const d0 = a.from.pos.distanceTo(a.from.target), d1 = a.to.pos.distanceTo(a.to.target);
    const d = d0 + (d1 - d0) * e;
    const back = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
    for (const c of [this.persp, this.orthoCam]) {
      c.quaternion.copy(q);
      c.position.copy(target).addScaledVector(back, d);
    }
    this.target.copy(target);
    const h0 = a.from.fh / a.from.zoom, h1 = a.to.fh;
    this.frustumH = h0 + (h1 - h0) * e;
    this.orthoCam.zoom = 1;
    this.updateOrtho();
    if (u >= 1) this.anim = null;
    this.changed();
  }

  dispose() { this.renderer.dispose(); }
}
