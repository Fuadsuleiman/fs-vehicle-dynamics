// 3D replay of a simulation run: the track, the car body at each frame and the four corners drawn from the engine's
// corner point tables (interpolated at the frame's bump and rack), wheels spinning. World frame: x, y on the
// ground, z up (m); the body frame is ISO 8855 (x forward, y left, z up) with the engine's origin.
import * as THREE from 'three';
import type { Replay, TrackGeo } from './simapi';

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

type CornerVis = { links: { mesh: THREE.Mesh; a: number; b: number }[]; wheel: THREE.Group; spin: THREE.Group };

export class ReplayView {
  host: HTMLElement;
  renderer: THREE.WebGLRenderer;
  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(40, 1, 0.05, 3000);
  world = new THREE.Group();
  trackG = new THREE.Group();
  car = new THREE.Group();
  body = new THREE.Group();
  corners: CornerVis[] = [];
  replay: Replay | null = null;
  chase = true;
  az = -2.4; el = 0.42; dist = 7;
  private mats = new Map<string, THREE.MeshStandardMaterial>();
  private cyl = new THREE.CylinderGeometry(1, 1, 1, 10);
  private drag: { x: number; y: number } | null = null;
  private dirty = true;
  private pose = { X: new THREE.Vector3(), q: new THREE.Quaternion(), yaw: 0 };
  renders = 0;

  constructor(host: HTMLElement) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    host.prepend(this.renderer.domElement);
    this.renderer.domElement.setAttribute('aria-label', '3D replay of the run');
    this.camera.up.set(0, 0, 1);
    this.scene.add(this.world);
    this.world.add(this.trackG, this.car);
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
    el.addEventListener('wheel', (e) => { e.preventDefault(); this.dist = Math.min(400, Math.max(1.5, this.dist * (1 + Math.sign(e.deltaY) * 0.1))); this.dirty = true; }, { passive: false });
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    const loop = () => { if (this.dirty) this.render(); requestAnimationFrame(loop); };
    requestAnimationFrame(loop);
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
  retheme() {
    this.mats.forEach((m) => m.color.copy(css((m as any).userData.v)));
    this.trackG.traverse((o: any) => { if (o.material?.userData?.v) o.material.color.copy(css(o.material.userData.v)); });
    this.dirty = true;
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
    // surface strip between the edges
    const n = Math.min(t.left.length, t.right.length);
    const pos: number[] = [];
    for (let i = 0; i + 1 < n; i++) {
      const a = t.left[i], b = t.right[i], c = t.left[i + 1], d = t.right[i + 1];
      pos.push(a[0], a[1], 0, b[0], b[1], 0, c[0], c[1], 0, b[0], b[1], 0, d[0], d[1], 0, c[0], c[1], 0);
    }
    const sg = new THREE.BufferGeometry();
    sg.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    sg.computeVertexNormals();
    const sm = new THREE.MeshStandardMaterial({ color: css('--chassis-fill'), roughness: 1, side: THREE.DoubleSide });
    (sm as any).userData.v = '--chassis-fill';
    this.trackG.add(new THREE.Mesh(sg, sm));
    poly(t.left, '--ground-line');
    poly(t.right, '--ground-line');
    poly(t.x.map((x, i) => [x, t.y[i]]), '--ground-hatch', true);
    // ground grid
    let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    t.x.forEach((x, i) => { xmin = Math.min(xmin, x); xmax = Math.max(xmax, x); ymin = Math.min(ymin, t.y[i]); ymax = Math.max(ymax, t.y[i]); });
    const size = Math.max(xmax - xmin, ymax - ymin) + 40;
    const grid = new THREE.GridHelper(Math.ceil(size / 5) * 5, Math.ceil(size / 5), css('--border-subtle'), css('--border-subtle'));
    grid.rotation.x = Math.PI / 2;
    grid.position.set((xmin + xmax) / 2, (ymin + ymax) / 2, -0.002);
    (grid.material as any).userData = { v: '--border-subtle' };
    this.trackG.add(grid);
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
    if (!r || !r.geometry?.x_axle_m) { this.dirty = true; return; }
    const g = r.geometry;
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
        return { mesh: m, a: idx(l.a), b: idx(l.b) };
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
    this.dirty = true;
  }

  render() {
    this.dirty = false;
    const target = this.pose.X.clone();
    if (this.chase) {
      const yaw = this.pose.yaw;
      const back = new THREE.Vector3(-Math.cos(yaw), -Math.sin(yaw), 0);
      this.camera.position.copy(target).addScaledVector(back, this.dist * Math.cos(this.el) * 0.9).add(new THREE.Vector3(0, 0, this.dist * Math.sin(this.el)));
      this.camera.lookAt(target.clone().addScaledVector(back, -2.0));
    } else {
      const d = this.dist;
      this.camera.position.set(target.x + d * Math.cos(this.el) * Math.cos(this.az), target.y + d * Math.cos(this.el) * Math.sin(this.az), target.z + d * Math.sin(this.el));
      this.camera.lookAt(target);
    }
    this.renderer.render(this.scene, this.camera);
    this.renders++;
  }

  overview() {
    this.chase = false;
    this.dist = 40; this.el = 1.1;
    this.dirty = true;
  }

  dispose() { this.renderer.dispose(); this.renderer.domElement.remove(); }
}
