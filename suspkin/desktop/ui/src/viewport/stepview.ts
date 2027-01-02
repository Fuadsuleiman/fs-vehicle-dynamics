// The STEP import's 3D view: the raw STEP assembly in its own CAD frame (mm), drawn from the engine's viewing mesh
// ('SKF1', server/step_import.py mesh_bytes) with a face id per triangle. A click returns the face id and the hit
// point; the engine then snaps to the exact B-rep face (the mesh never gives a coordinate). Selected features and
// parts are highlighted and everything else is dimmed; proposed and confirmed hardpoints are drawn as markers with
// the link lines between them, and the proposed vehicle frame as an axis triad at the origin.
import * as THREE from 'three';
import { navAction, type NavPreset } from './nav';

export type StepMesh = { vertices: Float32Array; triangles: Uint32Array; faceId: Uint32Array; faceInstance: Uint32Array;
  faceSurface: Uint8Array };
export type StepPoint = { id: string; xyz: [number, number, number]; label: string; family: string; state: 'proposed' | 'confirmed' | 'preview' | 'selected' };
export type StepLine = { a: [number, number, number]; b: [number, number, number]; family: string; confirmed: boolean };

/** Parse the engine's viewing mesh: 'SKF1', counts (vertices, triangles, faces, instances), then the arrays. */
export function parseStepMesh(buf: ArrayBuffer): StepMesh {
  if (String.fromCharCode(...new Uint8Array(buf, 0, 4)) !== 'SKF1') throw new Error('not a STEP import mesh buffer');
  const [nv, nt, nf] = new Uint32Array(buf, 4, 4);
  let o = 20;
  const vertices = new Float32Array(buf, o, nv * 3); o += nv * 12;
  const triangles = new Uint32Array(buf, o, nt * 3); o += nt * 12;
  const faceId = new Uint32Array(buf, o, nt); o += nt * 4;
  const faceInstance = new Uint32Array(buf, o, nf); o += nf * 4;
  const faceSurface = new Uint8Array(buf, o, nf);
  return { vertices, triangles, faceId, faceInstance, faceSurface };
}

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

const FAMILY_VAR: Record<string, string> = { lower: '--link-lower', upper: '--link-upper', tierod: '--link-tierod',
  rod: '--link-rod', upright: '--upright', wheel: '--upright' };

export class StepView {
  host: HTMLElement;
  renderer: THREE.WebGLRenderer;
  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(30, 1, 5, 200000);
  target = new THREE.Vector3();
  up = new THREE.Vector3(0, 0, 1);
  forward = new THREE.Vector3(1, 0, 0);
  nav: NavPreset = 'creo';
  mesh: THREE.Mesh | null = null;
  data: StepMesh | null = null;
  /** first vertex -> face id, per vertex (faces are not welded, so a vertex belongs to one face) */
  private vFace: Uint32Array | null = null;
  private colours: Float32Array | null = null;
  private markers = new THREE.Group();
  private lines = new THREE.Group();
  private triad = new THREE.Group();
  private labels: HTMLDivElement[] = [];
  private labelHost: HTMLDivElement;
  private pts: StepPoint[] = [];
  private dirty = true;
  private drag: { x: number; y: number; moved: boolean; action: 'rotate' | 'pan' | 'zoom' | null; button: number } | null = null;
  private ray = new THREE.Raycaster();
  private sph = new THREE.SphereGeometry(1, 16, 12);
  private box = new THREE.BoxGeometry(1.6, 1.6, 1.6);
  private size = 1000;
  /** a click on a face (no drag): global face id and the hit point (CAD mm) */
  onPick: ((face: number, hit: [number, number, number], e: PointerEvent) => void) | null = null;
  highlightFaces = new Set<number>();
  highlightParts = new Set<number>();
  dim = false;
  stats = { renders: 0 };
  /** radius (mm) framed by a focused view */
  focusRadius = 450;

  constructor(host: HTMLElement) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    host.prepend(this.renderer.domElement);
    const cv = this.renderer.domElement;
    cv.tabIndex = 0;
    cv.setAttribute('aria-label', '3D view of the STEP assembly: drag to rotate, right drag to pan, wheel to zoom, click a face to pick it');
    cv.dataset.testid = 'step-canvas';
    this.labelHost = document.createElement('div');
    this.labelHost.className = 'steplabels';
    host.appendChild(this.labelHost);
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a939c, 1.15));
    const dl = new THREE.DirectionalLight(0xffffff, 1.1);
    dl.position.set(2000, 1500, 3000);
    this.camera.add(dl);
    this.scene.add(this.camera, this.markers, this.lines, this.triad);
    new ResizeObserver(() => this.resize()).observe(host);
    this.resize();
    this.bind();
    const loop = () => {
      if (this.dirty) {
        this.renderer.render(this.scene, this.camera);
        this.placeLabels();
        this.stats.renders++;
        this.dirty = false;
      }
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  request() { this.dirty = true; }

  dispose() {
    this.mesh?.geometry.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
    this.labelHost.remove();
  }

  private resize() {
    const w = Math.max(1, this.host.clientWidth), h = Math.max(1, this.host.clientHeight);
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.request();
  }

  setMesh(m: StepMesh) {
    this.data = m;
    if (this.mesh) { this.scene.remove(this.mesh); this.mesh.geometry.dispose(); }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(m.vertices, 3));
    g.setIndex(new THREE.BufferAttribute(m.triangles, 1));
    g.computeVertexNormals();
    const nv = m.vertices.length / 3;
    this.vFace = new Uint32Array(nv);
    for (let t = 0; t < m.faceId.length; t++) {
      const f = m.faceId[t];
      this.vFace[m.triangles[3 * t]] = f; this.vFace[m.triangles[3 * t + 1]] = f; this.vFace[m.triangles[3 * t + 2]] = f;
    }
    this.colours = new Float32Array(nv * 3);
    g.setAttribute('color', new THREE.BufferAttribute(this.colours, 3));
    g.computeBoundingBox();
    g.computeBoundingSphere();
    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.62, metalness: 0.08, side: THREE.DoubleSide });
    this.mesh = new THREE.Mesh(g, mat);
    this.scene.add(this.mesh);
    this.size = g.boundingSphere ? g.boundingSphere.radius * 2 : 1000;
    this.recolour();
    this.view('iso');
  }

  /** Base, highlighted and dimmed colours (theme tokens). */
  recolour() {
    if (!this.data || !this.colours || !this.vFace || !this.mesh) return;
    const base = css('--cad-fixed'), part = css('--cad-upright'), hi = css('--accent'), bg = css('--viewport-bottom');
    const dimmed = base.clone().lerp(bg, 0.5);
    const FI = this.data.faceInstance;
    const c = this.colours;
    const anyHi = this.highlightFaces.size > 0 || this.highlightParts.size > 0;
    for (let v = 0; v < this.vFace.length; v++) {
      const f = this.vFace[v];
      const col = this.highlightFaces.has(f) ? hi : this.highlightParts.has(FI[f]) ? part : anyHi && this.dim ? dimmed : base;
      c[3 * v] = col.r; c[3 * v + 1] = col.g; c[3 * v + 2] = col.b;
    }
    (this.mesh.geometry.getAttribute('color') as THREE.BufferAttribute).needsUpdate = true;
    this.request();
  }

  private iso: THREE.Mesh | null = null;
  /** Draw (and pick) only these parts, or every part (null): a joint inside its housing becomes reachable. */
  isolate(parts: number[] | null) {
    if (this.iso) { this.scene.remove(this.iso); this.iso.geometry.dispose(); this.iso = null; }
    if (!this.mesh || !this.data) return;
    this.mesh.visible = !parts;
    if (parts) {
      const want = new Set(parts);
      const T = this.data.triangles, F = this.data.faceId, FI = this.data.faceInstance;
      const idx: number[] = [];
      for (let t = 0; t < F.length; t++) if (want.has(FI[F[t]])) idx.push(T[3 * t], T[3 * t + 1], T[3 * t + 2]);
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', this.mesh.geometry.getAttribute('position'));
      g.setAttribute('normal', this.mesh.geometry.getAttribute('normal'));
      g.setAttribute('color', this.mesh.geometry.getAttribute('color'));
      g.setIndex(idx);
      this.iso = new THREE.Mesh(g, this.mesh.material);
      this.isoTri = [];
      for (let t = 0; t < F.length; t++) if (want.has(FI[F[t]])) this.isoTri.push(t);
      this.scene.add(this.iso);
    }
    this.request();
  }
  private isoTri: number[] = [];

  setHighlight(faces: number[], parts: number[], dim: boolean) {
    this.highlightFaces = new Set(faces);
    this.highlightParts = new Set(parts);
    this.dim = dim;
    this.recolour();
  }

  /** The vehicle frame (CAD components): the camera's up and the views follow it. */
  setFrame(forward: number[] | null, up: number[] | null, origin: number[] | null) {
    if (forward && up) {
      this.forward.set(forward[0], forward[1], forward[2]).normalize();
      this.up.set(up[0], up[1], up[2]).normalize();
    }
    this.camera.up.copy(this.up);
    this.triad.clear();
    if (forward && up && origin) {
      const o = new THREE.Vector3(origin[0], origin[1], origin[2]);
      const left = new THREE.Vector3().crossVectors(this.up, this.forward);
      const L = Math.max(200, this.size * 0.12);
      for (const [d, v, name] of [[this.forward, '--link-lower', 'x forward'], [left, '--roll-centre', 'y left'], [this.up, '--link-upper', 'z up']] as const) {
        const a = new THREE.ArrowHelper(d.clone(), o, L, css(v).getHex(), L * 0.14, L * 0.07);
        a.name = name;
        this.triad.add(a);
      }
    }
    this.request();
  }

  setPoints(pts: StepPoint[], lines: StepLine[]) {
    this.pts = pts;
    for (const m of this.markers.children) { const mm = m as THREE.Mesh; (mm.material as THREE.Material).dispose(); }
    this.markers.clear();
    for (const l of this.lines.children) { const ll = l as THREE.Line; ll.geometry.dispose(); (ll.material as THREE.Material).dispose(); }
    this.lines.clear();
    const r = Math.max(4, this.size * 0.0028);
    for (const p of pts) {
      const col = p.state === 'preview' ? css('--accent') : p.state === 'selected' ? css('--accent-strong') : css(FAMILY_VAR[p.family] ?? '--link-rod');
      // drawn over the CAD (hardpoints read through the parts, as the link lines do)
      const mat = new THREE.MeshStandardMaterial({ color: col, roughness: 0.4, transparent: true, opacity: p.state === 'proposed' ? 0.6 : 1,
        depthTest: false });
      const m = new THREE.Mesh(p.state === 'preview' ? this.box : this.sph, mat);
      m.position.set(p.xyz[0], p.xyz[1], p.xyz[2]);
      m.scale.setScalar(p.state === 'selected' || p.state === 'preview' ? r * 1.5 : r);
      m.renderOrder = p.state === 'selected' || p.state === 'preview' ? 3 : 1;
      this.markers.add(m);
    }
    for (const l of lines) {
      const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(...l.a), new THREE.Vector3(...l.b)]);
      const col = css(FAMILY_VAR[l.family] ?? '--link-rod');
      const mat = l.confirmed ? new THREE.LineBasicMaterial({ color: col, depthTest: false })
        : new THREE.LineDashedMaterial({ color: col, dashSize: r * 3, gapSize: r * 2, depthTest: false, transparent: true, opacity: 0.8 });
      const line = new THREE.Line(g, mat);
      if (!l.confirmed) line.computeLineDistances();
      line.renderOrder = 2;
      this.lines.add(line);
    }
    // labels: the selected point and confirmed points (HTML, positioned every frame)
    for (const d of this.labels) d.remove();
    this.labels = [];
    for (const p of pts) {
      if (!p.label) continue;
      const d = document.createElement('div');
      d.className = `ptlabel steplabel ${p.state}`;
      d.textContent = p.label;
      this.labelHost.appendChild(d);
      this.labels.push(d);
    }
    this.request();
  }

  private placeLabels() {
    const w = this.host.clientWidth, h = this.host.clientHeight;
    let k = 0;
    for (const p of this.pts) {
      if (!p.label) continue;
      const d = this.labels[k++];
      if (!d) continue;
      const v = new THREE.Vector3(p.xyz[0], p.xyz[1], p.xyz[2]).project(this.camera);
      const vis = v.z < 1 && v.x > -1.1 && v.x < 1.1 && v.y > -1.1 && v.y < 1.1;
      d.style.display = vis ? '' : 'none';
      d.style.transform = `translate(${((v.x + 1) / 2) * w + 7}px, ${((1 - v.y) / 2) * h - 16}px)`;
    }
  }

  /** Screen position (px in the host) of a CAD point. */
  toScreen(xyz: number[]): { x: number; y: number } {
    const v = new THREE.Vector3(xyz[0], xyz[1], xyz[2]).project(this.camera);
    return { x: ((v.x + 1) / 2) * this.host.clientWidth, y: ((1 - v.y) / 2) * this.host.clientHeight };
  }

  /** Face and hit point under a screen position (client px). */
  pickAt(clientX: number, clientY: number): { face: number; hit: [number, number, number] } | null {
    if (!this.mesh || !this.data) return null;
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((clientX - r.left) / r.width) * 2 - 1, -((clientY - r.top) / r.height) * 2 + 1);
    this.ray.setFromCamera(ndc, this.camera);
    const target = this.iso ?? this.mesh;
    const hits = this.ray.intersectObject(target, false);
    if (!hits.length || hits[0].faceIndex === undefined || hits[0].faceIndex === null) return null;
    const h = hits[0];
    const tri = this.iso ? this.isoTri[h.faceIndex!] : h.faceIndex!;
    return { face: this.data.faceId[tri], hit: [h.point.x, h.point.y, h.point.z] };
  }

  // ------------------------------------------------------------------ camera
  view(name: 'iso' | 'front' | 'side' | 'top' | 'fit', focus?: number[]) {
    if (!this.mesh) return;
    const bs = this.mesh.geometry.boundingSphere!;
    const c = focus ? new THREE.Vector3(focus[0], focus[1], focus[2]) : bs.center.clone();
    const left = new THREE.Vector3().crossVectors(this.up, this.forward);
    let dir: THREE.Vector3;
    if (name === 'front') dir = this.forward.clone();
    else if (name === 'side') dir = left.clone();
    else if (name === 'top') dir = this.up.clone();
    else if (name === 'fit') dir = this.camera.position.clone().sub(this.target).normalize();
    else if (focus) {
      // from inboard, above and ahead: a corner's linkage seen from the car's centre plane, not through the tyre
      const side = Math.sign(c.clone().sub(bs.center).dot(left)) || 1;
      dir = left.clone().multiplyScalar(-0.72 * side).add(this.up.clone().multiplyScalar(0.5)).add(this.forward.clone().multiplyScalar(0.48)).normalize();
    } else dir = this.forward.clone().multiplyScalar(0.62).add(left.clone().multiplyScalar(0.58)).add(this.up.clone().multiplyScalar(0.53)).normalize();
    const rad = focus ? Math.max(150, Math.min(bs.radius, this.focusRadius)) : bs.radius;
    const dist = rad / Math.sin((this.camera.fov * Math.PI) / 360) * 1.05;
    this.target.copy(c);
    this.camera.up.copy(name === 'top' ? this.forward : this.up);
    this.camera.position.copy(c).addScaledVector(dir, dist);
    this.camera.near = Math.max(1, dist / 1000);
    this.camera.far = dist * 20 + bs.radius * 4;
    this.camera.updateProjectionMatrix();
    this.camera.lookAt(this.target);
    this.request();
  }

  private bind() {
    const cv = this.renderer.domElement;
    cv.addEventListener('contextmenu', (e) => e.preventDefault());
    cv.addEventListener('pointerdown', (e) => {
      cv.setPointerCapture(e.pointerId);
      const preset = navAction(this.nav, e.buttons, e.shiftKey, e.ctrlKey);
      const action = preset ?? (e.button === 2 || (e.button === 0 && e.shiftKey) ? 'pan' : e.button === 0 ? 'rotate' : null);
      this.drag = { x: e.clientX, y: e.clientY, moved: false, action, button: e.button };
    });
    cv.addEventListener('pointermove', (e) => {
      const d = this.drag;
      if (!d) return;
      const dx = e.clientX - d.x, dy = e.clientY - d.y;
      if (!d.moved && Math.hypot(dx, dy) < 4) return;
      d.moved = true;
      d.x = e.clientX; d.y = e.clientY;
      if (d.action === 'rotate') this.rotate(dx, dy);
      else if (d.action === 'pan') this.pan(dx, dy);
      else if (d.action === 'zoom') this.zoom(Math.exp(dy * 0.01));
    });
    cv.addEventListener('pointerup', (e) => {
      const d = this.drag;
      this.drag = null;
      if (d && !d.moved && d.button === 0 && this.onPick) {
        const p = this.pickAt(e.clientX, e.clientY);
        if (p) this.onPick(p.face, p.hit, e);
      }
    });
    cv.addEventListener('wheel', (e) => { e.preventDefault(); this.zoom(Math.exp(e.deltaY * 0.0012)); }, { passive: false });
    cv.addEventListener('keydown', (e) => {
      const step = 12;
      if (e.key === 'ArrowLeft') this.rotate(-step, 0); else if (e.key === 'ArrowRight') this.rotate(step, 0);
      else if (e.key === 'ArrowUp') this.rotate(0, -step); else if (e.key === 'ArrowDown') this.rotate(0, step);
      else if (e.key === '+' || e.key === '=') this.zoom(0.85); else if (e.key === '-') this.zoom(1.18);
      else if (e.key === 'f' || e.key === 'F') this.view('fit');
      else return;
      e.preventDefault();
    });
  }

  rotate(dx: number, dy: number) {
    const off = this.camera.position.clone().sub(this.target);
    const q1 = new THREE.Quaternion().setFromAxisAngle(this.up, -dx * 0.006);
    off.applyQuaternion(q1);
    const right = new THREE.Vector3().crossVectors(off, this.camera.up).normalize();
    const q2 = new THREE.Quaternion().setFromAxisAngle(right, dy * 0.006);
    const o2 = off.clone().applyQuaternion(q2);
    if (Math.abs(o2.clone().normalize().dot(this.up)) < 0.995) off.copy(o2);
    this.camera.position.copy(this.target).add(off);
    this.camera.up.copy(this.up);
    this.camera.lookAt(this.target);
    this.request();
  }

  pan(dx: number, dy: number) {
    const dist = this.camera.position.distanceTo(this.target);
    const k = (2 * dist * Math.tan((this.camera.fov * Math.PI) / 360)) / Math.max(1, this.host.clientHeight);
    const right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 0);
    const upv = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 1);
    const move = right.multiplyScalar(-dx * k).add(upv.multiplyScalar(dy * k));
    this.camera.position.add(move); this.target.add(move);
    this.request();
  }

  zoom(f: number) {
    const off = this.camera.position.clone().sub(this.target).multiplyScalar(f);
    this.camera.position.copy(this.target).add(off);
    this.request();
  }
}
