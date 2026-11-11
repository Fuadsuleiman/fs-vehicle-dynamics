// CAD parts around the linkage: the server's tessellated STEP (one binary buffer, server/visuals.py
// CadParts.mesh_bytes) drawn as one THREE.BatchedMesh (a single draw call however many parts), with per-part
// visibility and transparency (a transparent part leaves the batch for its own mesh) and per-body rigid
// transforms from the engine (a part on a moving body follows that body; chassis parts stay on the chassis).
import * as THREE from 'three';
import type { CadPart } from '../store';
import { capped } from './section';

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

/** Parse the server's binary mesh: 'SKM1', vertex count, triangle count, float32 xyz, uint32 indices. */
export function parseMesh(buf: ArrayBuffer): { vertices: Float32Array; triangles: Uint32Array; ranges: Uint32Array | null } {
  const head = new Uint8Array(buf, 0, 4);
  if (String.fromCharCode(...head) !== 'SKM1') throw new Error('not a suspkin mesh buffer');
  const [nv, nt] = new Uint32Array(buf, 4, 2);
  const end = 12 + nv * 12 + nt * 12;
  return { vertices: new Float32Array(buf, 12, nv * 3), triangles: new Uint32Array(buf, 12 + nv * 12, nt * 3),
    ranges: buf.byteLength > end ? new Uint32Array(buf, end, (buf.byteLength - end) / 4) : null };
}

/** Parts at or above this many triangles in all get a coarse level of detail, drawn while the view moves. */
export const LOD_TRIANGLES = 200_000;

/** Body colour token of a part (chassis neutral, moving parts darker). */
export function bodyVar(body: string): string {
  if (body === 'chassis') return '--cad-fixed';
  if (body.endsWith(':upright')) return '--cad-upright';
  return '--cad-moving';
}

export class CadLayer {
  group = new THREE.Group();
  parts: CadPart[] = [];
  batch: THREE.BatchedMesh | null = null;
  /** Coarse level of detail (vertex clustering on the server), shown instead of ``batch`` while the view moves. */
  coarse: THREE.BatchedMesh | null = null;
  lod = 0;
  private instLo: number[] = [];
  private inst: number[] = [];
  private geoms: THREE.BufferGeometry[] = [];
  private loose = new Map<number, THREE.Mesh>();
  private hidden = new Set<number>();
  private opacity = new Map<number, number>();
  private matrices: THREE.Matrix4[] = [];
  material: THREE.MeshStandardMaterial;
  stats = { parts: 0, triangles: 0, buildMs: 0 };

  constructor() {
    this.group.name = 'cad';
    this.material = new THREE.MeshStandardMaterial({ roughness: 0.6, metalness: 0.1, side: THREE.FrontSide });
    capped(this.material);
  }

  clear() {
    this.group.clear();
    this.batch?.dispose();
    this.batch = null;
    this.coarse?.dispose();
    this.coarse = null;
    this.instLo = [];
    this.lod = 0;
    for (const g of this.geoms) g.dispose();
    for (const m of this.loose.values()) (m.material as THREE.Material).dispose();
    this.geoms = []; this.inst = []; this.loose.clear(); this.parts = []; this.matrices = [];
  }

  /** Build the batch from the parts table and the binary mesh. */
  load(parts: CadPart[], vertices: Float32Array, triangles: Uint32Array) {
    const t0 = performance.now();
    this.clear();
    this.parts = parts;
    let nv = 0, ni = 0;
    for (const p of parts) { nv += p.v[1] - p.v[0]; ni += (p.t[1] - p.t[0]) * 3; }
    const batch = new THREE.BatchedMesh(Math.max(1, parts.length), Math.max(3, nv), Math.max(3, ni), this.material);
    batch.perObjectFrustumCulled = true;
    batch.sortObjects = false;
    for (const p of parts) {
      const v0 = p.v[0], v1 = p.v[1];
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(vertices.slice(v0 * 3, v1 * 3), 3));
      const idx = new Uint32Array((p.t[1] - p.t[0]) * 3);
      const src = triangles.subarray(p.t[0] * 3, p.t[1] * 3);
      for (let i = 0; i < idx.length; i++) idx[i] = src[i] - v0;
      g.setIndex(new THREE.BufferAttribute(idx, 1));
      g.computeVertexNormals();
      g.computeBoundingBox(); g.computeBoundingSphere();
      this.geoms.push(g);
      const gid = batch.addGeometry(g);
      const id = batch.addInstance(gid);
      this.inst.push(id);
      this.matrices.push(new THREE.Matrix4());
    }
    batch.userData = { kind: 'cad' };
    this.batch = batch;
    this.group.add(batch);
    this.applyTheme();
    this.stats = { parts: parts.length, triangles: ni / 3, buildMs: performance.now() - t0 };
  }

  /** Build the coarse level from the server's coarse mesh (part ranges in ``ranges``, 4 per part). */
  loadCoarse(vertices: Float32Array, triangles: Uint32Array, ranges: Uint32Array) {
    if (!this.batch) return;
    let nv = 0, ni = 0;
    this.parts.forEach((_, k) => { nv += ranges[4 * k + 1] - ranges[4 * k]; ni += (ranges[4 * k + 3] - ranges[4 * k + 2]) * 3; });
    const b = new THREE.BatchedMesh(Math.max(1, this.parts.length), Math.max(3, nv), Math.max(3, ni), this.material);
    b.perObjectFrustumCulled = true;
    b.sortObjects = false;
    this.instLo = this.parts.map((_, k) => {
      const v0 = ranges[4 * k], v1 = ranges[4 * k + 1], t0 = ranges[4 * k + 2], t1 = ranges[4 * k + 3];
      if (t1 <= t0) return -1;
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(vertices.slice(v0 * 3, v1 * 3), 3));
      const idx = new Uint32Array((t1 - t0) * 3), src = triangles.subarray(t0 * 3, t1 * 3);
      for (let i = 0; i < idx.length; i++) idx[i] = src[i] - v0;
      g.setIndex(new THREE.BufferAttribute(idx, 1));
      g.computeVertexNormals();
      const id = b.addInstance(b.addGeometry(g));
      g.dispose();
      b.setMatrixAt(id, this.matrices[k]);
      return id;
    });
    b.visible = false;
    b.userData = { kind: 'cad', coarse: true };
    this.coarse = b;
    this.group.add(b);
    this.applyTheme();
    this.parts.forEach((_, k) => this.sync(k));
  }

  /** Draw the coarse level (1, while the view moves) or the full one (0). */
  setLod(level: number) {
    const l = this.coarse ? level : 0;
    if (l === this.lod) return;
    this.lod = l;
    if (this.batch) this.batch.visible = l === 0;
    if (this.coarse) this.coarse.visible = l === 1;
  }

  applyTheme() {
    if (!this.batch) return;
    const c = new THREE.Color();
    this.parts.forEach((p, k) => {
      c.copy(css(bodyVar(p.body)));
      this.batch!.setColorAt(this.inst[k], c);
      if (this.coarse && this.instLo[k] >= 0) this.coarse.setColorAt(this.instLo[k], c);
    });
    for (const [k, m] of this.loose) (m.material as THREE.MeshStandardMaterial).color.copy(css(bodyVar(this.parts[k].body)));
  }

  /** Re-read the assignment of every part (after a change in the model tree). */
  setParts(parts: CadPart[]) {
    if (parts.length !== this.parts.length) return;
    this.parts = parts;
    this.applyTheme();
  }

  setVisible(k: number, on: boolean) {
    if (on) this.hidden.delete(k); else this.hidden.add(k);
    this.sync(k);
  }

  setOpacity(k: number, a: number) {
    if (a >= 0.999) this.opacity.delete(k); else this.opacity.set(k, a);
    this.sync(k);
  }

  setAllVisible(on: boolean) { this.group.visible = on; }

  private sync(k: number) {
    if (!this.batch) return;
    const hide = this.hidden.has(k), a = this.opacity.get(k);
    const transparent = a !== undefined;
    this.batch.setVisibleAt(this.inst[k], !hide && !transparent);
    if (this.coarse && this.instLo[k] >= 0) this.coarse.setVisibleAt(this.instLo[k], !hide && !transparent);
    let m = this.loose.get(k);
    if (transparent && !m) {
      const mm = new THREE.MeshStandardMaterial({ roughness: 0.6, metalness: 0.1, transparent: true,
        depthWrite: false, color: css(bodyVar(this.parts[k].body)), clippingPlanes: this.material.clippingPlanes ?? undefined });
      m = new THREE.Mesh(this.geoms[k], mm);
      m.matrixAutoUpdate = false;
      m.matrix.copy(this.matrices[k]);
      m.userData = { kind: 'cad', part: k };
      m.renderOrder = 3;
      this.group.add(m);
      this.loose.set(k, m);
    }
    if (m) {
      m.visible = transparent && !hide;
      if (transparent) (m.material as THREE.MeshStandardMaterial).opacity = a!;
    }
  }

  /** Clipping planes of the section view (null clears). */
  setClipping(planes: THREE.Plane[] | null) {
    this.material.clippingPlanes = planes;
    this.material.side = planes ? THREE.DoubleSide : THREE.FrontSide;
    this.material.needsUpdate = true;
    for (const m of this.loose.values()) { (m.material as THREE.Material).clippingPlanes = planes as THREE.Plane[]; (m.material as THREE.Material).needsUpdate = true; }
  }

  /** Set the transform (design -> pose, body frame) of every part of a body ('FL:upright' ...). */
  setBody(body: string, M: THREE.Matrix4 | null) {
    if (!this.batch) return;
    this.parts.forEach((p, k) => {
      if (p.body !== body) return;
      if (M) this.matrices[k].copy(M); else this.matrices[k].identity();
      this.batch!.setMatrixAt(this.inst[k], this.matrices[k]);
      if (this.coarse && this.instLo[k] >= 0) this.coarse.setMatrixAt(this.instLo[k], this.matrices[k]);
      const m = this.loose.get(k);
      if (m) m.matrix.copy(this.matrices[k]);
    });
  }

  /** Bodies that carry at least one part. */
  bodies(): Set<string> { return new Set(this.parts.map((p) => p.body)); }

  /** Part and position of a ray hit (world), with the nearest vertex of the hit triangle (snap). */
  hitInfo(h: THREE.Intersection): { part: number; point: THREE.Vector3; vertex: THREE.Vector3; local: THREE.Vector3 } | null {
    const part = h.object === this.batch ? this.inst.indexOf((h as any).batchId) : h.object.userData?.part;
    if (part === undefined || part < 0 || !h.face) return null;
    // a batch hit's face indices address the batch's own vertex buffer (which holds the part-local positions)
    const g = h.object === this.batch ? this.batch.geometry : this.geoms[part];
    const pos = g.getAttribute('position') as THREE.BufferAttribute;
    const toWorld = new THREE.Matrix4().multiplyMatrices(this.group.matrixWorld, this.matrices[part]);
    let best: THREE.Vector3 | null = null, local: THREE.Vector3 | null = null, bd = Infinity;
    for (const i of [h.face.a, h.face.b, h.face.c]) {
      const l = new THREE.Vector3().fromBufferAttribute(pos, i);
      const w = l.clone().applyMatrix4(toWorld);
      const d = w.distanceTo(h.point);
      if (d < bd) { bd = d; best = w; local = l; }
    }
    return { part, point: h.point.clone(), vertex: best!, local: local! };
  }

  /** World position of a part-local point at the part's current transform. */
  worldOf(part: number, local: THREE.Vector3): THREE.Vector3 {
    return local.clone().applyMatrix4(this.matrices[part]).applyMatrix4(this.group.matrixWorld);
  }

  /** Objects to raycast. */
  pickables(): THREE.Object3D[] {
    const o: THREE.Object3D[] = [];
    if (this.batch && this.group.visible) o.push(this.batch);
    for (const m of this.loose.values()) if (m.visible && this.group.visible) o.push(m);
    return o;
  }
}
