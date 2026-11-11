// Section view: one clipping plane normal to x, y or z (body frame, through the car group) with a draggable
// offset. Cut solids are capped cheaply: materials patched with ``capped`` draw their back faces in the flat
// --section-cap colour, so the inside of a cut part reads as a cap face (exact for closed meshes seen through the
// cut; no stencil passes).
import * as THREE from 'three';

const capColour = { value: new THREE.Color(0x888888) };
/** 1 while a section is shown: back faces draw as caps only then (a transparent tyre shows its inside otherwise). */
export const capOn = { value: 0 };

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

/** Patch a material so its back faces render in the cap colour (used with side = DoubleSide while cutting). */
export function capped<T extends THREE.Material>(m: T): T {
  m.onBeforeCompile = (sh) => {
    sh.uniforms.capColour = capColour;
    sh.uniforms.capOn = capOn;
    sh.fragmentShader = sh.fragmentShader.replace('void main() {', 'uniform vec3 capColour;\nuniform float capOn;\nvoid main() {')
      .replace('#include <dithering_fragment>', '#include <dithering_fragment>\n\tif ( capOn > 0.5 && ! gl_FrontFacing ) gl_FragColor = vec4( capColour, 1.0 );');
  };
  m.customProgramCacheKey = () => 'capped';
  return m;
}

export function applySectionTheme() { capColour.value.copy(css('--section-cap')); }

export type SectionAxis = 'x' | 'y' | 'z';
const N: Record<SectionAxis, THREE.Vector3> = { x: new THREE.Vector3(-1, 0, 0), y: new THREE.Vector3(0, -1, 0), z: new THREE.Vector3(0, 0, -1) };

/** World clipping plane keeping the part of the car with coordinate < offset along the axis (body frame mapped
 *  by the car group's matrix). */
export function sectionPlane(axis: SectionAxis, offset: number, car: THREE.Object3D): THREE.Plane {
  const p = new THREE.Plane(N[axis].clone(), offset);
  car.updateMatrixWorld(true);
  return p.applyMatrix4(car.matrixWorld);
}

/** Range of offsets for an axis from a bounding box (body frame). */
export function sectionRange(axis: SectionAxis, box: THREE.Box3): [number, number] {
  const i = axis === 'x' ? 'x' : axis === 'y' ? 'y' : 'z';
  return [Math.floor(box.min[i] - 20), Math.ceil(box.max[i] + 20)];
}
