// Reusable viewport parts for other workspaces (a simulation replay, reports): the parametric wheel and rim,
// the axial-force colour ramp, the CAD parts layer and the section helpers. None of them computes kinematics:
// they draw engine points, spin axes, transforms and forces as given.
export { buildWheel, placeWheel, wheelAngles, tyreProfile, rimProfile, defaultMat, type WheelParts, type MatFn } from './wheel';
export { forceColor, forceGradient, forceText, niceMax, FORCE_STOPS } from './forces';
export { CadLayer, parseMesh, bodyVar } from './cad';
export { capped, sectionPlane, sectionRange, applySectionTheme, capOn, type SectionAxis } from './section';
