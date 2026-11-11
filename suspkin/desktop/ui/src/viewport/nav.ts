// Mouse navigation presets of the common CAD programs. Rotation is about the point under the cursor at the
// start of the drag (turntable about world z, then the screen's horizontal axis); zoom keeps the point under the
// cursor fixed.
export type NavPreset = 'creo' | 'solidworks' | 'catia' | 'nx' | 'fusion';
export type NavAction = 'rotate' | 'pan' | 'zoom' | null;

export const NAV_LABELS: Record<NavPreset, string> = {
  creo: 'Creo', solidworks: 'SolidWorks', catia: 'CATIA', nx: 'NX', fusion: 'Fusion',
};

/** What each preset does, for the settings list and the README. */
export const NAV_HELP: Record<NavPreset, string> = {
  creo: 'Middle drag rotate, Shift+middle pan, Ctrl+middle zoom, wheel zoom',
  solidworks: 'Middle drag rotate, Ctrl+middle pan, Shift+middle zoom, wheel zoom',
  catia: 'Middle drag pan, middle+left or middle+right rotate, Ctrl+middle zoom, wheel zoom',
  nx: 'Middle drag rotate, Shift+middle or middle+right pan, Ctrl+middle or middle+left zoom, wheel zoom',
  fusion: 'Middle drag pan, Shift+middle rotate, wheel zoom',
};

/** buttons: the PointerEvent bitmask (1 left, 2 right, 4 middle). */
export function navAction(p: NavPreset, buttons: number, shift: boolean, ctrl: boolean): NavAction {
  const mid = (buttons & 4) !== 0, left = (buttons & 1) !== 0, right = (buttons & 2) !== 0;
  if (!mid) return null;
  switch (p) {
    case 'creo': return shift ? 'pan' : ctrl ? 'zoom' : 'rotate';
    case 'solidworks': return ctrl ? 'pan' : shift ? 'zoom' : 'rotate';
    case 'catia': return left || right ? 'rotate' : ctrl ? 'zoom' : 'pan';
    case 'nx': return right || shift ? 'pan' : left || ctrl ? 'zoom' : 'rotate';
    case 'fusion': return shift ? 'rotate' : 'pan';
  }
  return null;
}
