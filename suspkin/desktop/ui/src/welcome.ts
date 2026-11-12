// Start screen and guided tour state: recent projects (kept in this browser's localStorage, newest first), whether
// the tour was offered or finished, and the actions the start screen's cards run. Every storage access is wrapped:
// a private window or blocked storage only loses the list.
import { api, EngineDown } from './api';
import { load, persist, store, type Model } from './store';
import { ask, askPath, confirmDiscard } from './files';

export type RecentProject = { path: string; name: string; time: string; front?: string; rear?: string };
const RECENT_KEY = 'recentProjects';
const RECENT_MAX = 8;

type L = () => void;
const ls = new Set<L>();
export const recentProjects = {
  get(): RecentProject[] {
    const v = load<unknown>(RECENT_KEY, []);
    return Array.isArray(v) ? v.filter((r): r is RecentProject => !!r && typeof r === 'object' && typeof (r as any).path === 'string' && !!(r as any).path) : [];
  },
  set(rows: RecentProject[]) { persist(RECENT_KEY, rows.slice(0, RECENT_MAX)); ls.forEach((l) => l()); },
  sub(l: L) { ls.add(l); return () => { ls.delete(l); }; },
  remove(path: string) { this.set(this.get().filter((r) => r.path !== path)); },
};

/** After a successful open: a project file, or a front / rear pair (listed by its front file). */
export function rememberProject(req: { path?: string; front?: string; rear?: string }, model: Model) {
  const path = req.path || model.path || req.front || '';
  if (!path) return;
  const row: RecentProject = { path, name: model.name, time: new Date().toISOString() };
  if (!req.path && req.front && req.rear) { row.front = req.front; row.rear = req.rear; }
  recentProjects.set([row, ...recentProjects.get().filter((r) => r.path !== path)]);
}

/** Which of the recent projects still exist (the engine looks; null when it cannot be asked). */
export async function checkExisting(rows: RecentProject[]): Promise<Record<string, boolean> | null> {
  if (!rows.length) return {};
  const paths = rows.flatMap((r) => (r.front && r.rear ? [r.front, r.rear] : [r.path]));
  const out = await api<{ exists: boolean[] }>('/api/exists', { paths });
  const ok: Record<string, boolean> = {};
  let i = 0;
  for (const r of rows) {
    if (r.front && r.rear) { ok[r.path] = out.exists[i] && out.exists[i + 1]; i += 2; } else { ok[r.path] = out.exists[i]; i += 1; }
  }
  return ok;
}

/** Open a car from the start screen; throws with a message for the user. */
export async function openCar(req: { path?: string; front?: string; rear?: string; example?: string }): Promise<boolean> {
  if (store.get().model && !(await confirmDiscard('Open another car'))) return false;
  const { kin } = await import('./kin');
  try { await kin.open(req); } catch (e: any) {
    if (e instanceof EngineDown) throw new Error('The engine is not answering, so the car could not be opened.');
    throw e;
  }
  return true;
}

/** Open project: the native Open dialog in the desktop app, a path field in a browser. */
export async function openProjectDialog(): Promise<boolean> {
  const p = await askPath('Open project', 'Project file (.yaml)', '', 'open');
  if (!p) return false;
  return openCar({ path: p });
}

export const HARDPOINT_FILTER = [{ name: 'Hardpoint YAML', extensions: ['yaml', 'yml'] }];
export const STEP_FILTER = [{ name: 'STEP', extensions: ['step', 'stp', 'STEP', 'STP'] }];

/** New car from the template: copy the generic FS car to a project file the user names, then open it. */
export async function newFromTemplate(): Promise<boolean> {
  const p = await askPath('New car from the template', 'New project file (its two hardpoint files are written beside it)', 'my_car.yaml', 'save');
  if (!p) return false;
  let out: { path: string };
  try { out = await api<{ path: string }>('/api/new_from_template', { path: p }); }
  catch (e: any) {
    if (!/^already exist/.test(e.message)) throw e;
    if (!(await ask(`${e.message}`, 'New car'))) return false;
    out = await api<{ path: string }>('/api/new_from_template', { path: p, overwrite: true });
  }
  return openCar({ path: out.path });
}

/** Ask the engine whether STEP files can be read (null: unknown, the engine did not say). */
export async function refreshCadAvailable() {
  try {
    const h = await api<{ cad?: boolean }>('/api/health');
    store.set({ cadAvailable: typeof h.cad === 'boolean' ? h.cad : null });
  } catch { store.set({ cadAvailable: null }); }
}

/** Import from STEP: open the car the parts belong to, then load the parts around it. */
export async function importStep(step: string, frame: string, car: { example?: string; front?: string; rear?: string }) {
  if (!(await openCar(car))) return false;
  // the car is open now and the start screen has gone: a failure from here on is shown as a notice
  const { visuals } = await import('./visuals');
  await visuals.loadCad(step, frame || undefined);
  if (!store.get().cad) store.set({ notice: `The car opened, but the STEP file did not load. ${store.get().message.replace(/^CAD parts not loaded: /, '')}` });
  return true;
}

// ------------------------------------------------------------------ tour
export const tourDone = () => !!load('tourDone', false);
export const tourOffered = () => !!load('tourOffered', false);
export function finishTour(completed: boolean) {
  persist('tourOffered', true);
  if (completed) persist('tourDone', true);
  store.set({ tour: null, tourOffer: false });
}

/** Start the guided tour; with no car open, the generic example is opened first. */
export async function startTour() {
  persist('tourOffered', true);
  store.set({ tourOffer: false, openDialog: false });
  const { files } = await import('./files');
  files.set({ menu: false });
  if (!store.get().model) {
    let ex = store.get().examples;
    if (!Object.keys(ex).length) {
      // pressed before the list arrived (or after it failed): ask again
      try { ex = (await api<{ examples: typeof ex }>('/api/examples')).examples; store.set({ examples: ex, examplesError: null }); } catch { /* reported below */ }
    }
    const id = ex.generic_fs_car ? 'generic_fs_car' : Object.keys(ex)[0];
    if (!id) { throw new Error('The tour needs a car, and no example car was found: open a project first.'); }
    store.set({ message: 'Opening the generic example for the tour…' });
    try { if (!(await openCar({ example: id }))) return; } catch (e: any) { throw new Error(`The tour could not open the example car: ${e.message}`); }
  }
  store.set({ tab: 'kinematics', bottom: 'curves', start: false, tour: 0 });
}

/** First launch: offer the tour once, after the first car is open. */
export function offerTourOnce() {
  if (tourOffered() || tourDone() || store.get().tour !== null) return;
  store.set({ tourOffer: true });
}
