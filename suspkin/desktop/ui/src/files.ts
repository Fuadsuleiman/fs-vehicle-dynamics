// File actions: Save (Ctrl+S), Save as (Ctrl+Shift+S), unsaved-changes tracking, recent files, and the prompts on
// open and close. The engine writes the files (suspkin/app/saving.py); in Tauri the paths come from the native
// dialogs, in a browser from a path field.
import { useEffect, useState } from 'preact/hooks';
import { api, inTauri, onApiPost } from './api';
import { store } from './store';

export type Dirty = { kinematics: boolean; simulation: boolean; any: boolean; name: string };
export type Recent = { path: string; kind: string; name: string; time: string };
export type FileState = {
  dirty: Dirty;
  recent: Recent[];
  menu: boolean;
  pathDialog: null | { title: string; label: string; value: string; action: string; resolve: (p: string | null) => void };
  lastSaved: string[];
};

type L = () => void;
class FileStore {
  s: FileState = { dirty: { kinematics: false, simulation: false, any: false, name: '' }, recent: [], menu: false, pathDialog: null, lastSaved: [] };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<FileState>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const files = new FileStore();
(window as any).__files = files;

export function useFiles<T>(sel: (s: FileState) => T): T {
  const [v, setV] = useState(() => sel(files.get()));
  useEffect(() => { const l = () => { const n = sel(files.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = files.sub(l); l(); return un; }, []);
  return v;
}

const MUTATING = /^\/api\/(edit|open|save|alignment|car_data|ground|cad\/assign|cad\/load|sim\/setup|sim\/car|sim\/tyre|sim\/save|step\/export|workbook\/export|lab\/apply|recovery\/apply)$/;
let timer: any = 0;
// set at once by a change that may leave unsaved work, until the engine's answer replaces it: a close in between
// still asks
let pending = false;
export async function refreshDirty() {
  try { files.set({ dirty: await api<Dirty>('/api/dirty') }); pending = false; } catch { /* engine down: keep the last state */ }
}
onApiPost((path) => {
  if (!MUTATING.test(path)) return;
  if (!/save$/.test(path)) pending = true;
  clearTimeout(timer); timer = setTimeout(() => void refreshDirty(), 150);
});

export async function refreshRecent() {
  try { const r = (await api<{ recent?: Recent[] }>('/api/recent')).recent; files.set({ recent: Array.isArray(r) ? r : [] }); } catch { /* */ }
}

/** ``name`` in the folder a save starts in: ``dir`` (a file's folder), else the open car's folder, else the home
 * folder; never the bundled examples (never written). The engine refuses a relative path, so the field starts full. */
export function fullPath(name: string, dir?: string): string {
  const s = store.get();
  const bundled = (s.bundledDir ?? '').replace(/[\\/]+$/, '');
  const ok = (d?: string) => !!d && !(bundled && (d === bundled || d.startsWith(bundled + '/') || d.startsWith(bundled + '\\')));
  const d = [dir, (s.model as any)?.default_dir, s.homeDir].find(ok);
  if (!d) return name;
  const sep = d.includes('\\') && !d.includes('/') ? '\\' : '/';
  return d.replace(/[\\/]+$/, '') + sep + name;
}

/** The folder of a file path ('' for a bare name). */
export const dirOf = (p: string) => { const i = Math.max(p.lastIndexOf('/'), p.lastIndexOf('\\')); return i > 0 ? p.slice(0, i) : ''; };

/** A path from the user: the native dialog in Tauri, a path field in a browser. */
export async function askPath(title: string, label: string, value: string, kind: 'save' | 'open', filters = [{ name: 'suspkin YAML', extensions: ['yaml', 'yml'] }]): Promise<string | null> {
  if (inTauri()) {
    try {
      const r = await window.__TAURI_INTERNALS__!.invoke(`plugin:dialog|${kind}`, { options: { title, defaultPath: value || undefined, filters } });
      return typeof r === 'string' ? r : r?.path ?? null;
    } catch { /* the dialog plugin is missing: fall back to the path field */ }
  }
  // a second request answers the first one with "cancelled" instead of leaving it waiting
  files.get().pathDialog?.resolve(null);
  return new Promise((resolve) => files.set({ pathDialog: { title, label, value, action: kind === 'save' ? 'Save' : 'Open', resolve } }));
}

/** Ask before discarding unsaved changes; true when it is fine to go on. */
export async function confirmDiscard(what: string): Promise<boolean> {
  await refreshDirty();
  const had = files.get().dirty.any;
  const ok = await askDiscard(what);
  // the user chose to lose the unsaved work: its recovery copy goes too, so it is not offered back at the next start
  if (ok && had) await api('/api/recovery/discard', {}).catch(() => null);
  return ok;
}

export async function ask(msg: string, title: string): Promise<boolean> {
  if (inTauri()) {
    try { return !!(await window.__TAURI_INTERNALS__!.invoke('plugin:dialog|ask', { message: msg, title, kind: 'warning' })); } catch { /* */ }
  }
  return window.confirm(msg);
}

async function askDiscard(what: string): Promise<boolean> {
  const d = files.get().dirty;
  if (!d.any) return true;
  const parts = [d.kinematics ? 'hardpoint or CAD changes' : '', d.simulation ? 'simulation setup changes' : ''].filter(Boolean).join(' and ');
  const msg = `${d.name || 'The design'} has unsaved ${parts}. ${what} anyway and lose them?`;
  return ask(msg, 'Unsaved changes');
}

function savedMessage(out: any) {
  const n = (out.saved ?? []).length;
  const names = (out.saved ?? []).map((p: string) => p.split(/[\\/]/).pop()).join(', ');
  store.set({ message: n ? `Saved ${names}` : 'Nothing to save', error: null });
  files.set({ lastSaved: out.saved ?? [] });
  for (const note of out.notes ?? []) store.set({ message: note });
}

async function reloadAfterSave() {
  // the kinematics model and the simulation setup now describe the saved files
  const { kin } = await import('./kin');
  await kin.reload?.();
  const { simApi } = await import('./sim/simapi');
  await simApi.loadSetup();
}

export async function save(): Promise<void> {
  try {
    const out = await api<any>('/api/save', {});
    savedMessage(out);
    await reloadAfterSave();
  } catch (e: any) {
    // a bundled example or a car without a file of its own: Save as instead
    if (/Save as/.test(e.message)) { store.set({ message: e.message }); await saveAs(); return; }
    store.set({ error: e.message });
  }
  void refreshDirty(); void refreshRecent();
}

export async function saveAs(): Promise<void> {
  const m = store.get().model;
  const base = (m?.name ?? 'car').replace(/[^\w.-]+/g, '_');
  const p = await askPath('Save as', 'Project file (the hardpoint files and the simulation setup are written beside it)', fullPath(`${base}.yaml`), 'save');
  if (!p) return;
  try {
    let out: any;
    try { out = await api<any>('/api/save', { path: p }); }
    catch (e: any) {
      // files of that name already there: replace them only when the user says so
      if (!/^already exist/.test(e.message) || !(await ask(`${e.message}`, 'Save as'))) throw e;
      out = await api<any>('/api/save', { path: p, overwrite: true });
    }
    savedMessage(out);
    await reloadAfterSave();
  } catch (e: any) { if (!/^already exist/.test(e.message)) store.set({ error: e.message }); }
  void refreshDirty(); void refreshRecent();
}

export async function openPath(path: string) {
  if (!(await confirmDiscard('Open another car'))) return;
  const { kin } = await import('./kin');
  files.set({ menu: false });
  await kin.open({ path });
  void refreshRecent();
}

/** Ctrl+S, Ctrl+Shift+S; the prompt when the window closes with unsaved changes. */
export function installFileKeys() {
  window.addEventListener('keydown', (e) => {
    if ((e.ctrlKey || e.metaKey) && (e.key === 's' || e.key === 'S')) {
      e.preventDefault();
      if (e.shiftKey) void saveAs(); else void save();
    }
  });
  window.addEventListener('beforeunload', (e) => {
    if (files.get().dirty.any || pending) { e.preventDefault(); e.returnValue = ''; }
  });
  if (inTauri()) {
    // the shell asks before closing (src-tauri/src/main.rs emits close-requested and waits for confirm_close)
    const T = window.__TAURI_INTERNALS__ as any;
    try {
      const id = T.transformCallback(async () => {
        // answer every request: confirm closes, a refusal tells the shell the page is alive (src-tauri main.rs)
        if (await confirmDiscard('Close suspkin')) await T.invoke('confirm_close');
        else await T.invoke('close_answered').catch(() => null);
      });
      void T.invoke('plugin:event|listen', { event: 'suspkin://close-requested', target: { kind: 'Any' }, handler: id })
        .then(() => T.invoke('close_guard', { on: true })).catch(() => null);
    } catch { /* an older shell closes without asking */ }
  }
  void refreshDirty();
  void refreshRecent();
}
