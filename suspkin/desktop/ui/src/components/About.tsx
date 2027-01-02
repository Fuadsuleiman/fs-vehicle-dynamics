// About suspkin (versions, where the app keeps its own files, the check for a newer version), Report a problem (one
// zip written on this computer: logs and versions, the car's files only when ticked, never a tyre or CAD file), and
// the list of keys. The engine does the work (suspkin/app/logs.py, suspkin/app/update.py).
import { useEffect, useState } from 'preact/hooks';
import { api } from '../api';
import { askPath, fullPath } from '../files';
import { Icon } from '../icons';
import { persist, store, useStore } from '../store';

declare const __APP_VERSION__: string;
export const APP_VERSION: string = typeof __APP_VERSION__ === 'string' ? __APP_VERSION__ : '0.0.0';

export type Update = { checked: boolean; current: string; latest?: string | null; newer?: boolean; url?: string; page: string; when?: string; published?: string; reason?: string };
type AboutInfo = { versions: Record<string, any>; log_dir: string; recovery_dir: string; logging: boolean };

const autoOn = () => { try { return JSON.parse(localStorage.getItem('suspkin.updateCheck') ?? '"on"') !== 'off'; } catch { return true; } };

/** Ask whether a newer version is released; ``force`` asks now, otherwise the engine asks at most once a day. */
export async function checkUpdate(force = false): Promise<Update | null> {
  try {
    const u = await api<Update>('/api/update', { current: APP_VERSION, force });
    store.set({ update: u });
    return u;
  } catch { return null; }
}
/** At start, unless switched off in About: one quiet question, no message unless there is a newer version. */
export function checkUpdateAtStart() { if (autoOn()) void checkUpdate(false); }

async function copy(text: string) {
  try { await navigator.clipboard.writeText(text); store.set({ message: 'Copied' }); } catch { store.set({ message: text }); }
}

function Folder(p: { label: string; path: string; which: string }) {
  return <div class="ab-row"><span class="ab-k">{p.label}</span><span class="ab-v num" title={p.path}>{p.path}</span>
    <button class="btn" data-testid={`about-show-${p.which}`} onClick={async () => {
      const r = await api<{ opened: boolean; path: string }>('/api/show_folder', { which: p.which }).catch(() => null);
      if (!r?.opened) void copy(p.path);
    }}>Show</button></div>;
}

export function AboutDialog() {
  const open = useStore((s) => s.aboutDialog);
  const upd = useStore((s) => s.update);
  const [info, setInfo] = useState<AboutInfo | null>(null);
  // the engine is asked when the box opens: "not answering" is said only once it did not answer
  const [asked, setAsked] = useState(false);
  const [busy, setBusy] = useState(false);
  const [auto, setAuto] = useState(autoOn());
  useEffect(() => {
    if (!open) return;
    setAsked(false);
    void api<AboutInfo>('/api/about').then(setInfo).catch(() => setInfo(null)).finally(() => setAsked(true));
  }, [open]);
  if (!open) return null;
  const close = () => store.set({ aboutDialog: false });
  const v = info?.versions ?? {};
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) close(); }}>
    <div class="dialog aboutdlg" role="dialog" aria-modal="true" aria-label="About suspkin" data-testid="about-dialog" onKeyDown={(e) => { if (e.key === 'Escape') close(); }}>
      <div class="phead">About suspkin<button class="iconbtn" aria-label="Close" autoFocus onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <div class="ab-top">
          <svg width="40" height="40" viewBox="0 0 16 16" aria-hidden="true"><rect x="1" y="1" width="14" height="14" rx="3" fill="var(--accent)" /><path d="M4 11.5L8 4.5L12 11.5" fill="none" stroke="var(--on-accent)" stroke-width="1.5" /></svg>
          <div><div class="ab-name">suspkin</div>
            <div class="muted">Suspension kinematics, setup checks and vehicle dynamics from your car's hardpoints.</div></div>
        </div>
        <div class="ab-row"><span class="ab-k">Desktop app</span><span class="ab-v num" data-testid="about-app-version">{APP_VERSION}</span></div>
        <div class="ab-row"><span class="ab-k">Engine</span><span class="ab-v num" data-testid="about-engine-version">{v.engine ?? (asked ? 'not answering' : '')}</span></div>
        <div class="ab-row"><span class="ab-k">Runs on</span><span class="ab-v">{v.platform ? `${v.platform}, Python ${v.python}` : ''}</span></div>
        <div class="ab-sep" />
        <div class="ab-row"><span class="ab-k">Newer version</span>
          <span class="ab-v" data-testid="about-update">{busy ? 'Asking…'
            : !upd ? 'Not checked yet'
              : !upd.checked ? `Not checked: ${upd.reason ?? 'no answer'}`
                : upd.newer ? <><b>{upd.latest}</b> is released{upd.published ? ` (${upd.published})` : ''}. You have {upd.current}.</>
                  : upd.latest ? `You have the newest version (${upd.latest}${upd.when ? `, checked ${upd.when}` : ''}).` : 'No release is published yet.'}</span>
          <button class="btn" data-testid="about-check" disabled={busy} onClick={async () => { setBusy(true); await checkUpdate(true); setBusy(false); }}>Check now</button></div>
        {upd?.checked && upd.newer && <div class="ab-row"><span class="ab-k">Download</span><span class="ab-v num" title={upd.url}>{upd.url}</span>
          <button class="btn" data-testid="about-copy-link" onClick={() => void copy(upd.url ?? upd.page)}>Copy link</button></div>}
        <label class="ab-check"><input type="checkbox" checked={auto} data-testid="about-auto-update"
          onChange={(e) => { const on = (e.target as HTMLInputElement).checked; setAuto(on); persist('updateCheck', on ? 'on' : 'off'); }} />
          Ask once a day at start whether a newer version is released. The question goes to the project's release page and says nothing about you or your car.</label>
        <div class="ab-sep" />
        {info && <Folder label="Log files" path={info.log_dir} which="logs" />}
        {info && <Folder label="Recovery copies" path={info.recovery_dir} which="recovery" />}
        {info && !info.logging && <div class="muted small">This engine was started without a log file.</div>}
      </div>
      <div class="row">
        <button class="btn" data-testid="about-keys" onClick={() => store.set({ aboutDialog: false, keysDialog: true })}><Icon name="keyboard" size={14} />Keys</button>
        <button class="btn" data-testid="about-report" onClick={() => store.set({ aboutDialog: false, problemDialog: true })}><Icon name="bug" size={14} />Report a problem</button>
        <span class="grow" /><button class="btn primary" onClick={close}>Close</button>
      </div>
    </div>
  </div>;
}

export function ProblemDialog() {
  const open = useStore((s) => s.problemDialog);
  const has = useStore((s) => !!s.model);
  const [note, setNote] = useState('');
  const [car, setCar] = useState(false);
  const [busy, setBusy] = useState(false);
  const [done, setDone] = useState<{ path: string; files: string[] } | null>(null);
  const [err, setErr] = useState('');
  useEffect(() => { if (open) { setDone(null); setErr(''); } }, [open]);
  if (!open) return null;
  const close = () => store.set({ problemDialog: false });
  const write = async () => {
    const stamp = new Date().toISOString().slice(0, 16).replace(/[-:T]/g, '');
    const path = await askPath('Save the problem report', 'Report file (.zip)', fullPath(`suspkin-report-${stamp}.zip`), 'save', [{ name: 'Zip', extensions: ['zip'] }]);
    if (!path) return;
    setBusy(true); setErr('');
    try {
      const s = store.get();
      setDone(await api('/api/problem_report', { path, note, include_car: car && has,
        page: { app: APP_VERSION, tab: s.tab, bottom: s.bottom, theme: s.theme, window: `${window.innerWidth}x${window.innerHeight}`, message: s.message ?? '' } }));
    } catch (e: any) { setErr(e.message); } finally { setBusy(false); }
  };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) close(); }}>
    <div class="dialog aboutdlg" role="dialog" aria-modal="true" aria-label="Report a problem" data-testid="problem-dialog" onKeyDown={(e) => { if (e.key === 'Escape') close(); }}>
      <div class="phead">Report a problem<button class="iconbtn" aria-label="Close" onClick={close}><Icon name="x" size={14} /></button></div>
      {!done ? <div class="body">
        <p>This writes one zip file on this computer. Nothing is sent: you pass the file on yourself.</p>
        <p class="muted">Inside: the engine's log files, the program versions and a short summary of the open car. Never inside: tyre files, CAD files, spreadsheets.</p>
        <label class="ab-stack">What were you doing when it went wrong?
          <textarea class="field" rows={4} value={note} data-testid="problem-note" autoFocus placeholder="For example: I changed the front spring in the Setup lab and pressed Run."
            onInput={(e) => setNote((e.target as HTMLTextAreaElement).value)} /></label>
        <label class="ab-check"><input type="checkbox" checked={car && has} disabled={!has} data-testid="problem-car" onChange={(e) => setCar((e.target as HTMLInputElement).checked)} />
          Also put in the car's own files (project, hardpoints, simulation setup). They hold your hardpoint coordinates.</label>
        {err && <div class="err" role="alert">{err}</div>}
      </div> : <div class="body" data-testid="problem-done">
        <p><b>The report is written.</b></p>
        <div class="ab-row"><span class="ab-v num" title={done.path}>{done.path}</span><button class="btn" onClick={() => void copy(done.path)}>Copy path</button></div>
        <p class="muted">It holds {done.files.length} files: {done.files.slice(0, 8).join(', ')}{done.files.length > 8 ? ' and more' : ''}.</p>
      </div>}
      <div class="row"><span class="grow" />
        <button class="btn" onClick={close}>{done ? 'Close' : 'Cancel'}</button>
        {!done && <button class="btn primary" data-testid="problem-write" disabled={busy} onClick={() => void write()}>{busy ? 'Writing…' : 'Write the report…'}</button>}
      </div>
    </div>
  </div>;
}

const KEYS: [string, [string, string][]][] = [
  ['Everywhere', [['Ctrl+K', 'Find a number, a panel or a command'], ['Ctrl+S', 'Save'], ['Ctrl+Shift+S', 'Save as'], ['Ctrl+Z', 'Undo'], ['Ctrl+Y', 'Redo'],
    ['F1', 'Guided tour'], ['Esc', 'Close the dialog, the menu or the list on top']]],
  ['Kinematics view', [['F', 'Fit the car in the view'], ['Drag', 'Orbit'], ['Right drag', 'Pan'], ['Wheel', 'Zoom'], ['Click a point', 'Select it; drag its arrows to move it']]],
  ['Simulation replay', [['Space', 'Play and pause'], ['Left, Right', 'One frame back or on (ten with Shift)'], ['Home', 'Back to the start'],
    ['F', 'Show or hide the wheel forces'], ['1 to 4', 'Camera: whole track, follow, chase, from above']]],
  ['Menus and lists', [['Up, Down', 'Move'], ['Enter', 'Choose'], ['Home, End', 'First and last']]],
];

export function KeysDialog() {
  const open = useStore((s) => s.keysDialog);
  if (!open) return null;
  const close = () => store.set({ keysDialog: false });
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) close(); }}>
    <div class="dialog keysdlg" role="dialog" aria-modal="true" aria-label="Keys" data-testid="keys-dialog" onKeyDown={(e) => { if (e.key === 'Escape') close(); }}>
      <div class="phead">Keys<button class="iconbtn" aria-label="Close" autoFocus onClick={close}><Icon name="x" size={14} /></button></div>
      <div class="body keys-body">
        {KEYS.map(([group, rows]) => <section><h3>{group}</h3>
          <table><tbody>{rows.map(([k, what]) => <tr><th><kbd>{k}</kbd></th><td>{what}</td></tr>)}</tbody></table></section>)}
      </div>
      <div class="row"><span class="grow" /><button class="btn primary" onClick={close}>Close</button></div>
    </div>
  </div>;
}

/** Errors the page itself catches go to the engine's log, so a report holds them (a few per session at most). */
export function installPageErrorLog() {
  let sent = 0;
  const send = (message: string, where: string, stack: string) => {
    if (sent++ >= 20 || !message) return;
    void api('/api/log', { message, where, stack }).catch(() => null);
  };
  window.addEventListener('error', (e) => send(String(e.message), `${e.filename?.split('/').pop() ?? ''}:${e.lineno ?? ''}`, String(e.error?.stack ?? '')));
  window.addEventListener('unhandledrejection', (e) => {
    const r: any = e.reason;
    // a refused request is the engine's own answer and already in its log
    if (r?.name === 'EngineDown' || r?.status) return;
    send(`Unhandled promise rejection: ${r?.message ?? String(r)}`, '', String(r?.stack ?? ''));
  });
}
