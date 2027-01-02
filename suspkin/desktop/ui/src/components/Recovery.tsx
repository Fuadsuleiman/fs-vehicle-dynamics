// Crash recovery in the app: unsaved work the engine copied aside (suspkin/app/recovery.py) is offered back on the
// start screen and when its car is opened. Nothing is put back or thrown away without the user saying so.
import { useEffect, useState } from 'preact/hooks';
import { api } from '../api';
import { Icon } from '../icons';
import { kin } from '../kin';
import { store, useStore } from '../store';

export type RecoveryInfo = { id: string; name: string; path: string | null; saved_at: string; what: string[];
  files_present: boolean; files_changed: boolean; cad_assignment_pending: boolean };

/** "30 Dec, 15:42" from the copy's "2026-12-30 15:42:07". */
export function when(saved: string): string {
  const m = /^(\d{4})-(\d{2})-(\d{2}) (\d{2}):(\d{2})/.exec(saved || '');
  if (!m) return saved || '';
  const months = ['Jan', 'Feb', 'Mar', 'Apr', 'May', 'Jun', 'Jul', 'Aug', 'Sep', 'Oct', 'Nov', 'Dec'];
  return `${parseInt(m[3], 10)} ${months[parseInt(m[2], 10) - 1]}, ${m[4]}:${m[5]}`;
}
const listed = (w: string[]) => (w.length > 1 ? `${w.slice(0, -1).join(', ')} and ${w[w.length - 1]}` : w[0] ?? 'changes');

export async function refreshRecoveries() {
  try { store.set({ recoveries: (await api<{ pending: RecoveryInfo[] }>('/api/recovery')).pending ?? [] }); } catch { /* engine down */ }
}

async function discard(id: string) {
  try { store.set({ recoveries: (await api<{ pending: RecoveryInfo[] }>('/api/recovery/discard', { id })).pending ?? [] }); }
  catch (e: any) { store.set({ message: e.message }); }
}

/** On the start screen: the unsaved work of earlier sessions, each with Recover and Discard. */
export function RecoveryCards(p: { disabled?: boolean }) {
  const rows = useStore((s) => s.recoveries);
  const [busy, setBusy] = useState('');
  useEffect(() => { if (!p.disabled) void refreshRecoveries(); }, [p.disabled]);
  if (!rows.length) return null;
  return <section class="recov" aria-labelledby="recov-h" data-testid="recovery-cards">
    <h2 id="recov-h"><Icon name="history" size={16} />Unsaved changes found</h2>
    <p class="muted">suspkin closed without these being saved. Nothing is lost until you discard it.</p>
    {rows.map((r) => <div class="recov-row" data-testid="recovery-row">
      <div class="recov-what">
        <b>{r.name}</b><span class="muted">{when(r.saved_at)}</span>
        <div>{listed(r.what)}</div>
        {!r.files_present && <div class="warnnote small" data-testid="recovery-gone">The car's files are no longer where they were, so this cannot be put back.</div>}
        {r.files_present && r.files_changed && <div class="muted small">The car's files changed since. The changes are put on top of them as they are now.</div>}
      </div>
      <button class="btn primary" data-testid="recovery-recover" disabled={!!busy || p.disabled || !r.files_present}
        onClick={async () => { setBusy(r.id); try { await kin.recover(r.id); } catch (e: any) { store.set({ message: e.message }); } finally { setBusy(''); void refreshRecoveries(); } }}>
        {busy === r.id ? 'Recovering…' : 'Recover'}</button>
      <button class="btn" data-testid="recovery-discard" disabled={!!busy || p.disabled} onClick={() => void discard(r.id)}>Discard</button>
    </div>)}
  </section>;
}

/** When a car is opened that has unsaved work waiting: decide before anything else is changed. */
export function RecoveryDialog() {
  const r = useStore((s) => s.recovery);
  const [busy, setBusy] = useState(false);
  if (!r) return null;
  const done = () => store.set({ recovery: null });
  return <div class="backdrop">
    <div class="dialog recovdlg" role="dialog" aria-modal="true" aria-label="Unsaved changes found" data-testid="recovery-dialog">
      <div class="phead">Unsaved changes found</div>
      <div class="body">
        <p><b>{r.name}</b> was closed on {when(r.saved_at)} with unsaved work: {listed(r.what)}.</p>
        <p class="muted">Recover puts it back on top of the car's files, still unsaved, so you can look before you save.
          Discard removes it for good.</p>
        {r.files_changed && <p class="muted small">The car's files changed since the copy was made.</p>}
      </div>
      <div class="row">
        <button class="btn" data-testid="recovery-dialog-discard" disabled={busy} onClick={async () => { await discard(r.id); done(); }}>Discard</button>
        <button class="btn primary" data-testid="recovery-dialog-recover" disabled={busy} autoFocus
          onClick={async () => { setBusy(true); try { await kin.recover(r.id); } catch (e: any) { store.set({ message: e.message }); } finally { setBusy(false); done(); } }}>
          {busy ? 'Recovering…' : 'Recover'}</button>
      </div>
    </div>
  </div>;
}
