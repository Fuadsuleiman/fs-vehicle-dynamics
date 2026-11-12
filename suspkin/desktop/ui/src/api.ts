// Connection to the engine (`python -m suspkin serve`).
//
// Where the address and token come from:
// - the Tauri shell: `window.SUSPKIN_SERVER` (its initialization script) or, while the sidecar starts, the
//   `engine_info` command, polled until it answers;
// - a browser on the server's own page: the launch URL fragment `#token=…` (printed by the server; a fragment is
//   never sent over the network), kept in sessionStorage so a reload works;
// - `npm run dev`: the Vite proxy and the dev token.
declare global {
  interface Window { SUSPKIN_SERVER?: { base: string; token: string }; __TAURI_INTERNALS__?: { invoke: (cmd: string, args?: unknown) => Promise<any>; transformCallback?: (cb: (x: any) => void) => number } }
}

export class ApiError extends Error {}
/** The engine did not answer at all (stopped or crashed). */
export class EngineDown extends Error {}

function fromHash(): string | null {
  const m = /[#&]token=([^&]+)/.exec(location.hash);
  if (m) {
    const t = decodeURIComponent(m[1]);
    try { sessionStorage.setItem('suspkin.token', t); } catch { /* */ }
    history.replaceState(null, '', location.pathname + location.search);
    return t;
  }
  try { return sessionStorage.getItem('suspkin.token'); } catch { return null; }
}

const hashToken = fromHash();
export const inTauri = () => !!window.__TAURI_INTERNALS__;

function conf(): { base: string; token: string } {
  if (window.SUSPKIN_SERVER) return window.SUSPKIN_SERVER;
  return { base: '', token: hashToken ?? ((import.meta.env.VITE_SUSPKIN_TOKEN as string | undefined) ?? 'dev') };
}

/** In Tauri: wait until the sidecar reports its address (or failed). */
export async function waitForEngine(): Promise<void> {
  if (!inTauri() || window.SUSPKIN_SERVER) return;
  for (;;) {
    const info = await window.__TAURI_INTERNALS__!.invoke('engine_info');
    if (info?.port) { window.SUSPKIN_SERVER = { base: `http://127.0.0.1:${info.port}`, token: info.token }; return; }
    if (info?.stopped) throw new EngineDown(info.stopped);
    await new Promise((r) => setTimeout(r, 300));
  }
}

/** Restart the engine: the Tauri shell respawns the sidecar; a browser can only reconnect to a running server. */
export async function restartEngine(): Promise<void> {
  if (inTauri()) {
    window.SUSPKIN_SERVER = undefined;
    await window.__TAURI_INTERNALS__!.invoke('restart_engine');
    await waitForEngine();
  }
  await api('/api/health');
}

const downListeners = new Set<() => void>();
export function onEngineDown(l: () => void) { downListeners.add(l); }

const postListeners = new Set<(path: string) => void>();
/** Called after every successful POST (the file state follows the edits). */
export function onApiPost(l: (path: string) => void) { postListeners.add(l); }

export async function api<T = any>(path: string, body?: unknown): Promise<T> {
  // in the desktop shell the engine's address is only known once the sidecar has started: a call made before that
  // (module start-up) went to the page's own origin, got index.html with HTTP 200 and returned an object without
  // the expected fields, which broke the File menu on Windows. Every call waits for the address.
  if (inTauri() && !window.SUSPKIN_SERVER) await waitForEngine();
  const c = conf();
  let r: Response;
  try {
    r = await fetch(c.base + path, {
      method: body === undefined ? 'GET' : 'POST',
      headers: { 'X-Suspkin-Token': c.token, 'Content-Type': 'application/json' },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
  } catch {
    downListeners.forEach((l) => l());
    throw new EngineDown('Engine stopped');
  }
  const raw = await r.json().catch(() => undefined);
  if (raw === undefined) throw new ApiError(`The engine answered HTTP ${r.status} without JSON (${path})`);
  const j = raw;
  if (!r.ok) throw new ApiError(j.error ?? `The engine answered HTTP ${r.status}`);
  if (body !== undefined) postListeners.forEach((l) => { try { l(path); } catch { /* */ } });
  return j as T;
}

export type ServerEvent = { type: 'progress' | 'done'; task: string; fraction?: number; message?: string; ok?: boolean; seconds?: number };

let es: EventSource | null = null;
let onEvent: ((e: ServerEvent) => void) | null = null;
/** Progress stream; call again after a restart to reconnect. */
export function events(on?: (e: ServerEvent) => void): void {
  if (on) onEvent = on;
  es?.close();
  const c = conf();
  es = new EventSource(`${c.base}/api/events?token=${encodeURIComponent(c.token)}`);
  es.onmessage = (m) => { try { onEvent?.(JSON.parse(m.data)); } catch { /* ignore */ } };
  // the stream drops when the engine stops: confirm with a health call (a failed fetch raises the engine-down state)
  es.onerror = () => { api('/api/health').catch(() => null); };
}

/** In Tauri: notice a sidecar that exited even when the page is idle. */
export function watchEngine(onStop: (why: string) => void): void {
  if (!inTauri()) return;
  setInterval(async () => {
    const info = await window.__TAURI_INTERNALS__!.invoke('engine_info').catch(() => null);
    if (info?.stopped) { window.SUSPKIN_SERVER = undefined; onStop(info.stopped); }
  }, 2000);
}
