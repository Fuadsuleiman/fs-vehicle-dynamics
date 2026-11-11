// Connection to `python -m suspkin serve`: base URL and token come from the page (injected by the server or the
// Tauri shell) or, in `npm run dev`, from the Vite proxy with the dev token.
declare global { interface Window { SUSPKIN_SERVER?: { base: string; token: string } } }

const conf = window.SUSPKIN_SERVER ?? { base: '', token: (import.meta.env.VITE_SUSPKIN_TOKEN as string | undefined) ?? 'dev' };

export class ApiError extends Error {}

export async function api<T = any>(path: string, body?: unknown): Promise<T> {
  const r = await fetch(conf.base + path, {
    method: body === undefined ? 'GET' : 'POST',
    headers: { 'X-Suspkin-Token': conf.token, 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const j = await r.json().catch(() => ({ error: `HTTP ${r.status}` }));
  if (!r.ok) throw new ApiError(j.error ?? `HTTP ${r.status}`);
  return j as T;
}

export type ServerEvent = { type: 'progress' | 'done'; task: string; fraction?: number; message?: string; ok?: boolean; seconds?: number };

export function events(on: (e: ServerEvent) => void): () => void {
  const es = new EventSource(`${conf.base}/api/events?token=${encodeURIComponent(conf.token)}`);
  es.onmessage = (m) => { try { on(JSON.parse(m.data)); } catch { /* ignore */ } };
  return () => es.close();
}
