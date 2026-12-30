// What a failed test saw, printed into the test log: the page's calls to the engine with their times, the calls
// still without an answer, the page's own state, whether the engine still answers, and the end of the engine's log.
// A failure that happens only on the CI runner cannot be looked at any other way.
import type { Page, TestInfo } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
type Rec = { t0: number; ev: string[]; open: Map<object, { what: string; at: number }> };
const recs = new WeakMap<Page, Rec>();

/** Start recording (in beforeEach). */
export function watch(page: Page): void {
  const r: Rec = { t0: Date.now(), ev: [], open: new Map() };
  recs.set(page, r);
  const at = () => `${String(Date.now() - r.t0).padStart(7)} ms`;
  const short = (u: string) => u.replace(/^https?:\/\/[^/]+/, '').slice(0, 90);
  page.on('request', (q) => { if (!q.url().includes('/api/')) return; r.open.set(q, { what: `${q.method()} ${short(q.url())}`, at: Date.now() }); r.ev.push(`${at()} > ${q.method()} ${short(q.url())}`); });
  page.on('response', (p) => { if (!p.url().includes('/api/')) return; const o = r.open.get(p.request()); r.open.delete(p.request());
    r.ev.push(`${at()} < ${p.status()} ${short(p.url())}${o ? ` (${Date.now() - o.at} ms)` : ''}`); });
  page.on('requestfailed', (q) => { if (!q.url().includes('/api/')) return; r.open.delete(q); r.ev.push(`${at()} x ${q.method()} ${short(q.url())}: ${q.failure()?.errorText ?? 'failed'}`); });
  page.on('console', (m) => { if (m.type() === 'error' || m.type() === 'warning') r.ev.push(`${at()} console ${m.type()}: ${m.text().slice(0, 200)}`); });
  page.on('pageerror', (e) => r.ev.push(`${at()} page error: ${e.message.slice(0, 200)}`));
}

const within = <T>(p: Promise<T>, ms: number, otherwise: T): Promise<T> => Promise.race([p, new Promise<T>((res) => setTimeout(() => res(otherwise), ms))]);

/** Print what the failed test saw (in afterEach; does nothing after a pass). */
export async function report(page: Page, info: TestInfo): Promise<void> {
  if (info.status === info.expectedStatus) return;
  const r = recs.get(page);
  const out: string[] = [`==== what the failed test saw: ${info.title} (${info.status}${info.retry ? ', retry ' + info.retry : ''}) ====`];
  if (r) {
    out.push(`calls to the engine without an answer: ${r.open.size ? [...r.open.values()].map((o) => `${o.what} (asked ${Date.now() - o.at} ms ago)`).join('; ') : 'none'}`);
    out.push(`the last ${Math.min(r.ev.length, 70)} of ${r.ev.length} events:`, ...r.ev.slice(-70).map((l) => '  ' + l));
  }
  const state = await within(page.evaluate(() => {
    const w = window as any;
    const s = w.__sim?.get?.() ?? {}, k = w.__store?.get?.() ?? {};
    const a = document.activeElement as any;
    return {
      sim: { error: s.error, job: s.job, track: s.track && { ...s.track, xy: s.track.xy?.length }, drawing: s.drawing?.length, trackGeo: s.trackGeo && { kind: s.trackGeo.kind, name: s.trackGeo.name },
        setup: s.setup?.name, runs: s.runs?.length, playing: s.playing },
      app: { tab: k.tab, model: k.model && `${k.model.name} generation ${k.model.generation}`, progress: k.progress, message: k.message, error: k.error, engineDown: k.engineDown,
        dialogs: Object.keys(k).filter((x) => /Dialog$/.test(x) && k[x]) },
      focus: a ? `${a.tagName} ${a.getAttribute?.('data-testid') ?? ''} value=${JSON.stringify(a.value ?? null)}` : null,
      shown: [...document.querySelectorAll('.err, [role="alert"], [role="dialog"]')].map((e) => (e.textContent ?? '').replace(/\s+/g, ' ').slice(0, 160)),
    };
  }).catch((e) => `the page did not answer: ${String(e).split('\n')[0]}`), 8000, 'the page did not answer in 8 s' as any);
  out.push('the page: ' + JSON.stringify(state));
  const ask = (p: string) => within(page.evaluate(async (u) => {
    const t = performance.now();
    try { const q = await fetch(u, { headers: { 'X-Suspkin-Token': 'e2e' } }); return `${q.status} in ${Math.round(performance.now() - t)} ms`; } catch (e) { return `failed: ${e}`; }
  }, p).catch((e) => String(e).split('\n')[0]), 6000, 'no answer in 6 s');
  out.push(`the engine now: GET /api/about ${await ask('/api/about')}; GET /api/sim/setup ${await ask('/api/sim/setup')}`);
  try {
    const root = path.join(__dirname, '..', 'test-results');
    const logs = fs.readdirSync(root).filter((d) => d.startsWith('logs-')).map((d) => path.join(root, d, 'engine.log')).filter((f) => fs.existsSync(f))
      .sort((a, b) => fs.statSync(b).mtimeMs - fs.statSync(a).mtimeMs);
    if (logs[0]) out.push(`the end of the engine's log (${path.basename(path.dirname(logs[0]))}):`, ...fs.readFileSync(logs[0], 'utf-8').trimEnd().split('\n').slice(-45).map((l) => '  ' + l.slice(0, 260)));
  } catch (e) { out.push(`the engine's log could not be read: ${e}`); }
  console.log(out.join('\n'));
}
