// Drives the INSTALLED Windows app (WebView2, remote debugging on :9222) like a user: waits for the page, opens the
// File menu, visits every tab, and reports console errors, failed requests, what was clickable and small JPEG
// screenshots as GitHub annotations (::notice / ::warning / ::error), so a run's result can be read from the API.
import { chromium } from 'playwright-core';

const esc = (s) => String(s).replace(/%/g, '%25').replace(/\r/g, '').replace(/\n/g, '%0A');
const note = (lvl, title, msg) => console.log(`::${lvl} title=${title}::${esc(msg).slice(0, 60000)}`);
const log = [];
let shots = 0;

async function shot(page, name) {
  if (shots >= 9) return;
  try {
    const b = await page.screenshot({ type: 'jpeg', quality: 30, scale: 'css' });
    shots++;
    note('notice', `screenshot ${name}`, 'data:image/jpeg;base64,' + b.toString('base64'));
  } catch (e) { log.push(`screenshot ${name} failed: ${e}`); }
}

let browser;
for (let i = 0; i < 90 && !browser; i++) {
  try { browser = await chromium.connectOverCDP('http://127.0.0.1:9222'); } catch { await new Promise((r) => setTimeout(r, 1000)); }
}
if (!browser) { note('error', 'UI smoke', 'could not attach to the app window over CDP'); process.exit(1); }
const ctx = browser.contexts()[0];
let page = ctx.pages()[0];
for (let i = 0; i < 30 && !page; i++) { await new Promise((r) => setTimeout(r, 1000)); page = ctx.pages()[0]; }
const errors = [];
page.on('console', (m) => { if (['error', 'warning'].includes(m.type())) errors.push(`console.${m.type()}: ${m.text()}`); });
page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
page.on('requestfailed', (r) => errors.push(`requestfailed: ${r.url()} ${r.failure()?.errorText}`));
page.on('response', (r) => { if (r.status() >= 400) errors.push(`HTTP ${r.status()}: ${r.url()}`); });
const cdp = await ctx.newCDPSession(page);
await cdp.send('Emulation.setDeviceMetricsOverride', { width: 1100, height: 690, deviceScaleFactor: 1, mobile: false });
log.push(`url: ${page.url()}`);
await page.waitForTimeout(15000);                     // engine start (onefile sidecar unpacks) and first data
await shot(page, 'after start');
// what does the window think it is talking to?
log.push('engine: ' + await page.evaluate(() => JSON.stringify(window.SUSPKIN_SERVER ? { base: window.SUSPKIN_SERVER.base } : null)));
log.push('body text: ' + (await page.evaluate(() => document.body.innerText)).slice(0, 1500));
// is anything covering the page? the element at a few points
log.push('elements at points: ' + JSON.stringify(await page.evaluate(() => [[60, 15], [300, 60], [550, 350], [1000, 600]].map(([x, y]) => {
  const e = document.elementFromPoint(x, y); return e ? `${x},${y}: ${e.tagName}.${e.className}` : `${x},${y}: none`;
}))));
async function tryClick(label, sel) {
  try {
    await page.locator(sel).first().click({ timeout: 5000 });
    await page.waitForTimeout(1500);
    log.push(`clicked ${label}: ok`);
    return true;
  } catch (e) { log.push(`clicked ${label}: FAILED ${String(e).split('\n')[0]}`); return false; }
}
if (await tryClick('File', '[data-testid="file-menu"]')) {
  await shot(page, 'file menu');
  log.push('file menu text: ' + (await page.evaluate(() => document.querySelector('.filemenu')?.innerText ?? 'no .filemenu')).slice(0, 600));
  await page.keyboard.press('Escape');
}
const tabs = await page.evaluate(() => [...document.querySelectorAll('[role="tab"]')].map((t) => t.textContent.trim()).filter(Boolean));
log.push('tabs: ' + JSON.stringify(tabs));
for (const t of tabs.slice(0, 8)) {
  if (t === 'File') continue;
  if (await tryClick(`tab ${t}`, `[role="tab"]:has-text("${t}")`)) await shot(page, `tab ${t}`);
}
note(errors.length ? 'error' : 'notice', 'UI smoke errors', errors.length ? errors.slice(0, 80).join('\n') : 'none');
note('notice', 'UI smoke log', log.join('\n'));
await browser.close().catch(() => {});
