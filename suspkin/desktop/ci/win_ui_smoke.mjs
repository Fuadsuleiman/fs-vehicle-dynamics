// Drives the INSTALLED Windows app (WebView2, remote debugging on :9222) like a user: waits for the page, opens the
// File menu, visits every tab, and reports console errors, failed requests, what was clickable and small JPEG
// screenshots as GitHub annotations (::notice / ::warning / ::error), so a run's result can be read from the API.
import { chromium } from 'playwright-core';

const esc = (s) => String(s).replace(/%/g, '%25').replace(/\r/g, '').replace(/\n/g, '%0A');
const note = (lvl, title, msg) => console.log(`::${lvl} title=${title}::${esc(msg).slice(0, 60000)}`);
const log = [];
const failures = [];
let shots = 0;

async function shot(page, name) {               // annotations hold 4 KB: a text snapshot instead of an image
  try {
    const t = await page.evaluate(() => {
      const dlg = [...document.querySelectorAll('.backdrop, [role="dialog"], .filemenu')].map((d) => d.className + ': ' + d.innerText.replace(/\s+/g, ' ').slice(0, 200));
      return { dialogs: dlg, active: document.querySelector('[role="tab"][aria-selected="true"]')?.textContent, status: document.querySelector('.statusbar, .status')?.innerText?.slice(0, 200) };
    });
    log.push(`snapshot ${name}: ${JSON.stringify(t)}`);
  } catch (e) { log.push(`snapshot ${name} failed: ${e}`); }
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
const stacks = [];
page.on('pageerror', (e) => { errors.push(`pageerror: ${e.message}`); stacks.push(e.stack || ''); });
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
if (!(await page.locator('[data-testid="start-screen"]').count())) failures.push('no start screen at launch');
// the start screen: open the generic example like a user would
if (await tryClick('example generic FS car', '[data-testid="example-generic_fs_car"]')) {
  await page.waitForTimeout(8000);
  await shot(page, 'after opening the example');
}
// the guided tour from F1
await page.keyboard.press('F1');
await page.waitForTimeout(2000);
const tourText = await page.evaluate(() => document.querySelector('[data-testid="tour-card"]')?.innerText ?? null);
log.push('tour: ' + String(tourText).slice(0, 300));
if (!tourText) failures.push('F1 did not open the guided tour');
await page.keyboard.press('Escape');
await page.waitForTimeout(800);
if (await tryClick('File', '[data-testid="file-menu"]')) {
  await shot(page, 'file menu');
  const fm = await page.evaluate(() => document.querySelector('.filemenu')?.innerText ?? null);
  log.push('file menu text: ' + String(fm).slice(0, 600));
  if (!fm) failures.push('the File menu did not open');
  await page.keyboard.press('Escape');
}
const tabs = await page.evaluate(() => [...document.querySelectorAll('[role="tab"]')].map((t) => t.textContent.trim()).filter(Boolean));
log.push('tabs: ' + JSON.stringify(tabs));
for (const t of tabs.slice(0, 8)) {
  if (t === 'File') continue;
  if (await tryClick(`tab ${t}`, `[role="tab"]:has-text("${t}")`)) {
    await shot(page, `tab ${t}`);
    if (['Kinematics', 'Checks', 'Simulation'].includes(t)) {
      const active = await page.evaluate(() => document.querySelector('.tabs [role="tab"][aria-selected="true"], [role="tab"][aria-selected="true"]')?.textContent?.trim());
      if (active !== t) failures.push(`clicking the ${t} tab left ${active} selected`);
    }
  } else failures.push(`could not click ${t}`);
}
// the minified source around each page error's top frames (annotations cannot carry a source map)
for (const st of stacks.slice(0, 3)) {
  const frames = [...st.matchAll(/(https?:\/\/[^\s)]+?):(\d+):(\d+)/g)].slice(0, 4);
  const out = [st.split('\n').slice(0, 6).join('\n')];
  for (const [, url, line, col] of frames) {
    try {
      const src = await page.evaluate(async (u) => (await fetch(u)).text(), url);
      const l = src.split('\n')[Number(line) - 1] ?? '';
      out.push(`--- ${url.split('/').pop()}:${line}:${col}\n` + l.slice(Math.max(0, Number(col) - 350), Number(col) + 150));
    } catch (e) { out.push(`could not fetch ${url}: ${e}`); }
  }
  note('warning', 'page error source', out.join('\n').slice(0, 4000));
}
note(errors.length ? 'error' : 'notice', 'UI smoke errors', errors.length ? errors.slice(0, 80).join('\n') : 'none');
for (let k = 0; k < log.length; k += 12) note('notice', `UI smoke log ${k / 12 + 1}`, log.slice(k, k + 12).join('\n'));
// a simulation run from the Simulation tab, like a user: the job must finish and the UI must say so
try {
  await page.locator('[role="tab"]:has-text("Simulation")').first().click({ timeout: 5000 });
  await page.waitForTimeout(3000);
  await page.getByTestId('sim-run').click({ timeout: 10000 });
  let jobs = null;
  for (let i = 0; i < 60; i++) {
    await page.waitForTimeout(4000);
    jobs = await page.evaluate(async () => {
      const c = window.SUSPKIN_SERVER;
      const r = await fetch(`${c.base}/api/sim/jobs`, { headers: { 'X-Suspkin-Token': c.token } });
      return (await r.json()).jobs.map((j) => ({ state: j.state, fraction: j.fraction, message: j.message, error: j.error }));
    }).catch((e) => [{ state: 'fetch failed', error: String(e) }]);
    if (i % 5 === 0) log.push(`sim jobs at ${4 * (i + 1)} s: ${JSON.stringify(jobs)}`);
    if (jobs.length && jobs.every((j) => j.state !== 'running' && j.state !== 'queued')) break;
  }
  log.push(`sim jobs final: ${JSON.stringify(jobs)}`);
  await page.waitForTimeout(2000);
  const ui = await page.evaluate(() => document.querySelector('[data-testid="sim-run"]')?.parentElement?.innerText ?? '');
  log.push(`sim run area: ${ui.replace(/\s+/g, ' ').slice(0, 200)}`);
  if (!jobs?.length || jobs.some((j) => j.state !== 'done')) failures.push(`the simulation run did not finish: ${JSON.stringify(jobs).slice(0, 400)}`);
} catch (e) { failures.push(`could not start a simulation run: ${String(e).split('\n')[0]}`); }
// the replay of that run carries the wheel forces: the card's numbers and the arrows drawn on the car
try {
  await page.getByTestId('sim-wheel-forces').waitFor({ timeout: 60000 });
  await page.evaluate(() => { const s = window.__sim.get(); const T = s.replay.t; window.__replay.setT(T[Math.floor(T.length / 2)]); });
  await page.waitForTimeout(1500);
  const card = (await page.getByTestId('sim-wheel-forces').innerText()).replace(/\s+/g, ' ');
  const drawn = await page.evaluate(() => window.__replayView.forceArrows().map((a) => +a.load.toFixed(3)));
  log.push('NEW wheel forces: ' + card.slice(0, 170) + ' | load arrows (m): ' + JSON.stringify(drawn));
  if (!/FL \d+ N/.test(card) || !/RR \d+ N/.test(card)) failures.push(`Wheel forces: no loads in the card: "${card.slice(0, 160)}"`);
  if (drawn.length !== 4 || drawn.some((x) => !(x > 0))) failures.push(`Wheel forces: a wheel has no load arrow: ${JSON.stringify(drawn)}`);
} catch (e) { failures.push(`Wheel forces on the replay: ${String(e).split('\n')[0]}`); }
// 0.4.0 in the frozen app: the Car numbers table, the links' safety factors and the Setup lab on the full model
try {
  // Find anything takes the words for a value to the panel that holds it
  await page.getByTestId('find-anything').click({ timeout: 10000 });
  await page.getByTestId('palette-input').fill('roll stiffness');
  const hit = (await page.getByTestId('palette-item').first().innerText({ timeout: 5000 })).replace(/\s+/g, ' ');
  await page.getByTestId('palette-input').press('Enter');
  await page.getByTestId('numbers-panel').waitFor({ timeout: 120000 });
  log.push('NEW find anything: "roll stiffness" gives ' + hit);
  if (!/Car numbers/.test(hit)) failures.push(`Find anything: "roll stiffness" gave "${hit}"`);
  await page.locator('[role="tab"]:has-text("Kinematics")').first().click({ timeout: 5000 });
  await page.waitForTimeout(1000);
  await page.getByTestId('bottom-numbers').click({ timeout: 10000 });
  await page.getByTestId('numbers-panel').waitFor({ timeout: 120000 });
  const numbers = (await page.getByTestId('numbers-panel').innerText()).replace(/\s+/g, ' ');
  log.push('NEW car numbers: ' + numbers.slice(0, 160));
  if (!/Roll gradient/.test(numbers) || !/Turning radius/.test(numbers)) failures.push('Car numbers: the roll gradient or the turning radius row is missing');
  await page.getByTestId('bottom-forces').click({ timeout: 10000 });
  await page.getByTestId('forces-strength').click({ timeout: 10000 });
  await page.getByTestId('strength-table').waitFor({ timeout: 120000 });
  const links = await page.getByTestId('strength-table').locator('tbody tr').count();
  log.push(`NEW safety factors: ${links} links, first row: ` + (await page.getByTestId('strength-table').locator('tbody tr').first().innerText()).replace(/\s+/g, ' ').slice(0, 120));
  if (links !== 12) failures.push(`Safety factors: ${links} links in the table, 12 expected`);
  await page.getByTestId('tab-lab').click({ timeout: 5000 });
  await page.getByTestId('lab-kpis').waitFor({ timeout: 300000 });
  const kpis = (await page.getByTestId('lab-kpis').innerText()).replace(/\s+/g, ' ');
  log.push('NEW setup lab: ' + kpis.slice(0, 220));
  if (!/Maximum lateral acceleration \(g\) \d\.\d+/.test(kpis)) failures.push(`Setup lab: no cornering limit in the table: "${kpis.slice(0, 200)}"`);
} catch (e) { failures.push(`0.4.0 tabs (Car numbers, Setup lab): ${String(e).split('\n')[0]}`); }
note('notice', 'UI smoke 0.4.0 tabs', log.filter((l) => l.startsWith('NEW')).join('\n') || 'no log');
// 0.5.0 in the frozen app: the versions in About, and that the bundle carries the published tyre, the real courses
// and the handling manoeuvres (a file left out of the frozen engine shows here and nowhere else)
try {
  const have = await page.evaluate(() => {
    const s = window.__sim.get().setup;
    return { tyres: (s?.tyres ?? []).map((t) => t.name + (t.published ? ' (published)' : '')),
      courses: (s?.courses ?? []).map((c) => c.name + (c.real ? ' (real)' : '')),
      manoeuvres: (s?.tracks ?? []).filter((t) => t.group).map((t) => t.kind) };
  });
  log.push('V5 bundle: ' + JSON.stringify(have));
  if (!have.tyres.some((t) => /harsh_shyrokau.*published/.test(t))) failures.push(`0.5.0: the published tyre is not in the bundle: ${JSON.stringify(have.tyres)}`);
  if (have.courses.filter((c) => /real/.test(c)).length !== 3) failures.push(`0.5.0: three real courses expected in the bundle: ${JSON.stringify(have.courses)}`);
  if (have.manoeuvres.length !== 5) failures.push(`0.5.0: five handling manoeuvres expected in the track list: ${JSON.stringify(have.manoeuvres)}`);
  await page.getByTestId('find-anything').click({ timeout: 10000 });
  await page.getByTestId('palette-input').fill('About suspkin');
  await page.getByTestId('palette-input').press('Enter');
  await page.getByTestId('about-dialog').waitFor({ timeout: 20000 });
  const appV = (await page.getByTestId('about-app-version').innerText()).trim();
  // the engine's version is asked of the engine when the box opens: wait for the answer
  await page.waitForFunction(() => /^\d+\.\d+\.\d+$/.test((document.querySelector('[data-testid="about-engine-version"]')?.textContent ?? '').trim()), null, { timeout: 20000 }).catch(() => null);
  const engV = (await page.getByTestId('about-engine-version').innerText()).trim();
  log.push(`V5 about: desktop app ${appV}, engine ${engV}`);
  if (!/^\d+\.\d+\.\d+$/.test(appV) || !/^\d+\.\d+\.\d+$/.test(engV)) failures.push(`About: versions not shown: app "${appV}", engine "${engV}"`);
  await page.keyboard.press('Escape');
  await page.getByTestId('about-dialog').waitFor({ state: 'detached', timeout: 10000 });
} catch (e) { failures.push(`0.5.0 (About, bundled data): ${String(e).split('\n')[0]}`); }
note('notice', 'UI smoke 0.5.0', log.filter((l) => l.startsWith('V5')).join('\n') || 'no log');
// Import STEP from the ribbon on the synthetic unnamed STEP (written by the engine smoke step): the wizard reads it and
// recognises every hardpoint
const stepFile = process.env.SUSPKIN_SMOKE_STEP;
if (stepFile) {
  try {
    await page.locator('[role="tab"]:has-text("Kinematics")').first().click({ timeout: 5000 });   // the ribbon with Import STEP
    await page.waitForTimeout(1000);
    await page.getByTestId('rb-import-step').click({ timeout: 10000 });
    await page.getByTestId('step-wizard').waitFor({ timeout: 10000 });
    await page.getByTestId('sw-path').fill(stepFile);
    await page.getByTestId('sw-read').click();
    let found = '';
    for (let i = 0; i < 100 && !found.includes('64 hardpoints'); i++) {
      await page.waitForTimeout(3000);
      found = (await page.getByTestId('sw-found').textContent({ timeout: 1000 }).catch(() => '')) ?? '';
    }
    log.push(`STEP import found: ${found}`);
    if (!found.includes('4 corners, 64 hardpoints')) failures.push(`Import STEP did not find the 64 hardpoints: "${found}"`);
    await page.getByTestId('sw-next').click({ timeout: 5000 });
    await page.waitForTimeout(1500);
    log.push('STEP wizard step 2: ' + (await page.getByTestId('step-wizard').innerText()).replace(/\s+/g, ' ').slice(0, 300));
    await page.getByTestId('sw-close').click({ timeout: 5000 });
  } catch (e) { failures.push(`Import STEP wizard: ${String(e).split('\n')[0]}`); }
  note('notice', 'UI smoke STEP import', log.filter((l) => l.startsWith('STEP')).join('\n') || 'no log');
}
if (errors.some((e) => e.startsWith('pageerror'))) failures.push('page errors: ' + errors.filter((e) => e.startsWith('pageerror')).join('; '));
if (failures.length) note('error', 'UI smoke FAILED', failures.join('\n'));
await browser.close().catch(() => {});
process.exit(failures.length ? 1 : 0);
