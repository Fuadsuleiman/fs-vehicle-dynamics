// End-to-end tests of the Simulation tab against the real engine server (see playwright.config.ts).
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { report, watch } from './diag';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });

async function openSim(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  // an earlier test may have left unsaved changes on the shared engine: discard them when asked
  page.on('dialog', (d) => void d.accept());
  const want = example === 'ulm019' ? 'ULM019' : 'generic FS car';
  // the engine is shared by the tests: open the wanted car unless it is the one already open
  if (await page.evaluate((n) => (window as any).__store.get().model?.name !== n, want)) {
    if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId(`example-${example}`).click();
  }
  await page.waitForFunction((n) => (window as any).__store.get().model?.name === n, want, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await expect(page.getByTestId('sim-workspace')).toBeVisible();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
}

async function runAndWait(page: Page) {
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().job, null, { timeout: 10_000 }).catch(() => null);
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 240_000 });
}

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('setup editor shows sources, assumed values and the synthetic tyre', async ({ page }) => {
  await openSim(page);
  const setup = page.getByTestId('sim-setup');
  await expect(setup).toContainText('car file');
  await expect(setup).toContainText('assumed');
  await expect(page.getByTestId('sim-tyre-mu')).toContainText('Peak μy');
  await expect(setup).toContainText('synthetic generic tyre');
  await expect(setup).toContainText('LMUX and LMUY scale');
  await page.getByTestId('sim-assumed-toggle').click();
  await expect(page.getByTestId('sim-assumed-list')).toContainText('Air density');
  // edit the front ARB: the engine validates and keeps it
  const arb = page.getByTestId('sim-field-arb.front.at_bar_Nm_per_deg');
  await arb.fill('150');
  await arb.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'arb.front.at_bar_Nm_per_deg').value === 150);
  // a bad value is refused with the engine's message
  const bias = page.getByTestId('sim-field-brakes.bias_front');
  await bias.fill('3');
  await bias.press('Enter');
  await expect(page.getByTestId('sim-error')).toContainText('bias_front');
  await arb.fill('0');
  await arb.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'arb.front.at_bar_Nm_per_deg').value === 0);
  // the setup shows names, not dotted keys
  await expect(setup).toContainText('Front ARB');
  await expect(page.getByTestId('sim-assumed-list')).not.toContainText('aero.');
});

test('damper editor edits a force row and the plot follows', async ({ page }) => {
  await openSim(page);
  const ed = page.getByTestId('sim-damper-front');
  await expect(ed).toBeVisible();
  const key = 'dampers.front.bump';
  const f0 = await page.evaluate((k) => (window as any).__sim.get().setup.fields.find((f: any) => f.key === k).value, key);
  const pts0 = await ed.locator('polyline').getAttribute('points');
  const cell = page.getByTestId('sim-damper-front-bump-1-1');
  const nv = Math.round(f0[1][1] * 1.5);
  await cell.fill(String(nv));
  await cell.press('Tab');
  await page.waitForFunction(([k, v]) => (window as any).__sim.get().setup.fields.find((f: any) => f.key === k).value[1][1] === v, [key, nv] as const);
  await expect(ed.locator('polyline')).not.toHaveAttribute('points', pts0!);
  await cell.fill(String(f0[1][1]));
  await cell.press('Tab');
  await page.waitForFunction(([k, v]) => (window as any).__sim.get().setup.fields.find((f: any) => f.key === k).value[1][1] === v, [key, f0[1][1]] as const);
});

test('a rig run replays with the suspension moving, plots follow the cursor, two runs compare', async ({ page }) => {
  await openSim(page);
  await page.getByTestId('sim-track').selectOption('bump');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.name?.startsWith('single-wheel bump'));
  await runAndWait(page);
  await expect(page.getByTestId('sim-summary')).toContainText('completed');
  await expect(page.getByTestId('sim-plots')).toBeVisible();
  // scrubbing moves the replay and the cursor value boxes
  const t0 = await page.getByTestId('sim-time').textContent();
  const sc = page.getByTestId('sim-scrub');
  const box = (await sc.boundingBox())!;
  await page.mouse.click(box.x + box.width * 0.6, box.y + box.height / 2);
  await expect(page.getByTestId('sim-time')).not.toHaveText(t0!);
  const hud = await page.getByTestId('sim-hud').textContent();
  expect(hud).toMatch(/km\/h/);
  // the corner links move: the front-left wheel travel at the bump differs from the start
  const moved = await page.evaluate(() => {
    const r = (window as any).__sim.get().replay;
    const s = r.s_mm.map((x: number[]) => x[0]);
    return Math.max(...s) - Math.min(...s);
  });
  expect(moved).toBeGreaterThan(5);
  await page.getByTestId('sim-play').click();
  await page.waitForTimeout(600);
  await page.getByTestId('sim-play').click();
  await page.screenshot({ path: path.join(SHOTS, 'sim-bump.png') });
  // second run with softer front springs, then compare
  const k = page.getByTestId('sim-field-springs.front.rate_N_per_mm');
  await k.fill('30');
  await k.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'springs.front.rate_N_per_mm').value === 30);
  await runAndWait(page);
  const checks = page.getByTestId('sim-compare-check');
  await checks.nth(0).check();
  await checks.nth(1).check();
  await expect(page.getByTestId('sim-deltas')).toBeVisible({ timeout: 60_000 });
  await expect(page.getByTestId('sim-deltas')).toContainText('Front spring');
  await page.screenshot({ path: path.join(SHOTS, 'sim-compare.png') });
});

test('leaving the track is reported, not hidden', async ({ page }) => {
  await openSim(page);
  await page.evaluate(() => (window as any).__sim.set({ pct: 1.0 }));
  // a drawn hairpin far beyond the car's grip at full pace
  await page.getByTestId('sim-track').selectOption('points');
  const pad = page.getByTestId('sim-drawpad');
  const b = (await pad.boundingBox())!;
  for (const [fx, fy] of [[0.1, 0.5], [0.45, 0.5], [0.5, 0.35], [0.46, 0.22], [0.1, 0.22]]) await page.mouse.click(b.x + b.width * fx, b.y + b.height * fy);
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'circuit');
  await runAndWait(page);
  const st = await page.evaluate(() => (window as any).__sim.get().data);
  expect(['completed', 'off_track', 'spun']).toContain(st.status);
  if (st.status !== 'completed') await expect(page.getByTestId('sim-events')).toBeVisible();
});

test('ULM019 skidpad: the opened car is simulated, the car drives the circles in the track view, the wheels steer', async ({ page }) => {
  test.setTimeout(600_000);
  await openSim(page, 'ulm019');
  await expect(page.getByTestId('sim-car')).toHaveText('ULM019', { timeout: 60_000 });
  await expect(page.getByTestId('sim-setup-name')).toContainText('ULM019');
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'skidpad');
  await runAndWait(page);
  await expect(page.getByTestId('sim-summary')).toContainText('completed');
  expect(await page.evaluate(() => (window as any).__replayView.mode)).toBe('track');
  expect(await page.evaluate(() => (window as any).__replayView.conePos.length)).toBeGreaterThan(50);
  // play from the first timed lap and record where the car is drawn on the screen
  const t0 = await page.evaluate(() => { const s = (window as any).__sim.get(); (window as any).__replay.setT(s.replay.t[0] + 6); (window as any).__sim.set({ speed: 2 }); return s.replay.t[0] + 6; });
  await page.getByTestId('sim-play').click();
  await page.waitForFunction((a) => (window as any).__sim.get().t > a + 1, t0, { timeout: 60_000 });   // it plays
  await page.getByTestId('sim-play').click();
  // where the car is drawn over one lap of the right circle (about 4.9 s), frame by frame
  const pts: number[][] = await page.evaluate((a) => {
    const out: number[][] = [];
    for (let k = 0; k < 24; k++) { (window as any).__replay.setT(a + k * 0.2); out.push((window as any).__replayView.carScreen()); }
    return out;
  }, t0);
  // not a line: the smaller principal extent of the screen path is a large share of the larger one
  const n = pts.length, mx = pts.reduce((a, p) => a + p[0], 0) / n, my = pts.reduce((a, p) => a + p[1], 0) / n;
  let sxx = 0, syy = 0, sxy = 0;
  for (const p of pts) { sxx += (p[0] - mx) ** 2; syy += (p[1] - my) ** 2; sxy += (p[0] - mx) * (p[1] - my); }
  const tr = sxx + syy, det = sxx * syy - sxy * sxy, l1 = tr / 2 + Math.sqrt(tr * tr / 4 - det), l2 = tr / 2 - Math.sqrt(tr * tr / 4 - det);
  // the drawn size of a skidpad circle (9.125 m radius) in this view: a lap round it spreads the path by r / sqrt(2)
  const rpx = await page.evaluate(() => { const v = (window as any).__replayView; const c = v.groundScreen(0, -9.125), e = v.groundScreen(9.125, -9.125);
    return Math.hypot(e[0] - c[0], e[1] - c[1]); });
  expect(Math.sqrt(l1 / n)).toBeGreaterThan(0.4 * rpx);     // it moves on the screen, round the circle
  expect(Math.sqrt(l2 / l1)).toBeGreaterThan(0.3);          // around a curve, not along a line
  await page.screenshot({ path: path.join(SHOTS, 'sim-ulm019-skidpad.png') });
  // the drawn front-left wheel's steer equals the engine's, and it is clearly steered
  const chk = await page.evaluate(() => {
    const s = (window as any).__sim.get(), r = s.replay, ch = s.data.channels;
    const i = r.t.findIndex((x: number) => x >= r.t[0] + 8);
    (window as any).__replay.setT(r.t[i]);
    const v = (window as any).__replayView;
    const j = ch.time.findIndex((x: number) => x >= r.t[i] - 1e-6);
    return { fl: v.wheelSteerDeg(0), fr: v.wheelSteerDeg(1), toeFL: ch.toe_FL[j], toeFR: ch.toe_FR[j], steer: ch.steer[j] };
  });
  expect(Math.abs(chk.fl)).toBeGreaterThan(4);
  expect(Math.abs(chk.fl - -chk.toeFL)).toBeLessThan(0.1);
  expect(Math.abs(chk.fr - chk.toeFR)).toBeLessThan(0.1);
});

test('a refused run or sweep: the engine says why, Run anyway repeats the refused action', async ({ page }) => {
  await openSim(page);
  // the rear springs typed in N/m: refused before any process starts, with the value it probably meant
  const spring = page.getByTestId('sim-field-springs.rear.rate_N_per_mm');
  await spring.fill('45000');
  await spring.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'springs.rear.rate_N_per_mm').value === 45000);
  try {
    await page.getByTestId('sim-run').click();
    await expect(page.getByTestId('sim-error')).toContainText('Run refused: the rear spring rate 45000 N/mm');
    await expect(page.getByTestId('sim-error')).toContainText('did you mean 45 N/mm (the value looks like N/m)?');
    await expect(page.getByTestId('sim-run-anyway')).toHaveText('Run anyway');
    // a sweep is refused the same way, and Run anyway then repeats the sweep, not a single run
    await page.getByTestId('sim-sweep-run').click();
    await expect(page.getByTestId('sim-error')).toContainText('Run refused');
    await expect(page.getByTestId('sim-run-anyway')).toHaveText('Run the sweep anyway');
    await page.getByTestId('sim-run-anyway').click();
    await page.waitForFunction(() => (window as any).__sim.get().job?.kind === 'sweep', null, { timeout: 30_000 });
    await expect(page.getByTestId('sim-refused')).toBeHidden();
    await page.getByTestId('sim-cancel').click();
    await page.waitForFunction(() => !(window as any).__sim.get().job, null, { timeout: 240_000 });
  } finally {
    await spring.fill('45');
    await spring.press('Enter');
    await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'springs.rear.rate_N_per_mm').value === 45);
  }
});
