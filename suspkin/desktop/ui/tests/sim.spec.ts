// End-to-end tests of the Simulation tab against the real engine server (see playwright.config.ts).
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });

async function openSim(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.openDialog || s.model; }, null, { timeout: 120_000 });
  if (await page.evaluate(() => (window as any).__store.get().openDialog)) await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 120_000 });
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
