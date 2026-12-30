// End-to-end test of the electric powertrain and racing-line pieces of the Simulation tab (see playwright.config.ts).
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });

async function openSim(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => (window as any).__store.get().model?.name !== 'generic FS car')) {
    if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId('example-generic_fs_car').click();
  }
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
}

async function runAndWait(page: Page) {
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 400_000 });
}

const fieldValue = (k: string) => `window.__sim.get().setup.fields.find((f) => f.key === '${k}').value`;

test('powertrain section, optimised line on the endurance course, energy and QSS results, TV on against off', async ({ page }) => {
  test.setTimeout(900_000);
  await openSim(page);
  // the powertrain section: the envelope plot and the pack
  const box = page.getByTestId('sim-powertrain');
  await expect(box).toContainText('Four motors');
  await expect(box).toContainText('kWh');
  expect(await page.getByTestId('sim-envelope').locator('polyline').count()).toBe(3);
  await expect(page.getByTestId('sim-setup')).toContainText('Pack resistance');
  // endurance, one lap, on the optimised line: the line is drawn on the track
  await page.getByTestId('sim-track').selectOption('endurance');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'circuit');
  await page.getByLabel('Laps', { exact: true }).fill('1');
  await page.getByLabel('Laps', { exact: true }).press('Tab');
  await page.waitForFunction(() => (window as any).__sim.get().track.laps === 1);
  await page.getByTestId('sim-line').selectOption('optimised');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.racing_line === true, null, { timeout: 60_000 });
  await expect(page.getByTestId('sim-line-info')).toContainText('Optimised line');
  expect(await page.evaluate(() => (window as any).__replayView.lineN)).toBeGreaterThan(100);
  // torque vectoring on, run
  await page.getByTestId('sim-field-powertrain.torque_vectoring.enabled').check();
  await page.waitForFunction(fieldValue('powertrain.torque_vectoring.enabled') + ' === true');
  await runAndWait(page);
  await expect(page.getByTestId('sim-summary')).toContainText('completed');
  await expect(page.getByTestId('sim-summary')).toContainText('Energy used');
  await expect(page.getByTestId('sim-qss')).toContainText('QSS prediction');
  await expect(page.getByTestId('sim-qss')).toContainText('simulated');
  await expect(page.getByTestId('sim-lap-energy')).toContainText('kWh');
  await expect(page.getByTestId('sim-plots')).toContainText('State of charge');
  await expect(page.getByTestId('sim-plots')).toContainText('Torque-vectoring yaw moment');
  const d = await page.evaluate(() => { const s = (window as any).__sim.get(); return { soc: s.data.channels.soc, tv: s.data.channels.tv_active, line: s.replay.meta.line_xy?.length }; });
  expect(d.soc[d.soc.length - 1]).toBeLessThan(d.soc[0]);
  expect(Math.max(...d.tv)).toBe(1);
  expect(d.line).toBeGreaterThan(100);
  expect(await page.evaluate(() => (window as any).__replayView.lineN)).toBeGreaterThan(100);
  await page.screenshot({ path: path.join(SHOTS, 'sim-powertrain.png') });
  // the same with torque vectoring off, then compare the two runs
  await page.getByTestId('sim-field-powertrain.torque_vectoring.enabled').uncheck();
  await page.waitForFunction(fieldValue('powertrain.torque_vectoring.enabled') + ' === false');
  await runAndWait(page);
  const checks = page.getByTestId('sim-compare-check');
  await checks.nth(0).check();
  await checks.nth(1).check();
  await expect(page.getByTestId('sim-deltas')).toContainText('Torque vectoring', { timeout: 60_000 });
  await expect(page.getByTestId('sim-deltas')).toContainText('energy used');
  await expect(page.getByTestId('sim-plots')).toContainText('Torque-vectoring yaw moment');
  await page.screenshot({ path: path.join(SHOTS, 'sim-tv-compare.png') });
  await checks.nth(0).uncheck();
  await page.getByTestId('sim-line').selectOption('centreline');
  await page.getByTestId('sim-track').selectOption('skidpad');
});
