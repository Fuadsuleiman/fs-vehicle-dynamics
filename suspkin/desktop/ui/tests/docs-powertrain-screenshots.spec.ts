// Regenerates desktop/docs/screenshots/powertrain.png and racing-line.png (synthetic tyre, generic car). Run on
// purpose: `npm run build && npm run screenshots`.
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

test('powertrain and racing-line docs screenshots', async ({ page }) => {
  test.setTimeout(900_000);
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => { const s = (window as any).__store.get(); return s.openDialog || s.start; })) await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
  expect(await page.evaluate(() => (window as any).__sim.get().setup.tyre.synthetic)).toBeTruthy();
  await page.getByTestId('sim-track').selectOption('endurance');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'circuit');
  await page.getByTestId('sim-line').selectOption('optimised');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.racing_line === true, null, { timeout: 60_000 });
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 600_000 });
  await expect(page.getByTestId('sim-qss')).toBeVisible();
  // racing line: the whole course from above, the car on its second lap
  await page.evaluate(() => { const r = (window as any).__sim.get().replay; (window as any).__replay.setT(r.t[0] + 27); });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'racing-line.png') });
  // powertrain: the setup panel at the powertrain section, the energy result, the powertrain plots
  await page.getByTestId('sim-powertrain').scrollIntoViewIfNeeded();
  await page.getByTestId('sim-plots').locator('.plotstack').evaluate((el) => { el.scrollTop = el.scrollHeight; });
  await page.getByTestId('sim-qss').scrollIntoViewIfNeeded();
  await page.waitForTimeout(1000);
  await page.screenshot({ path: path.join(DOCS, 'powertrain.png') });
  await page.getByTestId('sim-line').selectOption('centreline');
});
