// Regenerates desktop/docs/screenshots/sim-replay.png and sim-compare.png (synthetic tyre only). Run on purpose:
// `npm run build && npm run screenshots`.
import { expect, test, type Page } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

async function runAndWait(page: Page) {
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 400_000 });
}

test('simulation docs screenshots', async ({ page }) => {
  test.setTimeout(900_000);
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => { const s = (window as any).__store.get(); return s.openDialog || s.start; })) await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
  const tyre = await page.evaluate(() => (window as any).__sim.get().setup.tyre);
  expect(tyre.synthetic).toBeTruthy();                  // screenshots use the synthetic tyre only
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'skidpad');
  await runAndWait(page);
  await expect(page.getByTestId('sim-cones')).toHaveText('No cones hit');
  await expect(page.getByTestId('sim-gradient-method')).toBeVisible();
  // the default camera frames the whole track; mid-lap on the right circle, the trail behind the car
  expect(await page.evaluate(() => (window as any).__replayView.mode)).toBe('track');
  await page.evaluate(() => { const r = (window as any).__sim.get().replay; (window as any).__replay.setT(r.t[0] + 8.5); });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'sim-replay.png') });

  const arb = page.getByTestId('sim-field-arb.front.at_bar_Nm_per_deg');
  await arb.fill('300');
  await arb.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'arb.front.at_bar_Nm_per_deg').value === 300);
  await runAndWait(page);
  await expect(page.getByTestId('sim-cones')).toHaveText('No cones hit');
  const checks = page.getByTestId('sim-compare-check');
  await checks.nth(0).check();
  await checks.nth(1).check();
  await expect(page.getByTestId('sim-deltas')).toContainText('Front ARB', { timeout: 60_000 });
  await page.evaluate(() => { const r = (window as any).__sim.get().replay; (window as any).__replay.setT(r.t[Math.floor(r.t.length * 0.3)]); });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'sim-compare.png') });
  await arb.fill('0');
  await arb.press('Enter');
});
