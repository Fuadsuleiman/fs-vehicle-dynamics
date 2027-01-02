// Regenerates desktop/docs/screenshots/loads.png (synthetic tyre only): the Loads view after a skidpad run with a
// front ARB, the replay at the front-left lower wishbone's largest tension. Run on purpose: `npm run screenshots`.
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

test('loads docs screenshot', async ({ page }) => {
  test.setTimeout(900_000);
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => { const s = (window as any).__store.get(); return s.openDialog || s.start; })) await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
  expect((await page.evaluate(() => (window as any).__sim.get().setup.tyre)).synthetic).toBeTruthy();
  const arb = page.getByTestId('sim-field-arb.front.at_bar_Nm_per_deg');
  await arb.fill('300');
  await arb.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'arb.front.at_bar_Nm_per_deg').value === 300);
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'skidpad');
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 600_000 });
  await page.getByTestId('sim-view-loads').click();
  await expect(page.getByTestId('loads-peaks')).toBeVisible({ timeout: 60_000 });
  await page.getByTestId('sim-camera').selectOption('chase');
  await page.getByTestId('peak-arb_drop_link-tension').click();
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'loads.png') });
  await arb.fill('0');
  await arb.press('Enter');
});
