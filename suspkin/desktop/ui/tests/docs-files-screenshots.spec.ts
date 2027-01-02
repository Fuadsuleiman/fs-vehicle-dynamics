// Regenerates desktop/docs/screenshots/compare-designs.png (generic car against a version with a moved upper ball
// joint and lower front pivot). Run on purpose: `npm run build && npm run screenshots`.
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

test('compare designs docs screenshot', async ({ page }) => {
  test.setTimeout(600_000);
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
  page.on('dialog', (d) => void d.accept());
  await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => (window as any).__store.get().readoutSource.FL === 'exact', null, { timeout: 120_000 });
  await page.evaluate(async () => {
    const m = (window as any).__store.get().model;
    const u = m.axles.front.points.UBJ.xyz, l = m.axles.front.points.LF.xyz;
    await (window as any).__kin.edit('front', 'UBJ', [u[0], u[1] - 15, u[2] + 22]);
    await (window as any).__kin.edit('front', 'LF', [l[0], l[1], l[2] + 18]);
  });
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-compare').click();
  await page.getByTestId('cmp-example-generic_fs_car').click();
  await page.waitForFunction(() => !!(window as any).__cmp.get().diff, null, { timeout: 120_000 });
  if (!(await page.evaluate(() => (window as any).__store.get().views2d))) await page.getByTestId('rb-2d').click();
  await page.getByTestId('cmp-tab-results').click();
  await expect(page.getByTestId('cmp-results-design')).toContainText('Camber gain in bump');
  await page.waitForFunction(() => !(window as any).__store.get().progress, null, { timeout: 120_000 }).catch(() => null);
  await page.waitForTimeout(1200);
  await page.screenshot({ path: path.join(DOCS, 'compare-designs.png') });
  await page.getByTestId('cmp-close').click();
  await page.getByTestId('rb-2d').click();
});
