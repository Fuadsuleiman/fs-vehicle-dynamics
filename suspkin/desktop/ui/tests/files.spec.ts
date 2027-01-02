// Saving (Ctrl+S, Save as, the unsaved-changes marker, recent files, the prompt on open), Compare designs and the
// design report, end to end against the real engine.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
  const discard = (d: any) => void d.accept();         // a leftover unsaved state of an earlier test: discard
  page.on('dialog', discard);
  const gen = await page.evaluate(() => (window as any).__store.get().model?.generation ?? -1);
  await page.getByTestId(`example-${example}`).click();
  // the car is reopened (a new engine generation), even when the same car was open before
  await page.waitForFunction(([n, g]) => { const s = (window as any).__store.get();
    return s.model?.name === n && s.model.generation !== g && !s.model.edited && s.readoutSource.FL === 'exact'; },
  [example === 'ulm019' ? 'ULM019' : 'generic FS car', gen] as const, { timeout: 120_000 });
  page.off('dialog', discard);
}

async function moveUBJ(page: Page, dz: number) {
  await page.evaluate(async (d) => {
    const m = (window as any).__store.get().model;
    const p = m.axles.front.points.UBJ.xyz;
    await (window as any).__kin.edit('front', 'UBJ', [p[0], p[1], p[2] + d]);
  }, dz);
}

const title = (page: Page) => page.getByTestId('window-title');

test('save: unsaved marker, Ctrl+S on a bundled example asks for Save as, recent files, the prompt on open', async ({ page }) => {
  await openExample(page);
  await expect(title(page)).toHaveText('generic FS car - suspkin');
  await moveUBJ(page, 3);
  await expect(title(page)).toHaveText('generic FS car* - suspkin');
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-save-'));
  const target = path.join(dir, 'my car.yaml');
  await page.keyboard.press('Control+s');                // a bundled example: Save as with a path field
  await page.getByTestId('path-field').fill(target);
  await page.getByTestId('path-ok').click();
  await expect(title(page)).toHaveText('generic FS car - suspkin', { timeout: 60_000 });
  for (const f of ['my car.yaml', 'my car_front.yaml', 'my car_rear.yaml', 'my car.dynsetup.yaml']) expect(fs.existsSync(path.join(dir, f)), f).toBeTruthy();
  const front = fs.readFileSync(path.join(dir, 'my car_front.yaml'), 'utf8');
  expect(front).toContain('UBJ: [-10.0, 545.0, 333.0]');                 // the moved point, the file's own style
  expect(front.startsWith('# Generic FS car, front axle')).toBeTruthy();   // its comments kept
  // a further edit and Ctrl+S writes into the saved copy
  await moveUBJ(page, 1);
  await expect(title(page)).toHaveText('generic FS car* - suspkin');
  await page.keyboard.press('Control+s');
  await expect(title(page)).toHaveText('generic FS car - suspkin', { timeout: 60_000 });
  expect(fs.readFileSync(path.join(dir, 'my car_front.yaml'), 'utf8')).toContain('UBJ: [-10.0, 545.0, 334.0]');
  // recent files in the File menu
  await page.getByTestId('file-menu').click();
  await expect(page.getByTestId('fm-recent').first()).toContainText('my car.yaml');
  await page.mouse.click(700, 880);                   // outside the menu closes it
  // the prompt on open: dismissing it keeps the edited car
  await moveUBJ(page, 1);
  await expect(title(page)).toHaveText('generic FS car* - suspkin');
  await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
  let asked = '';
  page.once('dialog', (d) => { asked = d.message(); void d.dismiss(); });
  await page.getByTestId('example-ulm019').click();
  await expect.poll(() => asked).toContain('unsaved');
  await expect(title(page)).toHaveText('generic FS car* - suspkin');
  await page.evaluate(() => (window as any).__store.set({ openDialog: false }));
});

test('compare designs: ghost in 3D and 2D, overlaid curves, hardpoint, result and checker differences', async ({ page }) => {
  await openExample(page);
  await moveUBJ(page, 4);
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-compare').click();
  await page.getByTestId('cmp-example-generic_fs_car').click();
  await expect(page.getByTestId('compare-panel')).toBeVisible({ timeout: 120_000 });
  await page.waitForFunction(() => !!(window as any).__cmp.get().diff, null, { timeout: 120_000 });
  // hardpoints: only the moved point, with dz = 4 mm
  const hp = page.getByTestId('cmp-hardpoints');
  await expect(hp.locator('tbody tr')).toHaveCount(1);
  await expect(hp).toContainText('Upper ball joint');
  await expect(hp).toContainText('+4.00');
  // the engine's numbers: the camber gain delta equals a direct sweep of both designs
  const d = await page.evaluate(() => (window as any).__cmp.get().diff);
  const row = d.results.design.find((r: any) => r.axle === 'front' && r.key === 'bump_camber_deg_per_m');
  expect(Math.abs(row.d)).toBeGreaterThan(1e-3);
  expect(row.d).toBeCloseTo(row.a - row.b, 9);
  await page.getByTestId('cmp-tab-results').click();
  await expect(page.getByTestId('cmp-results-design')).toContainText('Camber gain in bump');
  // ghost in 3D, curves with an A / B legend, ghost in the 2D views
  expect(await page.evaluate(() => !!(window as any).__vp.compareG)).toBeTruthy();
  await expect(page.getByTestId('plot-legend-camber_deg')).toContainText('B generic FS car');
  await page.getByTestId('rb-2d').click();
  await expect(page.getByTestId('view-front').getByTestId('v2d-ghost-FL')).toBeAttached();
  await expect(page.getByTestId('view-side').getByTestId('v2d-ghost-FL')).toBeAttached();
  await page.getByTestId('cmp-tab-checks').click();
  await expect(page.getByTestId('cmp-checks')).toContainText('Fixed');
  await page.getByTestId('cmp-tab-results').click();
  await page.screenshot({ path: path.join(SHOTS, 'compare-designs.png') });
  await page.getByTestId('cmp-close').click();
  await expect.poll(() => page.evaluate(() => !!(window as any).__vp.compareG)).toBeFalsy();
  await page.getByTestId('rb-2d').click();
});

test('export report: PDF and workbook from the File menu', async ({ page }) => {
  await openExample(page);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-report-'));
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-report').click();
  await page.getByTestId('report-sim').uncheck();
  await page.getByTestId('report-path').fill(path.join(dir, 'generic report'));
  await page.getByTestId('report-go').click();
  await expect(page.getByTestId('report-done')).toBeVisible({ timeout: 240_000 });
  expect(fs.statSync(path.join(dir, 'generic report.pdf')).size).toBeGreaterThan(20_000);
  expect(fs.existsSync(path.join(dir, 'generic report.xlsx'))).toBeTruthy();
});
