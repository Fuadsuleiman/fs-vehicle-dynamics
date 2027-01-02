// Regenerates desktop/docs/screenshots/compliance-compare.png and rig-4post.png (generic car, synthetic tyre only).
// Run on purpose: `npm run build && SUSPKIN_DOCS=1 npx playwright test docs-vehicle`.
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

async function open(page: any) {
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
  expect(await page.evaluate(() => (window as any).__sim.get().setup.tyre.synthetic)).toBeTruthy();
}

test('compliance comparison screenshot', async ({ page }) => {
  test.setTimeout(2_400_000);
  await open(page);
  // rigid against compliant on the skidpad, by a sweep of the compliance switch
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'skidpad');
  await page.getByTestId('sim-sweep-key').selectOption('compliance.enabled');
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-sweep-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length >= n + 2 && s.compare; }, before, { timeout: 900_000 });
  await expect(page.getByTestId('sim-deltas')).toContainText('Compliance');
  // the setup panel open at the compliance group
  await page.getByTestId('sim-field-compliance.enabled').scrollIntoViewIfNeeded();
  await page.evaluate(() => { const r = (window as any).__sim.get().replay; (window as any).__replay.setT(r.t[Math.floor(r.t.length * 0.4)]); });
  await page.locator('.plotstack').evaluate((el) => { el.scrollTop = el.scrollHeight; });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'compliance-compare.png') });
});

test('4-post rig screenshot', async ({ page }) => {
  test.setTimeout(1_200_000);
  await open(page);
  // the 4-post rig: a heave sine sweep (no comparison ticked)
  await page.locator('[data-testid="sim-compare-check"]:checked').evaluateAll((els) => els.forEach((e: any) => e.click()));
  await page.waitForFunction(() => (window as any).__sim.get().compareIds.length < 2);
  await page.getByTestId('sim-rb-rig4').click();
  await page.waitForFunction(() => (window as any).__sim.get().track.kind === 'rig4');
  const n0 = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.data?.meta?.track_kind === 'rig4' && s.replay; }, n0, { timeout: 600_000 });
  await page.getByTestId('sim-rb-cam-follow').click();
  await page.waitForFunction(() => (window as any).__replayView.mode === 'follow');
  await page.waitForTimeout(500);
  await page.evaluate(() => { const v = (window as any).__replayView; v.zoom = 0.3; v.el = 0.3; v.az = -2.4; v.dirty = true; });
  await page.evaluate(() => { const r = (window as any).__sim.get().replay; (window as any).__replay.setT(r.t[Math.floor(r.t.length * 0.22)]); });
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'rig-4post.png') });
  await page.getByTestId('sim-rb-cam-track').click();
});
