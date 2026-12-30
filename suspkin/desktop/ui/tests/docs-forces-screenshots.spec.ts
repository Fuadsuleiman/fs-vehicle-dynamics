// Regenerates desktop/docs/screenshots/wheel-forces.png, wheel-forces-chase.png and find-anything.png (the generic
// car on the synthetic tyre only). Run on purpose: `npm run build && npm run screenshots`.
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

test('wheel forces and find anything docs screenshots', async ({ page }) => {
  test.setTimeout(900_000);
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => (window as any).__store.get().model?.name !== 'generic FS car')) {
    if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId('example-generic_fs_car').click();
  }
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.evaluate(() => (window as any).__store.set({ start: false, theme: 'light' }));
  await page.getByTestId('tab-simulation').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
  expect((await page.evaluate(() => (window as any).__sim.get().setup.tyre)).synthetic).toBeTruthy();
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.kind === 'skidpad');
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 400_000 });
  // the hardest cornering of the run, from above, in the larger view
  await page.evaluate(() => {
    const ch = (window as any).__sim.get().data.channels;
    let k = 0;
    ch.ay.forEach((a: number, i: number) => { if (Math.abs(a) > Math.abs(ch.ay[k])) k = i; });
    (window as any).__sim.set({ playing: false, bigView: true, camera: 'top' });
    (window as any).__replay.setT(ch.time[k]);
  });
  await expect(page.getByTestId('sim-wheel-forces')).toBeVisible();
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'wheel-forces.png') });
  await page.evaluate(() => (window as any).__sim.set({ camera: 'chase' }));
  await page.waitForTimeout(1500);
  await page.screenshot({ path: path.join(DOCS, 'wheel-forces-chase.png') });
  await page.evaluate(() => (window as any).__sim.set({ bigView: false, camera: 'track' }));

  await page.getByTestId('tab-kinematics').click();
  await page.waitForTimeout(1500);
  await page.keyboard.press('Control+k');
  await page.getByTestId('palette-input').fill('roll');
  await expect(page.getByTestId('palette-item').first()).toContainText('Car numbers');
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(DOCS, 'find-anything.png') });
  await page.keyboard.press('Escape');
});
