// End-to-end test of the Loads view of the Simulation tab (link loads over a run) against the real engine server.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { report, watch } from './diag';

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

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('Loads view: peak table, member channels, a peak jumps the replay, links coloured by force, FEA export', async ({ page }) => {
  test.setTimeout(400_000);
  await openSim(page);
  await page.getByTestId('sim-track').selectOption('bump');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.name?.startsWith('single-wheel bump'));
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 300_000 });
  await page.getByTestId('sim-view-loads').click();
  await expect(page.getByTestId('sim-loads')).toBeVisible();
  await expect(page.getByTestId('loads-peaks')).toBeVisible({ timeout: 60_000 });
  expect(await page.getByTestId('loads-peak-row').count()).toBeGreaterThanOrEqual(7);
  await expect(page.getByTestId('loads-checks')).toContainText('Upright equilibrium closes');
  await expect(page.getByTestId('loads-plot')).toBeVisible();
  // the front-left pushrod's largest compression is at the bump; clicking it moves the replay there
  const pk = page.getByTestId('peak-pushrod-compression');
  await expect(pk).toContainText('s,');
  const want = await page.evaluate(() => (window as any).__loads.get().doc.peaks.find((r: any) => r.channel === 'link_pushrod_FL').compression.t);
  await pk.click();
  await page.waitForFunction((t) => Math.abs((window as any).__sim.get().t - t) < 1e-6, want);
  await expect(page.getByTestId('sim-time')).toHaveText(`${want.toFixed(2)} s`);
  // the replay's links carry the force ramp at that instant: the pushrod in compression, the legend shown
  await expect(page.getByTestId('sim-force-legend')).toBeVisible();
  const col = await page.evaluate(() => {
    const v = (window as any).__replayView;
    const l = v.corners[0].links.find((x: any) => (x.na === 'PO' && x.nb === 'PI'));
    return { axial: l.mesh.userData.axial, hex: l.mesh.material.color.getHexString(), fam: l.mesh.userData.family?.color.getHexString() };
  });
  expect(col.axial).toBeLessThan(-1000);
  expect(col.hex).not.toBe(col.fam);
  await page.screenshot({ path: path.join(SHOTS, 'sim-loads.png') });
  // switching the colouring off restores the family colours
  await page.getByTestId('loads-colour').uncheck();
  await expect(page.getByTestId('sim-force-legend')).toHaveCount(0);
  const back = await page.evaluate(() => { const l = (window as any).__replayView.corners[0].links.find((x: any) => x.na === 'PO'); return !l.mesh.userData.family; });
  expect(back).toBeTruthy();
  await page.getByTestId('loads-colour').check();
  // another corner
  await page.getByTestId('loads-corner-RR').click();
  await expect(page.getByTestId('loads-peaks')).toContainText('Toe link');
  // the FEA load cases download in the loads CSV format
  const [dl] = await Promise.all([page.waitForEvent('download'), page.getByTestId('loads-export-fea').click()]);
  expect(dl.suggestedFilename()).toMatch(/fea_load_cases\.csv$/);
  const text = fs.readFileSync((await dl.path())!, 'utf8');
  expect(text).toContain('case,corner,axle,side,pose_source');
  expect(text).toContain(',dynamic,');
  // back to the channel plots
  await page.getByTestId('sim-view-channels').click();
  await expect(page.getByTestId('sim-plots')).toBeVisible();
});
