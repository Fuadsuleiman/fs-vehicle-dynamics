// End-to-end test of the vehicle-model extensions in the Simulation tab (suspkin/dynamics/ext.py): the compliance
// switch and the per-link editor, a rigid-against-compliant sweep compared, road features on a track drawn in the
// replay, and the 4-post rig with its frequency responses and posts.
import { expect, test, type Page } from '@playwright/test';
import { report, watch } from './diag';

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

const field = (page: Page, key: string) => page.evaluate((k) => (window as any).__sim.get().setup.fields.find((f: any) => f.key === k)?.value, key);

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('compliance, sweep, road features and the 4-post rig', async ({ page }) => {
  test.setTimeout(900_000);
  await openSim(page);
  // compliance: the switch, the stiffnesses and the per-link editor
  const setup = page.getByTestId('sim-setup');
  await expect(setup).toContainText('Chassis torsion');
  await expect(setup).toContainText('C-factor');
  await expect(page.getByTestId('sim-link-stiffness')).toContainText('Tie rod');
  const tie = page.getByTestId('sim-link-front-tie_rod-end');
  await tie.fill('20000');
  await tie.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().setup.links.front.find((l: any) => l.name === 'tie_rod').values.rod_end_radial_N_per_mm === 20000);
  await tie.fill('');
  await tie.press('Enter');
  expect(await field(page, 'compliance.enabled')).toBe(false);

  // a sweep of the compliance switch on a step steer: two runs, compared
  await page.getByTestId('sim-track').selectOption('step_steer');
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.name === 'step_steer');
  await page.getByTestId('sim-sweep-key').selectOption('compliance.enabled');
  await expect(page.getByTestId('sim-sweep-values')).toHaveValue('off, on');
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-sweep-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length >= n + 2 && s.compare; }, before, { timeout: 400_000 });
  const deltas = page.getByTestId('sim-deltas');
  await expect(deltas).toContainText('Compliance');
  await expect(deltas).toContainText('peak front compliance steer');
  await expect(page.getByTestId('sim-plots')).toContainText('Compliance steer');
  await expect(page.getByTestId('sim-plots')).toContainText('Steering-wheel torque');
  // the compliant run steers less at the same rack: its peak lateral acceleration is lower
  const kp = await page.evaluate(() => (window as any).__sim.get().compare.kpis.find((k: any) => k.key === 'compliance_steer_max_deg').values);
  expect(kp[0]).toBe(0);
  expect(kp[1]).toBeGreaterThan(0.005);
  await page.evaluate(() => (window as any).__sim.get());
  await page.getByTestId('sim-compare-check').first().uncheck().catch(() => null);

  // road features on a straight: a bump and ISO roughness, drawn in the replay
  await page.getByTestId('sim-track').selectOption('straight');
  await page.getByTestId('sim-road-add-bump').click();
  await page.getByTestId('sim-road-add-iso8608').click();
  await expect(page.getByTestId('sim-road-feature')).toHaveCount(2);
  await expect(page.getByTestId('sim-road-info')).toContainText('mm along the track');
  // the 3D view follows the page a frame later: wait for it, do not read it in the same instant
  await expect.poll(() => page.evaluate(() => (window as any).__replayView.roadG.children.length)).toBe(1);
  await page.getByTestId('sim-road-feature').nth(1).getByRole('button', { name: 'Remove iso8608' }).click();
  await expect(page.getByTestId('sim-road-feature')).toHaveCount(1);

  // the 4-post rig: a short heave sweep, the frequency responses and the posts in the replay
  await page.getByTestId('sim-rb-rig4').click();
  await page.waitForFunction(() => (window as any).__sim.get().track.kind === 'rig4');
  const dur = page.getByTestId('sim-rig-duration_s');
  await dur.fill('8');
  await dur.press('Enter');
  await page.waitForFunction(() => (window as any).__sim.get().track.duration_s === 8);
  const n0 = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay && s.data?.meta?.track_kind === 'rig4'; }, n0, { timeout: 300_000 });
  await expect(page.getByTestId('sim-rig-plots')).toBeVisible();
  await expect(page.getByTestId('sim-rig-frf')).toBeVisible();
  await expect(page.getByTestId('sim-summary')).toContainText('RMS tyre-load variation FL');
  const hz = await page.evaluate(() => (window as any).__sim.get().data.summary.body_resonance_FL_hz);
  expect(hz).toBeGreaterThan(2.5);
  expect(hz).toBeLessThan(7);
  expect(await page.evaluate(() => (window as any).__replayView.posts.length)).toBe(4);
  // a post moves with the input: its height differs between two times of the sweep
  const z = await page.evaluate(() => {
    const v = (window as any).__replayView, r = (window as any).__sim.get().replay;
    (window as any).__replay.setT(r.t[Math.floor(r.t.length * 0.3)]); const a = v.posts[0].position.z;
    (window as any).__replay.setT(r.t[Math.floor(r.t.length * 0.3) + 7]); const b = v.posts[0].position.z;
    return [a, b];
  });
  expect(Math.abs(z[0] - z[1])).toBeGreaterThan(1e-4);

  // compare the rig run (no distance, no driver channels) with a step-steer run: the overlays load, against time
  const checks = page.getByTestId('sim-compare-check');
  for (let i = 0; i < await checks.count(); i++) if (await checks.nth(i).isChecked()) await checks.nth(i).uncheck();
  await checks.nth(0).check();
  await checks.nth(1).check();
  await page.waitForFunction(() => { const s = (window as any).__sim.get(); return s.compare && s.compareIds.length === 2 && s.compareIds.every((i: string) => s.compareData[i]); }, null, { timeout: 60_000 });
  expect(await page.evaluate(() => (window as any).__sim.get().error)).toBe('');
  await expect(page.getByTestId('sim-plots')).toContainText('2 runs against time');
  // a run whose channels cannot be loaded: the comparison says so instead of dropping the overlays silently
  await page.route('**/api/sim/channels', (r) => r.fulfill({ status: 400, contentType: 'application/json', body: JSON.stringify({ error: 'unknown channels' }) }));
  await checks.nth(1).uncheck();
  await checks.nth(1).check();
  await expect(page.getByTestId('sim-error')).toContainText('Could not load the channels');
  await page.unroute('**/api/sim/channels');
});
