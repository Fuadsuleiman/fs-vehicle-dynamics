// Handling manoeuvres in the Simulation tab (docs/manoeuvres.md): chosen from the track list with their own
// fields, run like any track, and answered with their numbers; the steering frequency response shows its curves.
import { expect, test, type Page } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
// its pictures go to the docs only on purpose (`npm run screenshots`); a normal run writes them with the test results
const DOCS = process.env.SUSPKIN_DOCS ? path.resolve(__dirname, '../../docs/screenshots') : path.resolve(__dirname, '../test-results/shots');

async function openSim(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  await page.evaluate(async () => { await (window as any).__kin.open({ example: 'generic_fs_car' }); });
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.evaluate(async () => { await fetch('/api/sim/setup', { method: 'POST', headers: { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' }, body: JSON.stringify({ reset: true }) }); });
  await page.getByTestId('tab-simulation').click();
  await expect(page.getByTestId('sim-workspace')).toBeVisible();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
}

async function runAndWait(page: Page) {
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().job, null, { timeout: 10_000 }).catch(() => null);
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 300_000 });
}

const num = async (page: Page, id: string) => parseFloat(((await page.getByTestId(id).textContent()) ?? '').replace(/[^\d.+-]/g, ''));

test('a double lane change, a slalom and a brake in a turn are run from the track list and answer with their numbers', async ({ page }) => {
  test.setTimeout(900_000);
  await openSim(page);
  const track = page.getByTestId('sim-track');
  // the manoeuvres are a group of their own in the list
  await expect(track.locator('optgroup[label="Handling manoeuvres"] option')).toHaveCount(5);

  // double lane change: its field from the engine, the course previewed with its cones, the run's numbers
  await track.selectOption('lane_change');
  await expect(page.getByTestId('sim-man-about')).toContainText('ISO 3888-2');
  await expect(page.getByLabel('Speed', { exact: true })).toHaveValue('15');
  await expect(page.getByTestId('sim-track-info')).toContainText('double lane change at 54 km/h');
  expect(await page.evaluate(() => (window as any).__sim.get().trackGeo.info.cones.length)).toBeGreaterThan(20);
  await runAndWait(page);
  const sum = page.getByTestId('sim-summary');
  await expect(sum).toContainText('completed');
  await expect(page.getByTestId('sim-man-head')).toHaveText('Double lane change');
  expect(await num(page, 'sim-man-cones')).toBe(0);
  expect(await num(page, 'sim-man-ay_peak')).toBeGreaterThan(0.4);
  expect(await num(page, 'sim-man-room')).toBeGreaterThan(0);
  await expect(page.getByTestId('sim-man-note').first()).toContainText('Clean');
  await expect(page.getByTestId('sim-man-driver')).toContainText('the speed is held');
  await page.getByTestId('sim-man-head').scrollIntoViewIfNeeded();
  await page.screenshot({ path: path.join(DOCS, 'manoeuvre-lane-change.png') });

  // a value out of range is refused in words, and nothing runs on it
  await track.selectOption('slalom');
  const spacing = page.getByLabel('Cone spacing', { exact: true });
  await spacing.fill('2');
  await spacing.press('Tab');
  await expect(page.getByTestId('sim-runpanel')).toContainText('cone spacing must be between 5 and 30 m');
  await spacing.fill('9');
  await spacing.press('Tab');
  await expect(page.getByTestId('sim-track-info')).toContainText('slalom, 8 cones at 9 m');
  await runAndWait(page);
  await expect(page.getByTestId('sim-man-head')).toHaveText('Slalom');
  expect(await num(page, 'sim-man-steer_f')).toBeCloseTo(11 / 18, 1);
  expect(await num(page, 'sim-man-yaw_lag')).toBeGreaterThan(0);

  // brake in a turn: the ratio that says whether the car turns in or runs wide
  await track.selectOption('brake_in_turn');
  await expect(page.getByLabel('Deceleration', { exact: true })).toHaveValue('0.6');
  await runAndWait(page);
  await expect(page.getByTestId('sim-man-head')).toHaveText('Brake in a turn');
  const ratio = await num(page, 'sim-man-yaw_ratio_1s');
  expect(ratio).toBeGreaterThan(0.5);
  expect(ratio).toBeLessThan(2);
  await expect(sum).toContainText(/turns in|runs wide|stays close/);
  await page.getByTestId('sim-man-head').scrollIntoViewIfNeeded();
  await page.screenshot({ path: path.join(DOCS, 'manoeuvre-brake-in-turn.png') });
});

test('the steering frequency response shows gain and phase against frequency', async ({ page }) => {
  test.setTimeout(600_000);
  await openSim(page);
  await page.getByTestId('sim-track').selectOption('freq_steer');
  await expect(page.getByLabel('Rack amplitude', { exact: true })).toHaveValue('1.5');
  const dur = page.getByLabel('Sweep time', { exact: true });
  await dur.fill('16');
  await dur.press('Tab');
  await runAndWait(page);
  await expect(page.getByTestId('sim-man-head')).toHaveText('Steering frequency response');
  const gain = await num(page, 'sim-man-yaw_gain');
  expect(gain).toBeGreaterThan(7);
  expect(gain).toBeLessThan(12);
  expect(await num(page, 'sim-man-yaw_lag_1Hz')).toBeLessThan(0);
  // the curves, in place of the channel plots; one click away from the channels
  await expect(page.getByTestId('sim-man-plots')).toBeVisible();
  await expect(page.getByTestId('sim-man-gain').locator('canvas')).toBeVisible();
  await expect(page.getByTestId('sim-man-phase').locator('canvas')).toBeVisible();
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(DOCS, 'manoeuvre-frequency-response.png') });
  await page.getByTestId('sim-man-channels').click();
  await expect(page.getByTestId('sim-plots')).toBeVisible();
  await expect(page.getByTestId('sim-man-plots')).toHaveCount(0);
});
