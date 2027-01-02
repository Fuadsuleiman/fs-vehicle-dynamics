// Ride height and ground clearance (docs/clearance.md): entering the clearance points, the worst-case table over the
// travel limits with its 3D pose, the FS Rules checks, the ride-height target at a floor point (rod turns solved,
// undoable) and the braking and cornering cases.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  const discard = (d: any) => void d.accept();
  page.on('dialog', discard);
  await page.evaluate(async (ex) => { await (window as any).__kin.open({ example: ex }); }, example);
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && !s.model.edited && s.readoutSource.FL === 'exact'; }, null, { timeout: 120_000 });
  page.off('dialog', discard);
}

/** The bottom panel scrolled back to its top before a screenshot (a click scrolls its target into view). */
async function top(page: Page) {
  await page.evaluate(() => document.querySelectorAll('.ascroll').forEach((e) => { (e as HTMLElement).scrollTop = 0; }));
}

async function typeIn(page: Page, id: string, text: string) {
  const f = page.getByTestId(id);
  await f.click(); await f.fill(text); await f.press('Enter');
}

test('ground clearance: points entered, the worst case over the travel limits, its 3D pose and the checks', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('bottom-ground').click();
  await expect(page.getByTestId('ground-panel')).toBeVisible();
  // the five defaults are offered by name, not set
  await expect(page.getByTestId('ground-point')).toHaveCount(5);
  await expect(page.getByTestId('ground-front_wing_left-x')).toHaveAttribute('placeholder', 'not set');
  // one coordinate alone does not make a point (no half point on the ground)
  await typeIn(page, 'ground-floor_front-x', '0');
  await expect(page.getByTestId('ground-floor_front-static')).toHaveText('-');
  await typeIn(page, 'ground-floor_front-y', '0');
  await typeIn(page, 'ground-floor_front-z', '40');
  await expect(page.getByTestId('ground-floor_front-static')).toHaveText('40.0');
  // "x, y, z" pasted into one field sets the three
  await typeIn(page, 'ground-front_wing_left-x', '700, 350, 60');
  await expect(page.getByTestId('ground-front_wing_left-static')).toHaveText('60.0');
  await typeIn(page, 'ground-floor_rear-x', '-1550, 0, 50');
  // a point of the user's own
  await page.getByTestId('ground-new-name').fill('Diffuser trailing edge');
  await page.getByTestId('ground-add').click();
  await expect(page.getByTestId('ground-point')).toHaveCount(6);
  await typeIn(page, 'ground-diffuser_trailing_edge-x', '-1900, 0, 120');
  await expect(page.getByTestId('ground-diffuser_trailing_edge-static')).toHaveText('120.0');
  // the wing touches the ground in the worst case: red, in the table and on its 3D label
  await expect(page.getByTestId('ground-front_wing_left-min')).toHaveAttribute('data-level', 'bad');
  await expect(page.getByTestId('ground-status')).toContainText('Lowest: Front wing lowest point, left');
  await expect(page.getByTestId('ground-label-front_wing_left')).toBeVisible();
  await top(page);
  await page.screenshot({ path: path.join(SHOTS, 'ground-points.png') });

  // the worst-case table: point x condition, the lowest of each row marked with the condition that sets it
  await page.getByTestId('ground-tab-envelope').click();
  await expect(page.getByTestId('ground-env-row')).toHaveCount(4);
  const by = await page.getByTestId('ground-env-front_wing_left-by').textContent();
  expect(by).toMatch(/dive/i);
  await expect(page.getByTestId('ground-env-front_wing_left-static')).toHaveText('60.0');
  await expect(page.getByTestId('ground-env-front_wing_left-dive_rebound')).toHaveAttribute('data-level', 'bad');
  await expect(page.getByTestId('ground-overall')).toContainText('Front wing lowest point, left');
  await expect(page.getByTestId('ground-travel')).toContainText('damper fully compressed');
  // show full dive in 3D: the body pitches nose down over the ground; the labels give the engine's heights
  const before = await page.evaluate(() => Array.from((window as any).__vp.car.matrix.elements as number[]));
  await page.getByTestId('ground-show-dive').click();
  await expect(page.getByTestId('ground-back')).toBeVisible();
  await expect(page.getByTestId('ground-status')).toContainText('Showing: Full dive');
  const after = await page.evaluate(() => Array.from((window as any).__vp.car.matrix.elements as number[]));
  expect(after.some((x, i) => Math.abs(x - before[i]) > 1e-4)).toBeTruthy();
  const wingDive = await page.getByTestId('ground-env-front_wing_left-dive').textContent();
  await expect(page.getByTestId('ground-label-front_wing_left')).toContainText(`${wingDive} mm`);
  await top(page);
  await page.screenshot({ path: path.join(SHOTS, 'ground-worst-case.png') });
  await page.getByTestId('ground-back').click();
  await expect(page.getByTestId('ground-back')).toHaveCount(0);

  // the checks: T2.2.2 red for the wing, T2.5.1 from the damper stroke
  await page.getByTestId('ground-tab-checks').click();
  await expect(page.locator('[data-testid="ground-check"][data-rule="T2.2.2"][data-severity="error"]').first()).toBeVisible();
  await expect(page.locator('[data-testid="ground-check"][data-rule="T2.5.1"]')).toHaveCount(2);
  await expect(page.getByTestId('ground-rules')).toContainText("Check your competition's current rules");
  // a static clearance under 30 mm is red (T2.2.1)
  await page.getByTestId('ground-tab-points').click();
  await typeIn(page, 'ground-floor_front-z', '25');
  await page.getByTestId('ground-tab-checks').click();
  await expect(page.locator('[data-testid="ground-check"][data-rule="T2.2.1"][data-severity="error"]')).toHaveCount(1);
  await top(page);
  await page.screenshot({ path: path.join(SHOTS, 'ground-checks.png') });
});

test('ride height target at the floor point solves the rod turns; undo; braking and cornering', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('bottom-ground').click();
  await typeIn(page, 'ground-floor_front-x', '0, 0, 40');
  await typeIn(page, 'ground-front_wing_left-x', '700, 350, 60');
  await expect(page.getByTestId('ground-floor_front-static')).toHaveText('40.0');
  // the Alignment panel shows the ride heights from the floor points
  await page.getByTestId('bottom-alignment').click();
  await expect(page.getByTestId('ride-heights')).toBeVisible();
  await expect(page.getByTestId('ride-height-front')).toHaveValue('40.00');
  await expect(page.getByTestId('ride-height-rear')).toHaveAttribute('placeholder', 'not set');
  await typeIn(page, 'ride-height-front', '45');
  await expect.poll(async () => parseFloat(await page.getByTestId('ride-height-front').inputValue())).toBeCloseTo(45, 2);
  await expect(page.getByTestId('align-setup')).toHaveValue('setup 1');
  expect(parseFloat(await page.getByTestId('align-FL-rod_turns').inputValue())).toBeGreaterThan(0.5);
  await expect(page.getByTestId('align-FL-rod_turns-garage')).toContainText('lengthen');
  await top(page);
  await page.screenshot({ path: path.join(SHOTS, 'ground-ride-height.png') });
  // undo brings the rod and the ride height back
  await page.keyboard.press('Control+z');
  await expect.poll(async () => parseFloat(await page.getByTestId('ride-height-front').inputValue())).toBeCloseTo(40, 2);

  // braking and cornering: the pose from the springs, the anti geometry and the tyres
  await page.getByTestId('bottom-ground').click();
  await page.getByTestId('ground-tab-loads').click();
  await page.getByTestId('ground-loads').click();
  await expect(page.getByTestId('ground-load-row')).toHaveCount(5, { timeout: 120_000 });
  await expect(page.getByTestId('ground-load-line')).toContainText('At 1.6 g braking the front wing lowest point, left is');
  await expect(page.getByTestId('ground-load-line')).toContainText('assumed');
  await page.getByTestId('ground-show-load-braking').click();
  await expect(page.getByTestId('ground-status')).toContainText('Showing: 1.6 g braking');
  await top(page);
  await page.screenshot({ path: path.join(SHOTS, 'ground-braking.png') });
});
