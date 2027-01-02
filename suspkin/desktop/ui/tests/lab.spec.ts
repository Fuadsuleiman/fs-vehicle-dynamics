// 0.4.0: the numbers without a hand calculation (Car numbers, Steering, What moves this), the Setup lab with front and
// rear anti-roll bars side by side, and the Lap time tab (docs/numbers.md, docs/setup_lab.md, docs/quicklap.md).
import { expect, test, type Page } from '@playwright/test';

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  const discard = (d: any) => void d.accept();
  page.on('dialog', discard);
  await page.evaluate(async (ex) => { await (window as any).__kin.open({ example: ex }); }, example);
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && !s.model.edited && s.readoutSource.FL === 'exact'; }, null, { timeout: 120_000 });
  page.off('dialog', discard);
}

const num = async (page: Page, id: string) => parseFloat((await page.getByTestId(id).textContent()) ?? 'NaN');

test('car numbers: every group, search, and the steering lock table with an Ackermann design applied', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('bottom-numbers').click();
  const panel = page.getByTestId('numbers-panel');
  await expect(panel).toBeVisible();
  for (const g of ['Dimensions', 'Mass', 'Springs and rates', 'Roll', 'Steering']) await expect(panel.getByText(g, { exact: true }).first()).toBeVisible();
  await page.getByTestId('numbers-search').fill('turning radius');
  await expect(panel.getByText('Turning radius, outer front wheel')).toBeVisible();
  await expect(panel.getByText('Wheelbase', { exact: true })).toHaveCount(0);

  await page.getByTestId('bottom-steering').click();
  await expect(page.getByTestId('lock-table')).toBeVisible();
  const inner = await num(page, 'lock-inner'), outer = await num(page, 'lock-outer');
  expect(inner).toBeGreaterThan(outer);                       // the inner wheel turns more
  expect(inner).toBeGreaterThan(10); expect(inner).toBeLessThan(45);
  await page.getByTestId('ack-target').fill('80');
  await page.getByTestId('ack-solve').click();
  await expect(page.getByTestId('ack-result')).toBeVisible({ timeout: 120_000 });
  await expect(page.getByTestId('ack-new-left')).toHaveText(/-?\d+\.\d\d, -?\d+\.\d\d, -?\d+\.\d\d/);
  await page.getByTestId('ack-apply').click();
  await expect(page.getByTestId('ack-msg')).toContainText('moved');
  await expect.poll(async () => num(page, 'lock-ack'), { timeout: 60_000 }).toBeGreaterThan(79);
  expect(await num(page, 'lock-ack')).toBeLessThan(81);
});

test('what moves this: the roll centre lowered by one listed move', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('bottom-moves').click();
  await expect(page.getByTestId('moves-panel')).toBeVisible();
  const before = await num(page, 'moves-now');
  await page.getByTestId('moves-amount').fill('-10');
  await page.getByTestId('moves-find').click();
  const table = page.getByTestId('moves-table');
  await expect(table).toBeVisible();
  await expect(table.locator('tbody tr').first()).toContainText('LBJ');
  await page.getByTestId('moves-apply').first().click();
  await expect(page.getByTestId('moves-msg')).toContainText('Ctrl+Z');
  await expect.poll(async () => num(page, 'moves-now'), { timeout: 60_000 }).toBeLessThan(before - 9);
  expect(await num(page, 'moves-now')).toBeGreaterThan(before - 11);
});

test('setup lab: a rear bar on B loosens the car, the yaw moment diagram draws, and the lap time tab scores it', async ({ page }) => {
  test.setTimeout(420_000);
  await openExample(page);
  await page.getByTestId('tab-lab').click();
  const kpis = page.getByTestId('lab-kpis');
  await expect(kpis).toBeVisible({ timeout: 180_000 });
  const row = (label: string) => kpis.locator('tr', { hasText: label });
  // A and B start the same
  await expect(row('Roll gradient').locator('td').nth(3)).toHaveText('0');
  await page.evaluate(() => { (window as any).__lab.setKnob('b', 'arb_rear', 400); });
  // more rear roll stiffness: less roll, less of the load transfer at the front
  await expect.poll(async () => parseFloat((await row('Roll gradient').locator('td').nth(3).textContent()) ?? '0'), { timeout: 60_000 }).toBeLessThan(-0.02);
  await expect.poll(async () => parseFloat((await row('Lateral load transfer, front').locator('td').nth(3).textContent()) ?? '0'), { timeout: 60_000 }).toBeLessThan(-2);
  await expect(row('Rear roll stiffness').locator('td').nth(3)).toHaveText('+400');
  await expect(page.getByTestId('lab-charts').locator('svg.chart')).toHaveCount(4);
  await page.getByTestId('lab-ymd-tab').click();
  await expect(page.getByTestId('lab-ymd-a').locator('path, polyline').first()).toBeAttached({ timeout: 60_000 });
  await expect(page.getByTestId('lab-ymd-b')).toBeVisible();

  await page.getByTestId('tab-laptime').click();
  await expect(page.getByTestId('lap-time')).toBeVisible();
  await page.getByTestId('quick-run').click();
  const table = page.getByTestId('quick-table');
  await expect(table).toBeVisible({ timeout: 240_000 });
  for (const ev of ['Acceleration', 'Skidpad', 'Autocross', 'Endurance']) await expect(table.getByText(ev, { exact: false }).first()).toBeVisible();
  await expect(page.getByTestId('quick-total')).toHaveText(/\d+(\.\d)? of 450/);
});

test('safety factors of the links, heave springs and bar sizing', async ({ page }) => {
  test.setTimeout(300_000);
  await openExample(page);
  await page.getByTestId('bottom-forces').click();
  await page.getByTestId('forces-strength').click();
  const table = page.getByTestId('strength-table');
  await expect(table).toBeVisible();
  await expect(table.locator('tbody tr')).toHaveCount(12);
  const row = table.locator('tr[data-member="front-pushrod"]');
  await expect(row).toContainText('example tube');
  const before = parseFloat((await row.getByTestId('sf-min').locator('b').textContent()) ?? '0');
  expect(before).toBeGreaterThan(1);
  // the car's own, thinner tube: no longer an example, and a lower factor that buckling governs
  await row.getByTestId('tube-od').fill('10');
  await row.getByTestId('tube-od').press('Tab');
  await expect(row).not.toContainText('example tube');
  await expect.poll(async () => parseFloat((await row.getByTestId('sf-min').locator('b').textContent()) ?? '99'), { timeout: 30_000 }).toBeLessThan(before);
  await expect(row.getByTestId('sf-min')).toContainText('buckling');

  await page.getByTestId('tab-lab').click();
  const kpis = page.getByTestId('lab-kpis');
  await expect(kpis).toBeVisible({ timeout: 180_000 });
  const cell = (label: string) => kpis.locator('tr', { hasText: label }).locator('td').nth(3);
  await page.evaluate(() => { (window as any).__lab.setKnob('b', 'heave_front', 60); (window as any).__lab.setKnob('b', 'arb_rear', 300); });
  // a heave spring: stiffer in heave (less sink under the wing), the same in roll stiffness
  await expect.poll(async () => parseFloat((await cell('Ride height lost to downforce, front').textContent()) ?? '0'), { timeout: 90_000 }).toBeLessThan(-0.2);
  await expect(cell('Front roll stiffness')).toHaveText('0');
  await page.getByTestId('bar-size').click();
  const bars = page.getByTestId('bar-table');
  await expect(bars).toBeVisible({ timeout: 30_000 });
  await expect(bars.locator('tbody tr').first()).toContainText('Solid');
  expect(await bars.locator('tbody tr').count()).toBeGreaterThan(3);
});


test('camber and ride height are typed knobs of the lab, sent on as the alignment of the car, and steps of the lap time study', async ({ page }) => {
  test.setTimeout(600_000);
  await openExample(page);
  await page.evaluate(async () => { await fetch('/api/sim/setup', { method: 'POST', headers: { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' }, body: JSON.stringify({ reset: true }) }); });
  await page.getByTestId('tab-lab').click();
  await expect(page.getByTestId('lab-kpis')).toBeVisible({ timeout: 180_000 });
  // typed knobs: a field per setup and no slider; the example tyre has no pressure terms, so pressure is explained, not offered
  await expect(page.getByTestId('lab-typed-head')).toBeVisible();
  const camB = page.getByTestId('lab-b-camber_front');
  await expect(camB).toHaveValue('0');
  await expect(page.getByTestId('lab-b-camber_front-slider')).toHaveCount(0);
  await expect(page.getByTestId('lab-b-spring_front-slider')).toHaveCount(1);
  await expect(page.getByTestId('lab-b-pressure')).toHaveCount(0);
  await expect(page.getByTestId('lab-typed-note')).toContainText('inflation pressure terms');

  // 2 degrees of negative camber on the front of B: the wheels run at it, and the shims are named
  await camB.fill('-2');
  await camB.press('Enter');
  await expect(page.getByTestId('lab-alignment-b')).toContainText('front camber shims', { timeout: 180_000 });
  const camber = (side: string) => page.evaluate((sd) => (window as any).__lab.get().result[sd].points[0].camber_deg[0] as number, side);
  expect((await camber('b')) - (await camber('a'))).toBeCloseTo(2.0, 1);
  await expect(page.getByTestId('lab-alignment-a')).toHaveCount(0);
  // a value out of the knob's range is brought back into it
  const rideA = page.getByTestId('lab-a-ride_rear');
  await rideA.fill('-80');
  await rideA.press('Enter');
  await expect(rideA).toHaveValue('-30');
  // Ctrl+Z takes the ride height back (one step), the camber of B stays
  await page.locator('body').click({ position: { x: 5, y: 300 } });
  await page.keyboard.press('Control+z');
  await expect(page.getByTestId('lab-a-ride_rear')).toHaveValue('0');
  await expect(page.getByTestId('lab-b-camber_front')).toHaveValue('-2');

  // sent to the Simulation: the camber is set on the car's alignment (its shims), which the simulation runs
  await expect.poll(() => page.evaluate(() => (window as any).__lab.get().busy.a || (window as any).__lab.get().busy.b), { timeout: 120_000 }).toBe(false);
  await page.getByTestId('lab-send-b').click();
  await expect(page.getByTestId('lab-message')).toContainText('1 alignment value set on the car', { timeout: 180_000 });
  await expect.poll(() => page.evaluate(() => (window as any).__lab.get().base.camber_front as number), { timeout: 120_000 }).toBeCloseTo(-2, 1);
  expect(await page.evaluate(() => (window as any).__store.get().undo.slice(-1)[0].kind)).toBe('alignment');
  // undone, the car is as drawn again
  await page.getByTestId('undo').click();
  await expect.poll(() => page.evaluate(() => (window as any).__lab.get().base.camber_front as number), { timeout: 120_000 }).toBeCloseTo(0, 1);

  // the lap time study: the typed steps are off until ticked; ticked, they are rows of the table. The request is
  // cut down to one usual step here, so the test times two variants, not fourteen.
  await page.getByTestId('tab-laptime').click();
  await expect(page.getByTestId('lap-time')).toBeVisible();
  await expect(page.getByTestId('quick-step-camber_front')).toHaveCount(0);
  await page.getByTestId('quick-geo-on').check();
  await expect(page.getByTestId('quick-step-camber_front')).toHaveValue('-0.5');
  await page.getByTestId('quick-step-camber_front').fill('-1');
  for (const id of ['camber_rear', 'ride_front', 'ride_rear']) await page.getByTestId(`quick-step-${id}`).fill('');
  let sent: any = null;
  await page.route('**/api/quick/sensitivity', async (route) => {
    sent = route.request().postDataJSON();
    await route.continue({ postData: JSON.stringify({ ...sent, steps: ['mass'] }) });
  });
  await page.getByTestId('quick-sens-invite').click();
  const table = page.getByTestId('quick-sens-table');
  await expect(table).toBeVisible({ timeout: 400_000 });
  expect(sent.extra_steps).toEqual(['camber_front', 'pressure']);
  expect(sent.step_sizes).toEqual({ camber_front: -1, pressure: 10 });
  await expect(page.getByTestId('sens-camber_front')).toContainText('-1 deg');
  await expect(page.getByTestId('sens-camber_front').locator('td.val').first()).toHaveText(/^[+-]?\d+\.\d{3}$/);
  await expect(page.getByTestId('sens-mass')).toContainText('+10 kg');
  await expect(page.getByTestId('sens-pressure')).toContainText('no inflation pressure terms');
  await page.unroute('**/api/quick/sensitivity');
});
