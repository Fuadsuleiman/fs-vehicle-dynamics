// 0.4.0: the numbers without a hand calculation (Car numbers, Steering, What moves this), the Setup lab with front and
// rear anti-roll bars side by side, and the Lap time tab (docs/numbers.md, docs/setup_lab.md, docs/quicklap.md).
import { expect, test, type Page } from '@playwright/test';

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.openDialog || s.start || s.model; }, null, { timeout: 120_000 });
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
