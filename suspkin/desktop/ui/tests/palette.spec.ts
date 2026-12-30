// "Find anything" (Ctrl+K): the list of every place and command, filtered by what is typed.
import { expect, test, type Page } from '@playwright/test';

async function openCar(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => (window as any).__store.get().model?.name !== 'generic FS car')) {
    if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId('example-generic_fs_car').click();
  }
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.evaluate(() => (window as any).__store.set({ start: false, tab: 'kinematics', bottom: 'curves' }));
}

const state = (page: Page) => page.evaluate(() => { const s = (window as any).__store.get(); return { tab: s.tab, bottom: s.bottom, strength: s.strengthView, theme: s.theme }; });

test('the words a user thinks in lead to the panel that holds the number', async ({ page }) => {
  await openCar(page);
  const pal = page.getByTestId('palette');
  const input = page.getByTestId('palette-input');
  const first = page.getByTestId('palette-item').first();
  // Ctrl+K opens it with the field focused and everything listed
  await page.keyboard.press('Control+k');
  await expect(pal).toBeVisible();
  await expect(input).toBeFocused();
  expect(await page.getByTestId('palette-item').count()).toBeGreaterThan(30);
  for (const [typed, label, want] of [
    ['roll stiffness', 'Car numbers', { tab: 'kinematics', bottom: 'numbers' }],
    ['ackermann', 'Steering', { tab: 'kinematics', bottom: 'steering' }],
    ['buckling', 'Safety factors', { tab: 'kinematics', bottom: 'forces', strength: true }],
    ['anti roll bar', 'Setup lab', { tab: 'lab' }],
    ['lap', 'Lap time', { tab: 'laptime' }],
    ['wheel forces', 'Wheel forces on the replay', { tab: 'simulation' }],
  ] as const) {
    if (!(await pal.count())) await page.keyboard.press('Control+k');
    await input.fill(typed);
    await expect(first).toContainText(label);
    await expect(first).toHaveAttribute('aria-selected', 'true');
    await page.keyboard.press('Enter');
    await expect(pal).toHaveCount(0);
    expect(await state(page)).toMatchObject(want);
  }
});

test('keyboard and mouse: arrows move, Escape closes and gives the focus back, a click runs, nothing found says so', async ({ page }) => {
  await openCar(page);
  const btn = page.getByTestId('find-anything');
  await btn.click();
  const pal = page.getByTestId('palette');
  const items = page.getByTestId('palette-item');
  await expect(pal).toBeVisible();
  await expect(items.nth(0)).toHaveAttribute('aria-selected', 'true');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowDown');
  await expect(items.nth(2)).toHaveAttribute('aria-selected', 'true');
  await page.keyboard.press('ArrowUp');
  await expect(items.nth(1)).toHaveAttribute('aria-selected', 'true');
  await page.keyboard.press('ArrowUp');
  await page.keyboard.press('ArrowUp');                       // wraps to the last
  await expect(items.last()).toHaveAttribute('aria-selected', 'true');
  await expect(items.last()).toBeInViewport();
  // nothing found
  await page.getByTestId('palette-input').fill('qqqq');
  await expect(page.getByTestId('palette-empty')).toContainText('Nothing matches');
  await page.keyboard.press('Enter');                         // does nothing
  await expect(pal).toBeVisible();
  // Escape closes it and the button has the focus again
  await page.keyboard.press('Escape');
  await expect(pal).toHaveCount(0);
  await expect(btn).toBeFocused();
  // a click on a result runs it; a click outside closes
  await btn.click();
  await page.getByTestId('palette-input').fill('dark');
  await items.first().click();
  await expect(pal).toHaveCount(0);
  expect((await state(page)).theme).toBe('dark');
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'dark');
  await page.keyboard.press('Control+k');
  await page.getByTestId('palette-input').fill('light theme');
  await page.keyboard.press('Enter');
  expect((await state(page)).theme).toBe('light');
  await page.keyboard.press('Control+k');
  await page.mouse.click(20, 500);
  await expect(pal).toHaveCount(0);
});

test('with no car open only the commands that work without one are offered', async ({ page }) => {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  // the unit under test: the filter on the open car
  const n = await page.evaluate(async () => {
    const st = (window as any).__store;
    const had = st.get().model;
    st.set({ model: null });
    window.dispatchEvent(new KeyboardEvent('keydown', { key: 'k', ctrlKey: true }));
    await new Promise((r) => setTimeout(r, 200));
    const labels = [...document.querySelectorAll('[data-testid="palette-item"]')].map((e) => e.textContent ?? '');
    window.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape' }));
    document.querySelector<HTMLInputElement>('[data-testid="palette-input"]')?.dispatchEvent(new KeyboardEvent('keydown', { key: 'Escape', bubbles: true }));
    st.set({ model: had });
    return labels;
  });
  expect(n.some((l) => l.includes('Open a car'))).toBe(true);
  expect(n.some((l) => l.includes('Guided tour'))).toBe(true);
  expect(n.some((l) => l.includes('Car numbers') || l.includes('Save') || l.includes('Setup lab'))).toBe(false);
});
