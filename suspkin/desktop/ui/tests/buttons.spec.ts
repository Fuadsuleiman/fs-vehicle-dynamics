// Every button answers the pointer and does something: the start screen is ready at once and waits visibly while the
// engine starts, every button changes under the pointer, every ribbon button and tab can be clicked without an error,
// and Escape closes what a click opened wherever the keyboard focus is.
import { expect, test, type Locator, type Page } from '@playwright/test';
import { report, watch } from './diag';

const styleOf = (loc: Locator) => loc.evaluate((el) => { const c = getComputedStyle(el); return [c.backgroundColor, c.borderTopColor, c.color, c.boxShadow, c.opacity].join('|'); });

async function answersHover(page: Page, loc: Locator): Promise<boolean> {
  for (let attempt = 0; ; attempt++) {
    try {
      await page.mouse.move(2, 880);
      await page.waitForTimeout(170);
      const before = await styleOf(loc);
      await loc.hover({ timeout: 4000 });
      // the change is looked for over a second, not at one instant: a page that is drawing a heavy frame answers
      // the pointer a little later, and that is not a button without a hover state
      for (let k = 0; k < 8; k++) { await page.waitForTimeout(130); if (before !== (await styleOf(loc))) return true; }
      return false;
    } catch (e) {                                    // a table that was still filling: once more when it has settled
      if (attempt) throw e;
      await page.waitForTimeout(1200);
    }
  }
}
const labelOf = async (loc: Locator) => ((await loc.getAttribute('aria-label')) || (await loc.innerText().catch(() => '')) || (await loc.getAttribute('data-testid')) || '?').replace(/\s+/g, ' ').trim().slice(0, 40);

async function tidy(page: Page) {
  for (let i = 0; i < 3; i++) {
    if (!(await page.locator('[role="dialog"]:visible, .dialog:visible, .filemenu:visible, .tour-card:visible').count())) return;
    await page.keyboard.press('Escape');
    await page.waitForTimeout(250);
  }
}

async function start(page: Page) {
  await page.addInitScript(() => { try { localStorage.setItem('suspkin.tourOffered', 'true'); } catch { /* private mode */ } });
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => !(window as any).__store.get().booting, null, { timeout: 120_000 });
  const discard = (d: any) => void d.accept();
  page.on('dialog', discard);
  await page.evaluate(() => (window as any).__kin.closeCar?.());
  await page.evaluate(() => (window as any).__store.set({ start: true }));
  page.off('dialog', discard);
  await expect(page.getByTestId('start-screen')).toBeVisible();
}

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('start screen: it waits visibly while the engine starts, then every button answers and an example opens on the first click', async ({ page }) => {
  await start(page);
  // while the engine is starting nothing can be pressed, and the screen says why
  await page.evaluate(() => (window as any).__store.set({ booting: true, start: false }));
  await expect(page.getByTestId('boot-screen')).toBeVisible();
  await expect(page.getByTestId('start-screen')).toHaveCount(0);
  await expect(page.getByTestId('start-booting')).toBeVisible();
  await expect(page.getByTestId('card-open')).toBeDisabled();
  await expect(page.getByTestId('start-tour')).toBeDisabled();
  await page.evaluate(() => (window as any).__store.set({ booting: false, start: true }));
  await expect(page.getByTestId('start-booting')).toHaveCount(0);
  await expect(page.getByTestId('start-screen')).toBeVisible();
  await expect(page.getByTestId('card-open')).toBeEnabled();
  const quiet: string[] = [];
  const buttons = page.locator('.startscreen button:not(:disabled)');
  const n = await buttons.count();
  expect(n).toBeGreaterThan(5);
  for (let i = 0; i < n; i++) if (!(await answersHover(page, buttons.nth(i)))) quiet.push(await labelOf(buttons.nth(i)));
  expect(quiet, 'buttons of the start screen that do not change under the pointer').toEqual([]);
  // a hovered card does not move (a card that lifts under the pointer flickers at its edge and can lose the click)
  const card = page.getByTestId('card-open');
  await page.mouse.move(2, 880);
  const box0 = await card.boundingBox();
  await card.hover();
  await page.waitForTimeout(260);
  expect(await card.boundingBox()).toEqual(box0);
  // one click on an example opens it, and promptly
  const t0 = Date.now();
  await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && s.readoutSource.FL === 'exact'; }, null, { timeout: 60_000 });
  expect(Date.now() - t0).toBeLessThan(20_000);
  await expect(page.getByTestId('start-screen')).toHaveCount(0);
});

test('every tab and ribbon button answers the pointer and clicks without an error; Escape closes what opened', async ({ page }) => {
  test.setTimeout(600_000);
  const problems: string[] = [];
  let at = '';
  page.on('pageerror', (e) => problems.push(`${at}: page error ${e.message.slice(0, 120)}`));
  page.on('console', (m) => { if (m.type() === 'error' && /attribute|TypeError|ReferenceError|Uncaught/.test(m.text())) problems.push(`${at}: ${m.text().slice(0, 140)}`); });
  page.on('response', (r) => { if (r.url().includes('/api/') && r.status() >= 500) problems.push(`${at}: HTTP ${r.status()} ${r.url().replace(/^.*\/api\//, '/api/')}`); });
  await start(page);
  await page.getByTestId('example-generic_fs_car').click();
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && s.readoutSource.FL === 'exact'; }, null, { timeout: 60_000 });

  // Escape with the focus left on the button behind the dialog
  await page.locator('.ribbon .rb', { hasText: 'Car data' }).first().click();
  await expect(page.locator('.dialog')).toBeVisible();
  await page.locator('.dialog .phead').click();                  // focus on nothing in particular
  await page.keyboard.press('Escape');
  await expect(page.locator('.dialog')).toHaveCount(0);

  const tabs = await page.locator('.tabs button:not(.file)').allInnerTexts();
  expect(tabs).toEqual(['Kinematics', 'Checks', 'Setup lab', 'Lap time', 'Simulation', 'View']);
  let hovered = 0, clicked = 0;
  for (const tab of tabs) {
    const tabBtn = page.locator('.tabs button', { hasText: new RegExp(`^${tab}$`) });
    const go = async () => { await page.evaluate(() => (window as any).__store.set({ start: false })); await tabBtn.click(); await page.waitForTimeout(300); };
    await go();
    const n = await page.locator('.ribbon .rb').count();
    for (let i = 0; i < n; i++) {
      const rb = page.locator('.ribbon .rb').nth(i);
      if (!(await rb.isVisible().catch(() => false)) || (await rb.isDisabled().catch(() => true))) continue;
      at = `${tab} / ${await labelOf(rb)}`;
      if (!(await answersHover(page, rb))) problems.push(`${at}: no change under the pointer`);
      hovered++;
      if (/^(Run|Stop)\b/i.test(await labelOf(rb))) continue;      // the runs have their own tests
      await rb.click({ timeout: 4000 }).catch((e) => problems.push(`${at}: click failed, ${String(e).split('\n')[0].slice(0, 100)}`));
      clicked++;
      await page.waitForTimeout(350);
      // a sweep video that the click started is left to finish: the audit is of the buttons, not of the page while
      // it draws and encodes a few hundred frames
      // (Record view runs until it is stopped: the same button stops it)
      if (await page.evaluate(() => (window as any).__store.get().recording === 'animation')) await rb.click({ timeout: 4000 }).catch(() => null);
      await page.waitForFunction(() => !(window as any).__store.get().recording, null, { timeout: 240_000 }).catch(() => problems.push(`${at}: the recording did not end`));
      await tidy(page);
      if (await page.locator('[role="dialog"]:visible, .dialog:visible').count()) problems.push(`${at}: Escape did not close what opened`);
      await go();
    }
  }
  // the result tabs of Kinematics and the buttons of each
  await page.locator('.tabs button', { hasText: /^Kinematics$/ }).click();
  const bt = await page.locator('.results .ptabs button').count();
  expect(bt).toBe(10);
  for (let i = 0; i < bt; i++) {
    const t = page.locator('.results .ptabs button').nth(i);
    at = `bottom tab ${await labelOf(t)}`;
    if ((await t.getAttribute('aria-selected')) !== 'true' && !(await answersHover(page, t))) problems.push(`${at}: no change under the pointer`);
    await t.click();
    await page.waitForTimeout(1200);
    const inner = page.locator('.results button:not([role="tab"]):not(:disabled):visible');
    const m = Math.min(await inner.count(), 14);
    for (let j = 0; j < m; j++) { hovered++; if (!(await answersHover(page, inner.nth(j)))) problems.push(`${at} / ${await labelOf(inner.nth(j))}: no change under the pointer`); }
  }
  expect(problems, `${hovered} buttons hovered, ${clicked} clicked`).toEqual([]);
  expect(hovered).toBeGreaterThan(70);
  expect(clicked).toBeGreaterThan(35);
});
