// The start screen (each card, recent projects, examples) and the guided tour (mouse and keyboard, small window,
// both themes), each against a private engine with no car open (tests/fresh-engine.ts).
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { freshEngine, SUSPKIN, tmpDir, type Engine } from './fresh-engine';

const FRONT = path.join(SUSPKIN, 'data/examples/generic_fs_car/front.yaml');
const REAR = path.join(SUSPKIN, 'data/examples/generic_fs_car/rear.yaml');
const STEP = path.join(SUSPKIN, 'data/examples/generic_fs_car_cad/car.step');

let eng: Engine;
// the spotlight moves without animation, so its box can be measured at once
test.use({ reducedMotion: 'reduce' });
test.beforeEach(async () => { eng = await freshEngine(); });
test.afterEach(() => eng?.stop());

const store = (page: Page) => page.evaluate(() => { const s = (window as any).__store.get(); return { model: s.model?.name ?? null, start: s.start, tour: s.tour, offer: s.tourOffer, cad: !!s.cad }; });
const opened = (page: Page, name: string) => page.waitForFunction((n) => { const s = (window as any).__store.get();
  return s.model?.name === n && s.readoutSource[s.active] === 'exact'; }, name, { timeout: 120_000 });

async function launch(page: Page) {
  await page.goto(eng.url);
  await expect(page.getByTestId('start-screen')).toBeVisible();
}

test('launch shows the start screen, not the open dialog; File and the ribbon still reach Open a car', async ({ page }) => {
  await launch(page);
  const s = page.getByTestId('start-screen');
  await expect(s.getByRole('heading', { name: 'suspkin' })).toBeVisible();
  for (const c of ['card-new', 'card-open', 'card-step']) await expect(page.getByTestId(c)).toBeVisible();
  await expect(page.getByTestId('recent-projects')).toContainText('Recent projects');
  await expect(page.getByTestId('recent-empty')).toBeVisible();
  await expect(page.getByTestId('examples')).toContainText('Examples to explore');
  await expect(page.getByTestId('example-generic_fs_car')).toBeVisible();
  await expect(s.getByRole('region', { name: 'What you can do' })).toContainText('Simulation');
  expect(await page.evaluate(() => (window as any).__store.get().openDialog)).toBe(false);
  // the first card has the focus; Tab moves through the cards
  await expect(page.getByTestId('card-new')).toBeFocused();
  await page.keyboard.press('Tab');
  await expect(page.getByTestId('card-open')).toBeFocused();
  // File, Open car: the old dialog, closable with Escape back to the start screen
  await page.getByTestId('file-menu').click();
  await expect(page.getByTestId('fm-start')).toBeFocused();
  await page.keyboard.press('ArrowDown');
  await expect(page.getByTestId('fm-open')).toBeFocused();
  await page.keyboard.press('Enter');
  await expect(page.getByRole('dialog', { name: 'Open a car' })).toBeVisible();
  await expect(page.getByTestId('start-screen')).toBeHidden();
  await page.getByRole('dialog', { name: 'Open a car' }).getByRole('textbox').first().focus();
  await page.keyboard.press('Escape');
  await expect(page.getByRole('dialog', { name: 'Open a car' })).toBeHidden();
  await expect(page.getByTestId('start-screen')).toBeVisible();
  // the title bar's Open a car too
  await page.getByRole('button', { name: 'Open a car' }).click();
  await expect(page.getByRole('dialog', { name: 'Open a car' })).toBeVisible();
  await page.getByRole('dialog', { name: 'Open a car' }).getByRole('button', { name: 'Close' }).click();
  // the workspace behind the start screen is inert
  expect(await page.evaluate(() => (document.querySelector('.ribbon') as any).inert)).toBe(true);
  // an example opens from the smaller section and the start screen goes away
  await page.getByTestId('example-generic_fs_car').click();
  await opened(page, 'generic FS car');
  await expect(page.getByTestId('start-screen')).toBeHidden();
  // File, Start screen brings it back over the open car; Escape returns to the car
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-start').click();
  await expect(page.getByTestId('start-screen')).toBeVisible();
  await page.getByTestId('start-close').focus();
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('start-screen')).toBeHidden();
});

test('New car from hardpoints: a front and rear pair, the template copy, and errors shown', async ({ page }) => {
  await launch(page);
  await page.getByTestId('card-new').press('Enter');
  const d = page.getByTestId('new-car-dialog');
  await expect(d).toBeVisible();
  // a file that does not exist: the engine's message is shown in the dialog
  await page.getByTestId('new-front').fill('/no/such/front.yaml');
  await page.getByTestId('new-rear').fill(REAR);
  await page.getByTestId('new-open-pair').click();
  await expect(page.getByTestId('new-error')).toBeVisible();
  await expect(page.getByTestId('new-error')).not.toBeEmpty();
  // Browse fills the field (a path field in the browser)
  await page.getByTestId('new-front-browse').click();
  await page.getByTestId('path-field').fill(FRONT);
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('new-front')).toHaveValue(FRONT);
  await page.getByTestId('new-open-pair').click();
  await opened(page, 'front + rear');
  await expect(page.getByTestId('start-screen')).toBeHidden();

  // the template: copied to a project file the user names, then opened
  const dir = tmpDir('template-');
  const target = path.join(dir, 'my_car.yaml');
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-start').click();
  await page.getByTestId('card-new').click();
  await page.getByTestId('new-template').click();
  await expect(page.getByTestId('path-field')).toHaveValue('my_car.yaml');
  // a relative path is refused with a message
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('new-error')).toContainText('full path');
  await page.getByTestId('new-template').click();
  await page.getByTestId('path-field').fill(target);
  await page.getByTestId('path-field').press('Enter');
  await opened(page, 'my_car');
  for (const f of ['my_car.yaml', 'my_car_front.yaml', 'my_car_rear.yaml']) expect(fs.existsSync(path.join(dir, f))).toBe(true);
  const rec = await page.evaluate(() => JSON.parse(localStorage.getItem('suspkin.recentProjects')!));
  expect(rec[0].name).toBe('my_car');
  expect(rec[1].name).toBe('front + rear');
});

test('Open project: the path dialog, and a missing file reported', async ({ page }) => {
  const dir = tmpDir('open-');
  const proj = path.join(dir, 'p.yaml');
  const r = await page.request.post(`${eng.base}/api/new_from_template`, { headers: { 'X-Suspkin-Token': 'fresh' }, data: { path: proj } });
  expect(r.ok()).toBeTruthy();
  await launch(page);
  await page.getByTestId('card-open').click();
  await page.getByTestId('path-field').fill(path.join(dir, 'gone.yaml'));
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('start-error')).toBeVisible();
  await expect(page.getByTestId('start-error')).toContainText('gone.yaml');
  // cancelling is not an error
  await page.getByTestId('card-open').click();
  await page.getByRole('dialog', { name: 'Open project' }).getByRole('button', { name: 'Cancel' }).click();
  await expect(page.getByTestId('start-error')).toBeHidden();
  await page.getByTestId('card-open').click();
  await page.getByTestId('path-field').fill(proj);
  await page.getByTestId('path-ok').click();
  await opened(page, 'p');
});

test('Import from STEP: unavailable CAD support is explained, with the hardpoint route', async ({ page }) => {
  await page.route('**/api/health', async (route) => {
    const res = await route.fetch();
    await route.fulfill({ response: res, json: { ...(await res.json()), cad: false } });
  });
  await launch(page);
  await expect(page.getByTestId('card-step')).toContainText('Not available in this installation');
  await page.getByTestId('card-step').click();
  await expect(page.getByTestId('step-unavailable')).toContainText('not available');
  await expect(page.getByTestId('step-dialog')).toContainText('New car from hardpoints');
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('step-dialog')).toBeHidden();
  await expect(page.getByTestId('card-step')).toBeFocused();
  await page.getByTestId('card-step').click();
  await page.getByTestId('step-to-hardpoints').click();
  await expect(page.getByTestId('new-car-dialog')).toBeVisible();
});

test('Import from STEP: the parts load around the template car; a bad file is reported', async ({ page }) => {
  await launch(page);
  const avail = await page.evaluate(async () => { for (let i = 0; i < 50 && (window as any).__store.get().cadAvailable === null; i++) await new Promise((r) => setTimeout(r, 100)); return (window as any).__store.get().cadAvailable; });
  test.skip(avail !== true, 'this engine cannot read STEP files');
  await page.getByTestId('card-step').click();
  await page.getByTestId('step-file').fill(path.join(SUSPKIN, 'data/examples/no_such.step'));
  await page.getByTestId('step-load').click();
  // the car opens; the STEP failure is then a notice over the workspace
  await expect(page.getByTestId('notice')).toContainText('did not load', { timeout: 120_000 });
  await page.getByRole('button', { name: 'Close the message' }).click();
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-start').click();
  await page.getByTestId('card-step').click();
  await page.getByTestId('step-file').fill(STEP);
  await page.getByTestId('step-load').click();
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 180_000 });
  expect((await store(page)).model).toBe('generic FS car');
  await expect(page.getByTestId('start-screen')).toBeHidden();
});

test('Recent projects: newest first, missing files flagged, removable, and open', async ({ page }) => {
  const dir = tmpDir('recent-');
  const a = path.join(dir, 'a.yaml');
  const r = await page.request.post(`${eng.base}/api/new_from_template`, { headers: { 'X-Suspkin-Token': 'fresh' }, data: { path: a } });
  expect(r.ok()).toBeTruthy();
  const rows = [{ path: path.join(dir, 'moved.yaml'), name: 'moved car', time: '2026-11-11T10:00:00Z' },
    { path: a, name: 'a', time: '2026-11-10T10:00:00Z' }];
  await page.addInitScript((v) => { if (!sessionStorage.getItem('seeded')) { localStorage.setItem('suspkin.recentProjects', v); sessionStorage.setItem('seeded', '1'); } }, JSON.stringify(rows));
  await launch(page);
  const items = page.getByTestId('recent-project');
  await expect(items).toHaveCount(2);
  await expect(items.nth(0)).toContainText('moved car');
  await expect(page.getByTestId('recent-missing')).toHaveCount(1);
  await expect(page.locator('.rlist li').nth(0)).toContainText('File not found');
  // a missing file says why instead of failing silently
  await items.nth(0).click();
  await expect(page.getByTestId('start-error')).toContainText('moved or deleted');
  // remove it with the keyboard
  await page.getByRole('button', { name: 'Remove moved car from the list' }).focus();
  await page.keyboard.press('Enter');
  await expect(items).toHaveCount(1);
  await items.nth(0).focus();
  await page.keyboard.press('Enter');
  await opened(page, 'a');
  // storage that throws only loses the list
  await page.evaluate(() => { Storage.prototype.getItem = () => { throw new Error('blocked'); }; });
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-start').click();
  await expect(page.getByTestId('recent-empty')).toBeVisible();
});

async function walkTour(page: Page, keys: boolean) {
  const card = page.getByTestId('tour-card');
  await expect(card).toBeVisible();
  await expect(page.getByTestId('tour-next')).toBeFocused();
  const ids: string[] = [];
  const vw = page.viewportSize()!;
  for (let i = 0; i < 8; i++) {
    await expect(page.getByTestId('tour-count')).toHaveText(`Step ${i + 1} of 8`);
    ids.push((await card.getAttribute('data-step'))!);
    // the spotlight is on screen and the card does not cover it and stays inside the window
    await page.waitForTimeout(200);
    const spot = (await page.getByTestId('tour-spot').boundingBox())!;
    const c = (await card.boundingBox())!;
    expect(spot.width).toBeGreaterThan(10);
    expect(c.x).toBeGreaterThanOrEqual(0); expect(c.y).toBeGreaterThanOrEqual(0);
    expect(c.x + c.width).toBeLessThanOrEqual(vw.width + 0.5); expect(c.y + c.height).toBeLessThanOrEqual(vw.height + 0.5);
    const overlap = Math.max(0, Math.min(spot.x + spot.width, c.x + c.width) - Math.max(spot.x, c.x)) * Math.max(0, Math.min(spot.y + spot.height, c.y + c.height) - Math.max(spot.y, c.y));
    // a region with no room beside it (the 3D view in a small window) may lose a sliver
    expect(overlap / (spot.width * spot.height), `step ${ids[i]}: spot ${JSON.stringify(spot)} card ${JSON.stringify(c)}`).toBeLessThan(0.05);
    if (i === 1) {
      // Back returns, Next goes on
      if (keys) await page.keyboard.press('ArrowLeft'); else await page.getByTestId('tour-back').click();
      await expect(page.getByTestId('tour-count')).toHaveText('Step 1 of 8');
      if (keys) await page.keyboard.press('ArrowRight'); else await page.getByTestId('tour-next').click();
      await expect(page.getByTestId('tour-count')).toHaveText('Step 2 of 8');
    }
    if (i === 7) await expect(page.getByTestId('tour-next')).toHaveText('Done');
    if (keys) await page.keyboard.press('ArrowRight'); else await page.getByTestId('tour-next').click();
  }
  await expect(card).toBeHidden();
  expect(ids).toEqual(['file', 'kinematics', 'tabs', 'tree', 'view', 'props', 'results', 'status']);
  expect(await page.evaluate(() => localStorage.getItem('suspkin.tourDone'))).toBe('true');
}

test('the tour is offered once after the first car opens, and runs with the mouse', async ({ page }) => {
  await launch(page);
  await page.getByTestId('example-generic_fs_car').click();
  await opened(page, 'generic FS car');
  await expect(page.getByTestId('tour-offer')).toBeVisible();
  await page.getByTestId('tour-offer-yes').click();
  await walkTour(page, false);
  // not offered again
  await page.reload();
  await opened(page, 'generic FS car');
  await page.waitForTimeout(500);
  await expect(page.getByTestId('tour-offer')).toBeHidden();
  // the title bar's help button starts it again; Skip closes it
  await page.getByTestId('help-tour').click();
  await expect(page.getByTestId('tour-card')).toBeVisible();
  await page.getByTestId('tour-skip').click();
  await expect(page.getByTestId('tour')).toBeHidden();
  // File, Help, Guided tour
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-tour').click();
  await expect(page.getByTestId('tour-card')).toBeVisible();
});

for (const theme of ['light', 'dark'] as const) {
  test(`the tour with the keyboard at 1024 x 640, ${theme} theme: F1 with no car opens the example first`, async ({ page }) => {
    await page.setViewportSize({ width: 1024, height: 640 });
    await page.addInitScript((t) => { try { localStorage.setItem('suspkin.theme', JSON.stringify(t)); localStorage.setItem('suspkin.tourOffered', 'true'); } catch { /* */ } }, theme);
    await launch(page);
    expect(await page.evaluate(() => document.documentElement.dataset.theme)).toBe(theme);
    await page.getByTestId('card-open').focus();
    await page.keyboard.press('F1');
    await opened(page, 'generic FS car');
    await expect(page.getByTestId('tour-card')).toBeVisible();
    await expect(page.getByTestId('tour-card')).toHaveAttribute('aria-modal', 'true');
    // Tab stays in the card
    await page.keyboard.press('Tab');
    await expect(page.getByTestId('tour-skip')).toBeFocused();
    await page.keyboard.press('Shift+Tab');
    await expect(page.getByTestId('tour-next')).toBeFocused();
    // F (fit) and other workspace keys wait while the tour is open
    await page.keyboard.press('f');
    await expect(page.getByTestId('tour-card')).toBeVisible();
    await walkTour(page, true);
    // Escape closes and gives the focus back
    await page.getByTestId('help-tour').focus();
    await page.keyboard.press('F1');
    await expect(page.getByTestId('tour-card')).toBeVisible();
    await page.keyboard.press('Escape');
    await expect(page.getByTestId('tour')).toBeHidden();
    await expect(page.getByTestId('help-tour')).toBeFocused();
    await page.screenshot({ path: path.join(tmpDir('tour-shot-'), `tour-${theme}.png`) });
  });
}

test('a failure to list the examples is shown', async ({ page }) => {
  await page.route('**/api/examples', (route) => route.fulfill({ status: 500, json: { error: 'disk not readable' } }));
  await launch(page);
  await expect(page.getByTestId('examples-error')).toContainText('disk not readable');
  // and the tour says why it cannot start without a car
  await page.keyboard.press('F1');
  await expect(page.getByTestId('notice')).toContainText('no example car');
  await page.getByTestId('notice').getByRole('button', { name: 'Close the message' }).click();
  await expect(page.getByTestId('notice')).toBeHidden();
});
