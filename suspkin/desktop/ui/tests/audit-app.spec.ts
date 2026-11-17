// Regression tests of the independent app review, end to end against the real engine (see playwright.config.ts):
// the Properties precision and frame label, stale clearance sweeps, keyboard access, the geometry a simulation
// runs, Windows paths in the Simulation tab, full paths in the path dialog and the report's overwrite prompt.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SUSPKIN = path.resolve(__dirname, '../../..');
const GENERIC = path.join(SUSPKIN, 'data/examples/generic_fs_car');
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });
const TOKEN = 'e2e';

async function api(page: Page, p: string, body?: unknown) {
  const r = body === undefined
    ? await page.request.get(p, { headers: { 'X-Suspkin-Token': TOKEN } })
    : await page.request.post(p, { headers: { 'X-Suspkin-Token': TOKEN }, data: body });
  expect(r.ok(), await r.text()).toBeTruthy();
  return r.json();
}

/** Open a car through the API, then reload the app (it reopens the car the engine has open). */
async function open(page: Page, body: Record<string, string>) {
  await api(page, '/api/open', body);
  await page.goto('about:blank');
  await page.goto('/#token=' + TOKEN);
  await page.waitForFunction(() => { const s = (window as any).__store.get();
    return s.model && s.readoutSource.FL === 'exact' && s.readoutSource[s.active] === 'exact'; }, null, { timeout: 120_000 });
}

const st = (page: Page) => page.evaluate(() => (window as any).__store.get());

/** The generic car copied to a new folder: a front point with 4 decimals and a rear file in another origin
 * (origin_offset x 100 mm, so the rear axle offset is x 100 mm). */
function tmpCar(strict = false): string {
  fs.mkdirSync(path.join(__dirname, '../test-results'), { recursive: true });
  const dir = fs.mkdtempSync(path.join(__dirname, '../test-results', 'audit-car-'));
  const front = fs.readFileSync(path.join(GENERIC, 'front.yaml'), 'utf8');
  expect(front).toContain('TRI: [-75.0, 240.0, 136.71]');
  fs.writeFileSync(path.join(dir, 'front.yaml'), front.replace('TRI: [-75.0, 240.0, 136.71]', 'TRI: [-75.0, 240.0, 136.7123]'));
  const rear = fs.readFileSync(path.join(GENERIC, 'rear.yaml'), 'utf8');
  const o = "origin: 'ground, centreline, front axle line'}";
  expect(rear).toContain(o);
  fs.writeFileSync(path.join(dir, 'rear.yaml'), rear.replace(o, "origin: 'ground, centreline, front axle line', origin_offset: [100, 0, 0]}"));
  let proj = fs.readFileSync(path.join(GENERIC, 'project.yaml'), 'utf8');
  if (strict) {                 // a limits file that flags every link as short: findings in every area of links
    fs.writeFileSync(path.join(dir, 'th.yaml'), 'short_link_warning_mm: 1000.0\n');
    proj += 'check_thresholds: th.yaml\n';
  }
  fs.writeFileSync(path.join(dir, 'project.yaml'), proj);
  return path.join(dir, 'project.yaml');
}

test('properties: Enter on an unchanged field edits nothing, values show enough decimals, the frame label names the x offset', async ({ page }) => {
  await open(page, { path: tmpCar() });
  await page.evaluate(() => (window as any).__store.set({ selection: { type: 'point', corner: 'FL', key: 'TRI' }, active: 'FL' }));
  const z = page.getByTestId('pos-z');
  await expect(z).toHaveValue('136.7123');                          // never rounded to 136.71
  await expect(page.getByTestId('pos-x')).toHaveValue('-75.000');   // at least 3 decimals
  const g0 = (await st(page)).model.generation;
  await z.focus();
  await z.press('Enter');
  await page.waitForTimeout(800);
  let s = await st(page);
  expect(s.model.generation).toBe(g0);
  expect(s.model.edited).toBe(false);
  expect(s.model.axles.front.points.TRI.xyz[2]).toBe(136.7123);
  // the same number typed with fewer zeros is no edit either; a new value is
  await z.focus(); await z.fill('136.71230'); await z.press('Enter');
  await page.waitForTimeout(500);
  expect((await st(page)).model.edited).toBe(false);
  await z.focus(); await z.fill('137.5'); await z.press('Enter');
  await page.waitForFunction(() => (window as any).__store.get().model.edited, null, { timeout: 60_000 });
  s = await st(page);
  expect(s.model.axles.front.points.TRI.xyz[2]).toBe(137.5);
  // a rear point: the frame label names the x offset of the axle (here from the rear file's origin)
  await page.evaluate(() => (window as any).__store.set({ selection: { type: 'point', corner: 'RL', key: 'WC' }, active: 'RL' }));
  await expect(page.getByTestId('pos-frame')).toContainText('axle offset x 100.0 mm');
  await page.screenshot({ path: path.join(SHOTS, 'audit-properties-frame.png') });
});

test('clearance: the sweep minima are dropped after a rack change or an edit, and the label follows', async ({ page }) => {
  await open(page, { example: 'generic_fs_car' });
  await page.getByTestId('bottom-clearance').click();
  await expect(page.getByTestId('clr-row').first()).toBeVisible();
  const label = page.getByTestId('clr-sweep-label');
  // the tab opens with a sweep at the current rack
  await expect(page.locator('[data-testid=clr-min]').first()).not.toHaveText('-', { timeout: 120_000 });
  await expect(label).toContainText('Sweep: bump');
  await expect(label).toContainText('at rack 0.0 mm');
  // a rack change: the minima belonged to rack 0
  await page.getByTestId('motion-steer').click();
  const v = page.getByTestId('slider-value');
  await v.fill('5');
  await v.press('Enter');
  await page.waitForFunction(() => Math.abs((window as any).__store.get().rack - 5) < 1e-6, null, { timeout: 60_000 });
  await expect(label).toHaveText('Current pose');
  for (const t of await page.locator('[data-testid=clr-min]').allTextContents()) expect(t).toBe('-');
  // a new sweep at this rack, then an edit
  await page.getByTestId('clr-sweep').click();
  await expect(label).toContainText('at rack 5.0 mm', { timeout: 120_000 });
  await page.evaluate(async () => {
    const p = (window as any).__store.get().model.axles.front.points.PO.xyz;
    await (window as any).__kin.edit('front', 'PO', [p[0], p[1] - 15, p[2]]);
  });
  await page.waitForFunction(() => (window as any).__store.get().model.edited, null, { timeout: 60_000 });
  await expect(label).toHaveText('Current pose');
  await expect.poll(async () => (await page.locator('[data-testid=clr-min]').allTextContents()).every((t) => t === '-')).toBeTruthy();
});

test('keyboard: model tree rows, finding and area rows and the view-cube faces', async ({ page }) => {
  await open(page, { path: tmpCar(true) });
  // the tree: Tab from the search field reaches the first row; Down moves; Enter selects
  const fl = page.getByTestId('tree-FL');
  await expect(fl).toHaveAttribute('tabindex', '0');
  await expect(fl).toHaveAttribute('role', 'treeitem');
  await page.getByLabel('Find in model').focus();
  await page.keyboard.press('Tab');
  expect(await page.evaluate(() => document.activeElement?.getAttribute('role'))).toBe('treeitem');
  await fl.focus();
  await page.keyboard.press('Enter');
  expect((await st(page)).selection).toEqual({ type: 'corner', corner: 'FL' });
  await page.keyboard.press('ArrowDown');
  const id = await page.evaluate(() => document.activeElement?.getAttribute('data-testid'));
  expect(id).toMatch(/^tree-FL-/);
  await page.keyboard.press(' ');
  const sel = (await st(page)).selection;
  expect(sel.type).toBe('point');
  expect(`tree-FL-${sel.key}`).toBe(id);
  await page.keyboard.press('ArrowUp');
  await page.keyboard.press('ArrowLeft');                          // closes the corner
  await expect(page.getByTestId(id!)).toHaveCount(0);
  await page.keyboard.press('ArrowRight');
  await expect(page.getByTestId(id!)).toHaveCount(1);
  // the view cube: Enter on the top face looks down
  const top = page.getByTestId('cube-top');
  await expect(top).toHaveAttribute('role', 'button');
  await top.focus();
  await page.keyboard.press('Enter');
  await expect.poll(() => page.evaluate(() => { const vp = (window as any).__vp, T = (window as any).__THREE;
    const d = new T.Vector3(); vp.camera.getWorldDirection(d); return d.z; })).toBeLessThan(-0.99);
  // findings and areas
  await page.getByTestId('tab-checks').click();
  await page.getByTestId('run-checks').click();
  const row = page.getByTestId('finding-row').first();
  await expect(row).toBeVisible({ timeout: 120_000 });
  await row.focus();
  await page.keyboard.press('Enter');
  const i0 = (await st(page)).findingIndex;
  expect(i0).toBeGreaterThanOrEqual(0);
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('Enter');
  expect((await st(page)).findingIndex).not.toBe(i0);
  await expect(page.getByText('Why it matters')).toBeVisible();
  const area = page.getByTestId('area-row').first();
  await area.focus();
  await page.keyboard.press(' ');
  expect((await st(page)).areaFilter).toBe((await area.textContent())!.replace(/\d+$/, '').trim());
  await page.keyboard.press('ArrowUp');
  await page.keyboard.press('Enter');
  expect((await st(page)).areaFilter).toBeNull();
  // finding 1: the project's limits still apply after an edit
  const n0 = (await st(page)).report.counts.warning;
  expect(n0).toBeGreaterThan(0);
  await page.evaluate(async () => {
    const p = (window as any).__store.get().model.axles.front.points.UBJ.xyz;
    await (window as any).__kin.edit('front', 'UBJ', [p[0], p[1], p[2] + 1]);
  });
  await page.waitForFunction(() => (window as any).__store.get().model.edited, null, { timeout: 60_000 });
  await page.getByTestId('run-checks').click();
  await expect.poll(async () => { const s = await st(page); return !s.checking && s.report ? s.report.counts.warning : -1; },
    { timeout: 120_000 }).toBeGreaterThanOrEqual(n0 - 2);
  await page.screenshot({ path: path.join(SHOTS, 'audit-keyboard-areas.png') });
});

test('simulation: the setup panel says which geometry a run simulates; Windows paths are shortened', async ({ page }) => {
  await open(page, { path: tmpCar() });
  await page.getByTestId('tab-simulation').click();
  const g = page.getByTestId('sim-geometry');
  await expect(g).toContainText('the saved hardpoint files', { timeout: 120_000 });
  await page.evaluate(async () => {
    const p = (window as any).__store.get().model.axles.front.points.UBJ.xyz;
    await (window as any).__kin.edit('front', 'UBJ', [p[0], p[1], p[2] + 3]);
  });
  await expect(g).toContainText('the Kinematics geometry with its unsaved edits (front UBJ)', { timeout: 60_000 });
  await page.screenshot({ path: path.join(SHOTS, 'audit-sim-geometry.png') });
  // a setup of a car on Windows: the file names, not the whole path
  await page.evaluate(() => { const sim = (window as any).__sim, s = sim.get().setup;
    sim.set({ setup: { ...s, car: { ...s.car, name: '', front: 'C:\\cars\\mycar\\front.yaml', rear: 'C:\\cars\\mycar\\rear.yaml' } } }); });
  await expect(page.getByText('Files: mycar/front.yaml, rear.yaml')).toBeVisible();
});

test('paths: Save as starts with a full path; the report asks before replacing its files', async ({ page }) => {
  await open(page, { example: 'generic_fs_car' });
  const h = await api(page, '/api/health');
  await page.keyboard.press('Control+Shift+S');
  const f = page.getByTestId('path-field');
  await expect(f).toHaveValue(path.join(h.home, 'generic_FS_car.yaml'));     // a bundled example: the home folder
  await page.getByRole('button', { name: 'Cancel' }).click();
  // the report: an existing PDF is replaced only when the user says so
  const proj = tmpCar();
  await open(page, { path: proj });
  const pdf = path.join(path.dirname(proj), 'car_v1.5.pdf');
  fs.writeFileSync(pdf, 'mine');
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-report').click();
  await page.getByTestId('report-sim').uncheck();
  await page.getByTestId('report-path').fill(path.join(path.dirname(proj), 'car_v1.5'));
  const asked: string[] = [];
  const no = (d: any) => { asked.push(d.message()); void d.dismiss(); };
  page.on('dialog', no);
  await page.getByTestId('report-go').click();
  await expect.poll(() => asked.length, { timeout: 60_000 }).toBe(1);
  expect(asked[0]).toContain('already exist: car_v1.5.pdf');
  await expect(page.getByTestId('report-go')).toBeEnabled();
  expect(fs.readFileSync(pdf, 'utf8')).toBe('mine');
  page.off('dialog', no);
  const yes = (d: any) => void d.accept();
  page.on('dialog', yes);
  await page.getByTestId('report-go').click();
  await expect(page.getByTestId('report-done')).toBeVisible({ timeout: 240_000 });
  page.off('dialog', yes);
  expect(fs.readFileSync(pdf).subarray(0, 4).toString()).toBe('%PDF');
  expect(fs.existsSync(path.join(path.dirname(proj), 'car_v1.5.xlsx'))).toBeTruthy();
  expect(fs.existsSync(path.join(path.dirname(proj), 'car_v1.pdf'))).toBeFalsy();
});
