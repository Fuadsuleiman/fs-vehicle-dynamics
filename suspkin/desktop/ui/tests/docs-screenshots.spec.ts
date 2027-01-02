// Regenerates desktop/docs/screenshots (deviceScaleFactor 2). Run on purpose only: `npm run build && npm run screenshots`.
import { expect, test, type Page } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

async function ready(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); });
  if (await page.evaluate(() => { const s = (window as any).__store.get(); return s.openDialog || s.start; })) await page.getByTestId('example-ulm019').click();
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
  // every precompute done, so plots and status bar are settled
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.tablesReady['bump:front:0'] && s.tablesReady['rack:front:0'] && s.progress === null; }, null, { timeout: 120_000 });
  await page.waitForTimeout(800);
}

test('docs screenshots', async ({ page }) => {
  await ready(page);
  await page.screenshot({ path: path.join(DOCS, 'main-light.png') });

  // drag in progress: front view of the front-left corner, wheel held at +25 mm, design pose as faint lines
  await page.getByTestId('projection').click();                                  // orthographic, as a CAD front view
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'front', false));
  await page.waitForTimeout(300);
  const p = await page.evaluate(() => {
    const vp = (window as any).__vp, r = vp.renderer.domElement.getBoundingClientRect(), wc = vp.toScreen(vp.wheelCentre('FL'));
    for (let rad = 20; rad < 400; rad += 8) for (let a = 0; a < 360; a += 15) {
      const x = wc.x + rad * Math.cos(a * Math.PI / 180), y = wc.y + rad * Math.sin(a * Math.PI / 180);
      if (x < 5 || y < 5 || x > r.width - 5 || y > r.height - 5) continue;
      const h = vp.pick({ clientX: r.left + x, clientY: r.top + y });
      if (h && h.kind === 'wheel' && h.corner === 'FL') return { x: r.left + x, y: r.top + y };
    }
    return null;
  });
  expect(p).not.toBeNull();
  await page.mouse.move(p!.x, p!.y);
  await page.mouse.down();
  for (let i = 1; i <= 25; i++) await page.mouse.move(p!.x, p!.y - i * 5);     // 125 px x 0.2 mm/px = 25 mm
  await expect(page.getByTestId('ro-bump')).toHaveText('25.00');
  await page.waitForTimeout(300);
  await page.screenshot({ path: path.join(DOCS, 'drag-in-progress.png') });
  await page.mouse.up();
  await expect(page.getByTestId('readout-source')).toHaveText('exact');

  await page.getByTestId('slider-value').fill('0');
  await page.getByTestId('slider-value').press('Enter');
  await page.getByTestId('projection').click();
  await page.evaluate(() => (window as any).__vp.view('iso', false));
  await page.getByTestId('tab-view').click();
  await page.getByTestId('theme-dark').click();
  await page.getByTestId('tab-kinematics').click();
  await page.waitForTimeout(800);
  await page.screenshot({ path: path.join(DOCS, 'main-dark.png') });
  await page.getByTestId('tab-view').click();
  await page.getByTestId('theme-light').click();

  await page.getByTestId('tab-checks').click();
  await page.getByTestId('run-checks').click();
  await page.locator('[data-testid=finding-row][data-check="damper.stroke"][data-corner="FL"]').click({ timeout: 120_000 });
  await page.waitForTimeout(300);
  await page.screenshot({ path: path.join(DOCS, 'checker.png') });
});

async function openExample(page: Page, example: string) {
  const r = await page.request.post('/api/open', { headers: { 'X-Suspkin-Token': 'e2e' }, data: { example } });
  expect(r.ok()).toBeTruthy();
  await page.goto('about:blank');
  await page.goto('/#token=e2e');
  await expect(page.getByTestId('readout-source')).toHaveText('exact', { timeout: 120_000 });
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.tablesReady['bump:front:0'] && s.progress === null; }, null, { timeout: 120_000 });
}

test('docs screenshots of the visuals (generic examples only)', async ({ page }) => {
  // 2D views with the front left wheel in bump
  await openExample(page, 'generic_fs_car');
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ views2d: true, bump: { ...s.get().bump, FL: 15 } }); await (window as any).__kin.exact('FL'); });
  await page.waitForTimeout(500);
  await page.screenshot({ path: path.join(DOCS, 'views-2d.png') });
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ views2d: false, bump: { ...s.get().bump, FL: 0 } }); await (window as any).__kin.exact('FL'); });

  // clearance: front view of the front left corner, threshold so one pair is red and one amber
  await page.getByTestId('bottom-clearance').click();
  await expect(page.getByTestId('clr-row').first()).toBeVisible();
  await page.getByTestId('clr-threshold').fill('29');
  await page.getByTestId('clr-threshold').press('Enter');
  await page.getByTestId('clr-sweep').click();
  await expect(page.locator('[data-testid=clr-min]').first()).not.toHaveText('-', { timeout: 60_000 });
  await page.getByTestId('projection').click();
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'front', false));
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(DOCS, 'clearance.png') });
  await page.getByTestId('projection').click();

  // forces: combined braking and cornering, links coloured by axial force
  await page.getByTestId('bottom-forces').click();
  await page.getByTestId('case-brake_corner').click();
  await page.getByTestId('colour-force').click();
  await expect(page.getByTestId('force-legend')).toBeVisible();
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'iso', false));
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(DOCS, 'forces.png') });
  await page.getByTestId('colour-force').click();

  // measurements that follow the car
  await page.getByTestId('bottom-measure').click();
  await page.evaluate(async () => {
    const v = (window as any).__visuals;
    v.setMeasureMode('p2p'); v.measureClick({ kind: 'point', corner: 'FL', key: 'LF' }); v.measureClick({ kind: 'point', corner: 'FL', key: 'UBJ' });
    v.setMeasureMode('ground'); v.measureClick({ kind: 'point', corner: 'FL', key: 'LBJ' });
    v.setMeasureMode('angle'); v.measureClick({ kind: 'link', corner: 'FL', key: 'LF-LBJ' }); v.measureClick({ kind: 'link', corner: 'FL', key: 'UF-UBJ' });
    v.setMeasureMode(null);
    const s = (window as any).__store; s.set({ bump: { ...s.get().bump, FL: 12 } }); await (window as any).__kin.exact('FL');
  });
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(DOCS, 'measure.png') });

  // CAD parts: the placeholder assembly of the generic car (made from its hardpoints), one rim see-through
  await openExample(page, 'generic_fs_car_cad');
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 120_000 });
  await page.getByTestId('tree-cad').locator('span').first().click();
  await page.getByTestId('tree-body-FL:upright').locator('span').first().click();
  const rim = await page.evaluate(() => (window as any).__store.get().cad.parts.findIndex((p: any) => p.display === 'rim_fl'));
  await page.getByTestId(`tree-part-${rim}`).click();
  await page.getByTestId(`part-opacity-${rim}`).selectOption('0.2');
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ bump: { ...s.get().bump, FL: 20 } }); await (window as any).__kin.exact('FL'); (window as any).__vp.view('iso', false); });
  await page.waitForTimeout(500);
  await page.screenshot({ path: path.join(DOCS, 'cad-parts.png') });
});
