// Regenerates desktop/docs/screenshots (deviceScaleFactor 2). Run on purpose only: `npm run build && npm run screenshots`.
import { expect, test, type Page } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS = path.resolve(__dirname, '../../docs/screenshots');

async function ready(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.openDialog || s.model; });
  if (await page.evaluate(() => (window as any).__store.get().openDialog)) await page.getByTestId('example-ulm019').click();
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
