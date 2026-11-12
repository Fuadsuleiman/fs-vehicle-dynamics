// Screenshots of the start screen and the guided tour for desktop/docs/screenshots (npm run screenshots).
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { freshEngine, type Engine } from './fresh-engine';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const OUT = path.join(__dirname, '../../docs/screenshots');

let eng: Engine;
test.beforeEach(async () => { eng = await freshEngine(); });
test.afterEach(() => eng?.stop());
test.use({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });

test('start screen and tour', async ({ page }) => {
  const rows = [{ path: 'C:\\Users\\me\\Documents\\cars\\my_car.yaml', name: 'my_car', time: '2026-11-11T16:20:00Z' },
    { path: 'C:\\Users\\me\\Documents\\cars\\old\\last_season.yaml', name: 'last_season', time: '2026-10-02T09:05:00Z' }];
  await page.addInitScript((v) => { localStorage.setItem('suspkin.recentProjects', v); localStorage.setItem('suspkin.tourOffered', 'true'); }, JSON.stringify(rows));
  // the first file is there, the second was moved (the paths are illustrations)
  await page.route('**/api/exists', (route) => route.fulfill({ json: { exists: [true, false] } }));
  await page.goto(eng.url);
  await expect(page.getByTestId('start-screen')).toBeVisible();
  await expect(page.getByTestId('recent-project')).toHaveCount(2);
  await expect(page.getByTestId('recent-missing')).toHaveCount(1);
  await page.mouse.move(0, 0);
  await page.evaluate(() => (document.activeElement as HTMLElement)?.blur());
  await page.screenshot({ path: path.join(OUT, 'start-screen.png') });
  await page.keyboard.press('F1');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && s.readoutSource[s.active] === 'exact'; }, null, { timeout: 120_000 });
  for (let i = 0; i < 4; i++) await page.getByTestId('tour-next').click();
  await expect(page.getByTestId('tour-count')).toHaveText('Step 5 of 8');
  await page.waitForTimeout(800);
  await page.screenshot({ path: path.join(OUT, 'tour.png') });
});
