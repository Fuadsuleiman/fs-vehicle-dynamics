// Screenshots of the hardpoint workbook in the app for desktop/docs/screenshots (npm run screenshots): File, New
// hardpoint workbook…, and the import of the generic FS car typed into a workbook with the front tie rods left blank
// (the hardpoints step with the corner diagram, then the check-and-save step after skipping the steering). Generic
// data only (data/examples/generic_fs_car).
import { expect, test } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { freshEngine, SUSPKIN, type Engine } from './fresh-engine';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const OUT = path.join(__dirname, '../../docs/screenshots');
const TMP = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-workbook-shots-'));
const BOOK = path.join(TMP, 'generic car.xlsx');

let eng: Engine;
test.beforeAll(() => {
  execFileSync('python', ['-c', `from suspkin.io.workbook.fill import fill_workbook, template_from_project
p = template_from_project(${JSON.stringify(BOOK)}, ${JSON.stringify(path.join(SUSPKIN, 'data/examples/generic_fs_car/project.yaml'))})
fill_workbook(p, p, {'FL': {'TRO': None, 'TRI': None}})`], { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') } });
});
test.beforeEach(async () => { eng = await freshEngine(); });
test.afterEach(() => eng?.stop());
test.use({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });

test('hardpoint workbook: new, hardpoints, check and save', async ({ page }) => {
  await page.addInitScript(() => localStorage.setItem('suspkin.tourOffered', 'true'));
  await page.goto(eng.url);
  await expect(page.getByTestId('start-screen')).toBeVisible();
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-wb-new').click();
  await expect(page.getByTestId('wb-new-front')).toBeVisible();
  await page.mouse.move(0, 0);
  await page.screenshot({ path: path.join(OUT, 'workbook-new.png') });
  await page.keyboard.press('Escape');
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-wb-import').click();
  await page.getByTestId('wb-path').fill(BOOK);
  await page.getByTestId('wb-read').click();
  await expect(page.getByTestId('wb-missing')).toBeVisible({ timeout: 60_000 });
  await page.getByTestId('wb-row-TRO').click();
  await page.mouse.move(0, 0);
  await page.waitForTimeout(300);
  await page.screenshot({ path: path.join(OUT, 'workbook-import-points.png') });
  await page.getByTestId('wb-skip-steering-front').click();
  await page.getByTestId('wb-to-check').click();
  await expect(page.getByTestId('wb-ok')).toBeVisible({ timeout: 120_000 });
  await page.mouse.move(0, 0);
  await page.waitForTimeout(300);
  await page.screenshot({ path: path.join(OUT, 'workbook-import-check.png') });
});
