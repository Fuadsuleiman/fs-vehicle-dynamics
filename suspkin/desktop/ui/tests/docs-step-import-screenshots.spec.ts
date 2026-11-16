// Screenshots of the Import STEP wizard for desktop/docs/screenshots (npm run screenshots): the hardpoint checklist
// and the CAD parts with their bodies, on the synthetic unnamed STEP of tests/step-import.spec.ts (never a team's CAD).
import { expect, test } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { freshEngine, type Engine } from './fresh-engine';
import { makeStep, readAndFrame, STEP } from './step-import-helpers';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const OUT = path.join(__dirname, '../../docs/screenshots');

let eng: Engine;
test.beforeAll(makeStep);
test.beforeEach(async () => { eng = await freshEngine(); });
test.afterEach(() => eng?.stop());
test.use({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 2 });

test('STEP import: checklist and parts', async ({ page }) => {
  await page.addInitScript(() => localStorage.setItem('suspkin.tourOffered', 'true'));
  await page.goto(eng.url);
  await expect(page.getByTestId('start-screen')).toBeVisible();
  await page.getByTestId('card-step').click();
  await readAndFrame(page, STEP);
  // a mix: the arms confirmed, the rest still proposed, the lower ball joint selected
  for (const k of ['LF', 'LR', 'UF', 'UR', 'LBJ', 'UBJ', 'WC', 'SP']) {
    await page.getByTestId(`sw-row-${k}`).click();
    await page.getByTestId('sw-confirm').click();
    await expect(page.getByTestId(`sw-row-${k}`)).toContainText('Confirmed');
  }
  await page.getByTestId('sw-row-LBJ').click();
  await page.mouse.move(0, 0);
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(OUT, 'step-import-checklist.png') });
  await page.getByTestId('sw-confirm-high').click();
  await expect(page.getByTestId('sw-progress')).toHaveText('64 of 64 confirmed');
  await page.getByTestId('sw-next').click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  // select the front left upright's parts to show them highlighted in the view
  const rows = page.getByTestId('sw-part');
  const n = await rows.count();
  let picked = 0;
  for (let i = 0; i < n && picked < 6; i++) {
    const sel = rows.nth(i).locator('select');
    if ((await sel.inputValue()) === 'FL:upright') { await rows.nth(i).locator('input[type=checkbox]').check(); picked++; }
  }
  await page.mouse.move(0, 0);
  await page.waitForTimeout(400);
  await page.screenshot({ path: path.join(OUT, 'step-import-parts.png') });
});
