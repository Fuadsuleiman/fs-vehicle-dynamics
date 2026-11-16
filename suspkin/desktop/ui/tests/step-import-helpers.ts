// Shared by step-import.spec.ts and the docs screenshots: the synthetic unnamed STEP of the generic FS car and the
// wizard's first two steps.
import { expect, type Page } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SUSPKIN = path.resolve(__dirname, '../../..');
export const TOKEN = 'e2e';
// outside test-results (Playwright empties it on every run): the synthetic STEP is generated once
export const OUT = path.join(os.tmpdir(), 'suspkin-step-import-e2e');
export const STEP = path.join(OUT, 'unnamed_car.step');
export const TRUTH = path.join(OUT, 'truth.json');
const GEN = path.join(SUSPKIN, 'data/examples/generic_fs_car');

export function makeStep() {
  fs.mkdirSync(OUT, { recursive: true });
  if (!fs.existsSync(STEP) || !fs.existsSync(TRUTH)) {
    execFileSync('python', ['-m', 'suspkin.cad.demo', path.join(GEN, 'front.yaml'), path.join(GEN, 'rear.yaml'), STEP, '--realistic',
      '--layout', 'creo', '--naming', 'unnamed', '--origin', '12.5', '-30', '400', '--truth', TRUTH],
    { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, stdio: 'inherit' });
  }
}

export async function api(page: Page, p: string, body?: unknown) {
  const r = body === undefined
    ? await page.request.get(p, { headers: { 'X-Suspkin-Token': TOKEN } })
    : await page.request.post(p, { headers: { 'X-Suspkin-Token': TOKEN }, data: body });
  expect(r.ok(), await r.text()).toBeTruthy();
  return r.json();
}

export const store = (page: Page) => page.evaluate(() => (window as any).__store.get());
export const wizState = (page: Page) => page.evaluate(() => (window as any).__wiz.get());

/** Open the wizard from the start screen's card, or from the ribbon when a car is open. */
export async function openWizard(page: Page) {
  await page.goto('/#token=' + TOKEN);
  await page.waitForFunction(() => { const s = (window as any).__store?.get(); return s && (s.start || s.model) && s.cadAvailable !== null; }, null, { timeout: 120_000 });
  if (await page.getByTestId('start-screen').isVisible()) await page.getByTestId('card-step').click();
  else await page.getByTestId('rb-import-step').click();
  await expect(page.getByTestId('step-wizard')).toBeVisible();
}

/** Read the synthetic STEP and confirm the frame (steps 1 and 2). */
export async function readAndFrame(page: Page, step = STEP) {
  await page.getByTestId('sw-path').fill(step);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 corners, 64 hardpoints', { timeout: 180_000 });
  await expect(page.getByTestId('sw-found')).toContainText('64 with high confidence');
  await page.getByTestId('sw-next').click();
  await expect(page.getByTestId('sw-forward')).toHaveValue('+Z');
  await expect(page.getByTestId('sw-up')).toHaveValue('+Y');
  await expect(page.getByTestId('sw-spring-front')).toHaveValue('pushrod:lower_wishbone');
  await expect(page.getByTestId('sw-steer-rear')).toHaveValue('fixed_toe_link');
  await page.getByTestId('sw-lr-front').fill('230');
  await page.getByTestId('sw-lr-rear').fill('230');
  await page.getByTestId('sw-frame-confirm').click();
  await expect(page.getByTestId('sw-frame-ok')).toBeVisible();
  await page.getByTestId('sw-next').click();
  await expect(page.getByTestId('sw-rows')).toBeVisible();
}

