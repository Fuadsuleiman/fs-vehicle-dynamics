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

// a synthetic car built with a team's real CAD habits (suspkin.cad.demo options): mates that are not exact, members
// left out, front uprights free to steer, overlapping designs of a pushrod; never a team's CAD
export const HABITS_STEP = path.join(OUT, 'habits_car.step');
export const HABITS_TRUTH = path.join(OUT, 'habits_truth.json');
export const HABITS_TOE = 0.3;
export function makeHabitsStep() {
  fs.mkdirSync(OUT, { recursive: true });
  if (!fs.existsSync(HABITS_STEP) || !fs.existsSync(HABITS_TRUTH)) {
    const options = { camber_deg: -1.8, toe_deg: HABITS_TOE, wheel_offset_mm: 0.3, tyre: 'real', inboard: 'bearing', rod_end_offset_mm: 0.5,
      toe_link_offset_mm: 3.0, upright_turn_deg: { FL: 3.5, FR: 2.1 }, rod_variants: ['RL'], concept: true, datum_part: true };
    execFileSync('python', ['-m', 'suspkin.cad.demo', path.join(GEN, 'front.yaml'), path.join(GEN, 'rear.yaml'), HABITS_STEP, '--realistic',
      '--layout', 'creo', '--naming', 'named', '--omit', 'FL:tie_rod', 'FR:tie_rod', 'FL:steering', 'FR:steering', 'RL:tie_rod:link',
      '--options', JSON.stringify(options), '--truth', HABITS_TRUTH],
    { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, stdio: 'inherit' });
  }
}

// the generic car with the front tie rods and the rack left out of the CAD (the points come from a hardpoint file)
export const NOTIE_STEP = path.join(OUT, 'no_tie_rods_car.step');
export const FRONT_YAML = path.join(GEN, 'front.yaml');
export function makeNoTieStep() {
  fs.mkdirSync(OUT, { recursive: true });
  if (!fs.existsSync(NOTIE_STEP)) {
    execFileSync('python', ['-m', 'suspkin.cad.demo', path.join(GEN, 'front.yaml'), path.join(GEN, 'rear.yaml'), NOTIE_STEP, '--realistic',
      '--layout', 'creo', '--naming', 'unnamed', '--origin', '12.5', '-30', '400', '--omit', 'FL:tie_rod', 'FR:tie_rod', 'FL:steering', 'FR:steering'],
    { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, stdio: 'inherit' });
  }
}

// the generic car with the rear toe links and their mounts left out of the CAD (the rear has no steering)
export const NOTOE_STEP = path.join(OUT, 'no_rear_toe_links_car.step');
export function makeNoToeStep() {
  fs.mkdirSync(OUT, { recursive: true });
  if (!fs.existsSync(NOTOE_STEP)) {
    execFileSync('python', ['-m', 'suspkin.cad.demo', path.join(GEN, 'front.yaml'), path.join(GEN, 'rear.yaml'), NOTOE_STEP, '--realistic',
      '--layout', 'creo', '--naming', 'named', '--origin', '12.5', '-30', '400', '--omit', 'RL:tie_rod', 'RR:tie_rod'],
    { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, stdio: 'inherit' });
  }
}

export const NODAMPER_STEP = path.join(OUT, 'no_rear_damper_car.step');
export function makeNoDamperStep() {
  fs.mkdirSync(OUT, { recursive: true });
  if (!fs.existsSync(NODAMPER_STEP)) {
    execFileSync('python', ['-m', 'suspkin.cad.demo', path.join(GEN, 'front.yaml'), path.join(GEN, 'rear.yaml'), NODAMPER_STEP, '--realistic',
      '--layout', 'creo', '--naming', 'named', '--origin', '12.5', '-30', '400', '--omit', 'RL:damper', 'RR:damper'],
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
  await page.waitForFunction(() => { const s = (window as any).__store?.get(); return s && !s.booting && (s.start || s.model) && s.cadAvailable !== null; }, null, { timeout: 120_000 });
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

