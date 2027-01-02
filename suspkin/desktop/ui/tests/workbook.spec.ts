// The hardpoint workbook end to end against the real engine (docs/hardpoint_workbook.md): File, New hardpoint workbook…
// writes the template for the chosen layout (its sheets and pictures); File, Import hardpoint workbook… reads a filled
// one (the generic FS car typed in a CAD frame with +Z forward and +Y up, in metres) with a partial row and the front
// tie rods left blank: the partial row is an error with its cell and a Go to, the workbook is fixed and read again,
// the steering is skipped as not designed yet, the check-and-save step passes and the car opens with the generic car's
// points.
import { expect, test, type Page } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SUSPKIN = path.resolve(__dirname, '../../..');
const OUT = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-workbook-e2e-'));
const FILLED = path.join(OUT, 'filled.xlsx');
const BAD = path.join(OUT, 'car in metres.xlsx');
const GEN = path.join(SUSPKIN, 'data/examples/generic_fs_car');

function py(code: string): string {
  return execFileSync('python', ['-c', code], { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') } }).toString();
}

test.beforeAll(() => {
  // the generic car in metres, CAD +Z forward and +Y up, suspkin's origin at (0.1, -0.2, 0.3) m of that CAD
  py(`from suspkin.io.workbook.fill import template_from_project
template_from_project(${JSON.stringify(FILLED)}, ${JSON.stringify(path.join(GEN, 'project.yaml'))}, 'm', '+Z', '+Y', (0.1, -0.2, 0.3))`);
});

/** The workbook with UBJ's Y blank (a partial row) and the front tie rods not designed yet; ``fixed`` types UBJ back. */
function writeBad(fixed: boolean) {
  py(`from suspkin.io.workbook.fill import fill_workbook
import openpyxl
wb = openpyxl.load_workbook(${JSON.stringify(FILLED)})
ubj = [c.value for c in wb['FL'][12][4:7]]
ubj = ubj if ${fixed ? 'True' : 'False'} else [ubj[0], None, ubj[2]]
fill_workbook(${JSON.stringify(FILLED)}, ${JSON.stringify(BAD)}, {'FL': {'TRO': None, 'TRI': None, 'UBJ': ubj}})`);
}

async function start(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  await page.evaluate(() => (window as any).__store.set({ openDialog: false }));
}

async function pathDialog(page: Page, p: string) {
  await page.getByTestId('path-field').fill(p);
  await page.getByTestId('path-ok').click();
}

test('the start screen offers the workbook beside Import from STEP', async ({ page }) => {
  await start(page);
  await page.evaluate(() => (window as any).__store.set({ start: true, openDialog: false }));
  await expect(page.getByTestId('start-screen')).toBeVisible();
  const cards = page.getByTestId('start-screen').locator('.scards > *');
  const ids = await cards.evaluateAll((els) => els.map((e) => e.getAttribute('data-testid')));
  expect(ids.indexOf('card-wb-new')).toBe(ids.indexOf('card-step') + 1);
  expect(ids.indexOf('card-wb-import')).toBe(ids.indexOf('card-step') + 2);
  await page.getByTestId('card-wb-new').click();
  await expect(page.getByTestId('wb-new-dialog')).toBeVisible();
  await expect(page.getByTestId('wb-new-units')).toBeVisible();
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('wb-new-dialog')).toBeHidden();
  await page.evaluate(() => (window as any).__store.set({ start: true, openDialog: false }));
  await page.getByTestId('card-wb-import').click();
  await expect(page.getByTestId('workbook-wizard')).toBeVisible();
  await page.getByTestId('wb-close').click();
  await expect(page.getByTestId('workbook-wizard')).toBeHidden();
});

test('File, New hardpoint workbook… writes the template for the chosen layout', async ({ page }) => {
  await start(page);
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-wb-new').click();
  await expect(page.getByTestId('wb-new-dialog')).toBeVisible();
  await page.getByTestId('wb-new-rear-layout').selectOption('pullrod:upper_wishbone');
  await page.getByTestId('wb-new-units').selectOption('m');
  await page.getByTestId('wb-new-forward').selectOption('+Z');
  await page.getByTestId('wb-new-up').selectOption('+Y');
  await page.getByTestId('wb-new-create').click();
  const target = path.join(OUT, 'new workbook.xlsx');
  await pathDialog(page, target);
  await expect(page.getByTestId('wb-new-dialog')).toBeHidden({ timeout: 60_000 });
  await page.waitForFunction(() => /Hardpoint workbook written/.test((window as any).__store.get().message ?? ''));
  expect(fs.existsSync(target)).toBeTruthy();
  const info = JSON.parse(py(`import json, openpyxl
wb = openpyxl.load_workbook(${JSON.stringify(target)})
st = {wb['Setup'].cell(r, 5).value: wb['Setup'].cell(r, 2).value for r in range(1, wb['Setup'].max_row + 1)}
print(json.dumps({'sheets': wb.sheetnames, 'lists': wb['Lists'].sheet_state, 'rear': json.loads(wb['Lists']['B4'].value),
  'images': {n: len(wb[n]._images) for n in ('FL', 'RL')}, 'units': st['units'], 'forward': st['forward'], 'up': st['up'],
  'rod': st['rear.rod'], 'steer': st['rear.steering']}))`));
  expect(info.sheets).toEqual(['README', 'Setup', 'FL', 'FR', 'RL', 'RR', 'Checks', 'Example', 'Lists']);
  expect(info.lists).toBe('hidden');
  expect(info.rear).toMatchObject({ topology: 'double_wishbone', rod: 'pullrod', rod_attach: 'upper_wishbone', steering: 'fixed_toe_link' });
  expect(info.images).toEqual({ FL: 17, RL: 17 });          // a picture beside every point
  expect([info.units, info.forward, info.up, info.rod, info.steer]).toEqual(['m', '+Z', '+Y', 'Pullrod', 'Toe link (fixed, no steering)']);
});

test('File, Import hardpoint workbook…: the error names its cell, read again, skip the steering, check and save', async ({ page }) => {
  writeBad(false);
  await start(page);
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-wb-import').click();
  await expect(page.getByTestId('workbook-wizard')).toBeVisible();
  await page.getByTestId('wb-path').fill(BAD);
  await page.getByTestId('wb-read').click();
  // step 2: what is missing or to fix, with the corner diagram
  await expect(page.getByTestId('wb-missing')).toContainText('FL UBJ, TRO, TRI', { timeout: 60_000 });
  await expect(page.getByTestId('sw-diagram')).toBeVisible();
  await expect(page.getByTestId('sw-dp-UBJ')).toHaveAttribute('data-state', 'missing');
  await expect(page.getByTestId('sw-dp-LF')).toHaveAttribute('data-state', 'given');
  // step 3: the partial row is an error naming its sheet and cell; Fix: go to selects the row
  await page.getByTestId('wb-step-3').click();
  const partial = page.getByTestId('wb-issue').filter({ hasText: 'partial row' });
  await expect(partial).toContainText('FL!F12');
  await partial.getByTestId('wb-issue-goto').click();
  await expect(page.getByTestId('wb-row-UBJ')).toHaveAttribute('aria-selected', 'true');
  await expect(page.getByTestId('wb-detail-cell')).toHaveText('FL!E12:G12');
  // fixed in Excel and saved: Read again
  writeBad(true);
  await page.getByTestId('wb-reload').click();
  await expect(page.getByTestId('wb-missing')).toContainText('FL TRO, TRI', { timeout: 60_000 });
  await expect(page.getByTestId('wb-missing')).not.toContainText('UBJ');
  // the front steering is not designed yet: skipped, assumed for zero bump steer (as in the STEP import)
  await page.getByTestId('wb-skip-steering-front').click();
  await expect(page.getByTestId('wb-summary')).toContainText('2 assumed');
  await page.getByTestId('wb-to-check').click();
  await expect(page.getByTestId('wb-ok')).toBeVisible({ timeout: 120_000 });
  await expect(page.getByTestId('wb-assumed-line')).toContainText('tie rods assumed for zero bump steer');
  await expect(page.getByTestId('wb-found-line')).toContainText('30 points read from the workbook');
  await page.getByTestId('wb-save').click();
  const proj = path.join(OUT, 'saved', 'imported car.yaml');
  await pathDialog(page, proj);
  await expect(page.getByTestId('workbook-wizard')).toBeHidden({ timeout: 120_000 });
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  for (const f of ['imported car.yaml', 'imported car_front.yaml', 'imported car_rear.yaml']) expect(fs.existsSync(path.join(OUT, 'saved', f)), f).toBeTruthy();
  // the car is the generic FS car (vehicle frame mm), the front tie rods assumed
  const model = await page.evaluate(() => (window as any).__store.get().model);
  const truth = JSON.parse(py(`import json, yaml
print(json.dumps({ax: yaml.safe_load(open(${JSON.stringify(GEN)} + '/' + ax + '.yaml'))['corners'][0]['points'] for ax in ('front', 'rear')}))`));
  for (const ax of ['front', 'rear']) {
    for (const [k, want] of Object.entries<number[]>(truth[ax])) {
      if (ax === 'front' && (k === 'TRO' || k === 'TRI')) continue;
      const got = model.axles[ax].points[k].xyz;
      for (let i = 0; i < 3; i++) expect(Math.abs(got[i] - want[i]), `${ax} ${k}`).toBeLessThan(1e-6);
    }
  }
  expect(model.axles.front.points.UBJ.sheet_id).toBe('FL!E12:G12');
  // the assumed tie rods hold for the points as saved (the checker and the app read them as assumed, not stale)
  expect(model.axles.front.assumed).toMatchObject({ steering: ['TRI', 'TRO'], state: 'assumed' });
});

test("Import hardpoint workbook… tells the team's old sheet apart and a complete workbook goes straight to the checks", async ({ page }) => {
  await start(page);
  await page.getByTestId('file-menu').click();
  await page.getByTestId('fm-wb-import').click();
  await page.getByTestId('wb-path').fill(FILLED);
  await page.getByTestId('wb-read').click();
  await expect(page.getByTestId('wb-ok')).toBeVisible({ timeout: 120_000 });
  await expect(page.getByTestId('wb-found-line')).toContainText('32 points read from the workbook');
  await page.getByTestId('wb-step-1').click();
  await expect(page.getByTestId('wb-kind')).toHaveText('suspkin hardpoint workbook');
  const team = path.join(SUSPKIN, '..', 'Team', 'Hardpoints', 'FS_Car_Suspension_Input.xlsx');
  test.skip(!fs.existsSync(team), 'team workbook not in this checkout');
  await page.getByTestId('wb-path').fill(team);
  await page.getByTestId('wb-read').click();
  await expect(page.getByTestId('wb-ok')).toBeVisible({ timeout: 120_000 });
  await page.getByTestId('wb-step-1').click();
  await expect(page.getByTestId('wb-kind')).toHaveText("The team's old suspension input sheet");
  await page.getByTestId('wb-close').click();
  await expect(page.getByTestId('workbook-wizard')).toBeHidden();
});
