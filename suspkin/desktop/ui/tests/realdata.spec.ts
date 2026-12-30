// Real data in the app (data/tyres/README.md, data/examples/tracks/README.md): the published tyre is chosen from
// the tyre card and says where it is from, the real courses are chosen in the Simulation and the Lap time tabs, and
// a course published only as a picture is traced into a track.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
// its pictures go to the docs only on purpose (`npm run screenshots`); a normal run writes them with the test results
const DOCS = process.env.SUSPKIN_DOCS ? path.resolve(__dirname, '../../docs/screenshots') : path.resolve(__dirname, '../test-results/shots');

async function openSim(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  await page.evaluate(async () => { await (window as any).__kin.open({ example: 'generic_fs_car' }); });
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.evaluate(async () => { await fetch('/api/sim/setup', { method: 'POST', headers: { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' }, body: JSON.stringify({ reset: true }) }); });
  await page.getByTestId('tab-simulation').click();
  await expect(page.getByTestId('sim-workspace')).toBeVisible();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
}

test('the published tyre is chosen from the tyre card and says where it is from', async ({ page }) => {
  test.setTimeout(300_000);
  await openSim(page);
  const pick = page.getByTestId('sim-tyre-bundled');
  await expect(pick.locator('option')).toHaveCount(4);                 // the prompt, two invented tyres, the published one
  await expect(page.getByTestId('sim-tyre-published')).toHaveCount(0);
  await pick.selectOption('fs_tyre_harsh_shyrokau_2019');
  const src = page.getByTestId('sim-tyre-published');
  await expect(src).toContainText('Harsh', { timeout: 60_000 });
  await expect(src).toContainText('CC BY 4.0');
  await expect(src).toContainText('10.3390/app9245328');
  // what the car's own wheel disagrees with is said, not hidden
  await expect(page.getByTestId('sim-tyre-warning').filter({ hasText: 'loaded radius' })).toContainText('lower than drawn');
  // its temperature fit is offered to the thermal model, and taken
  await expect(page.getByTestId('sim-tyre-thermal-fit')).toContainText('temperature fit');
  await page.getByTestId('sim-tyre-thermal-use').click();
  await page.waitForFunction(() => ((window as any).__sim.get().setup.fields as any[]).find((f) => f.key === 'tyre.thermal.enabled')?.value === true, null, { timeout: 30_000 });
  const stiff = await page.evaluate(() => (window as any).__sim.get().setup.tyre.peak_mu_y as number);
  expect(stiff).toBeGreaterThan(1.5);                                   // a slick: far above a road tyre's grip
  await page.getByTestId('sim-tyre-published').scrollIntoViewIfNeeded();
  await page.screenshot({ path: path.join(DOCS, 'published-tyre.png') });
  // back to an invented tyre: the note goes
  await pick.selectOption('synthetic_generic_fs');
  await expect(page.getByTestId('sim-tyre-published')).toHaveCount(0, { timeout: 60_000 });
});

test('a real course is chosen for the Simulation and for the Lap time events', async ({ page }) => {
  test.setTimeout(600_000);
  await openSim(page);
  await page.getByTestId('sim-track').selectOption('csv');
  const course = page.getByTestId('sim-course');
  await expect(course.locator('option')).toHaveCount(6);               // the prompt and five courses
  await course.selectOption('fsg_trackdrive_fssim');
  await expect(page.getByTestId('sim-track-info')).toContainText('closed', { timeout: 60_000 });
  const len = await page.evaluate(() => (window as any).__sim.get().trackGeo.length_m as number);
  expect(len).toBeGreaterThan(300);
  expect(len).toBeLessThan(316);
  await expect(page.getByTestId('sim-course-about')).toContainText('A real Formula Student course');
  await expect(page.getByTestId('sim-course-about')).toContainText('not an endurance track');
  await expect(page.getByTestId('sim-course-about')).toContainText('MIT License');        // its source, a click away
  // Silverstone: its width is not in the source, so the app's default for it is sent with it
  await course.selectOption('silverstone_gp_outline');
  await page.waitForFunction(() => Math.abs(((window as any).__sim.get().trackGeo?.length_m ?? 0) - 5897) < 30, null, { timeout: 120_000 });
  expect(await page.evaluate(() => (window as any).__sim.get().track.width_m)).toBe(12);
  await expect(page.getByTestId('sim-course-about').locator('.tr-course-note')).toContainText('not the Formula Student course');
  await page.waitForTimeout(600);
  await page.screenshot({ path: path.join(DOCS, 'real-course-silverstone.png') });

  // Lap time: the autocross on the FS Germany trackdrive course
  await page.getByTestId('tab-laptime').click();
  const pickAx = page.getByTestId('quick-course-autocross');
  await expect(pickAx.locator('option')).toHaveCount(6, { timeout: 30_000 });
  await pickAx.selectOption('fsg_trackdrive_fssim');
  await expect(page.locator('.qtrack').first()).toContainText('FS Germany driverless trackdrive');
  await page.getByTestId('quick-run').click();
  await expect(page.getByTestId('quick-table')).toBeVisible({ timeout: 300_000 });
  const row = page.getByTestId('quick-table').locator('tr', { hasText: 'Autocross' }).first();
  const t = parseFloat(((await row.locator('td').nth(1).textContent()) ?? '').replace(/[^\d.]/g, ''));
  expect(t).toBeGreaterThan(15);                                        // 308 m of hairpins: 15 to 45 s
  expect(t).toBeLessThan(45);
});

/** A picture of an oval course: 900 x 600 px, a 100 m scale bar 300 px long, the track an ellipse of half axes
 *  300 and 180 px (so 100 m and 60 m: 1 px is a third of a metre). */
async function ovalPicture(page: Page): Promise<Buffer> {
  const url = await page.evaluate(() => {
    const c = document.createElement('canvas');
    c.width = 900; c.height = 600;
    const g = c.getContext('2d')!;
    g.fillStyle = '#f4f4f0'; g.fillRect(0, 0, 900, 600);
    g.strokeStyle = '#333'; g.lineWidth = 12;
    g.beginPath(); g.ellipse(450, 280, 300, 180, 0, 0, Math.PI * 2); g.stroke();
    g.lineWidth = 3; g.beginPath(); g.moveTo(100, 560); g.lineTo(400, 560); g.stroke();
    g.fillStyle = '#333'; g.font = '16px sans-serif'; g.fillText('100 m', 220, 550);
    return c.toDataURL('image/png');
  });
  return Buffer.from(url.split(',')[1], 'base64');
}

test('a course published as a picture is traced into a track, used and saved', async ({ page }) => {
  test.setTimeout(300_000);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-trace-'));
  await openSim(page);
  await page.getByTestId('sim-track').selectOption('points');
  await page.getByTestId('sim-trace-open').click();
  const tr = page.getByTestId('trace');
  await expect(tr).toBeVisible();
  await expect(page.getByTestId('trace-use')).toBeDisabled();
  await expect(page.getByTestId('trace-mode-trace')).toBeDisabled();
  await page.getByTestId('trace-file').setInputFiles({ name: 'event map.png', mimeType: 'image/png', buffer: await ovalPicture(page) });
  await expect(tr.locator('.tr-file')).toContainText('900 × 600 px');
  await expect(page.getByTestId('trace-name')).toHaveValue('event map');

  // picture pixels to screen: the picture is fitted and centred in the canvas
  const box = (await page.getByTestId('trace-canvas').boundingBox())!;
  const k = Math.min(box.width / 900, box.height / 600) * 0.96;
  const ox = box.x + (box.width - 900 * k) / 2, oy = box.y + (box.height - 600 * k) / 2;
  const at = (px: number, py: number) => [ox + px * k, oy + py * k] as const;
  const click = async (px: number, py: number) => { const [x, y] = at(px, py); await page.mouse.click(x, y); };

  // the scale: the two ends of the 100 m bar
  await click(100, 560);
  await expect(page.getByTestId('trace-scale')).toContainText('1 of 2');
  await click(400, 560);
  await expect(page.getByTestId('trace-scale')).toContainText('Type the distance');
  await page.getByTestId('trace-distance').fill('100');
  // a third of a metre a pixel, to the accuracy of two clicks on whole screen pixels
  await expect(page.getByTestId('trace-scale')).toContainText('1 pixel is 33');
  const mm = parseFloat((((await page.getByTestId('trace-scale').textContent()) ?? '').match(/is ([\d.]+) mm/) ?? [])[1] ?? '0');
  expect(Math.abs(mm - 333.3)).toBeLessThan(3);

  // the track: 24 clicks round the ellipse, one too many taken back
  await page.getByTestId('trace-mode-trace').click();
  for (let i = 0; i < 24; i++) {
    const a = (i / 24) * 2 * Math.PI;
    await click(450 + 300 * Math.cos(a), 280 - 180 * Math.sin(a));
  }
  await click(450, 280);
  await expect(page.getByTestId('trace-length')).toContainText('25 points');
  await page.getByTestId('trace-undo').click();
  await expect(page.getByTestId('trace-length')).toContainText('24 points');
  // the ellipse of half axes 100 m and 60 m is 508 m round; 24 straight pieces are a little shorter
  const shown = parseFloat((((await page.getByTestId('trace-length').textContent()) ?? '').match(/, (\d+) m/) ?? [])[1] ?? '0');
  expect(shown).toBeGreaterThan(492);
  expect(shown).toBeLessThan(512);
  await page.getByTestId('trace-width').fill('4');
  await page.getByTestId('trace-name').fill('Oval test course');
  await page.screenshot({ path: path.join(DOCS, 'trace-track.png') });

  // saved as a centreline file the engine reads back
  await page.getByTestId('trace-save').click();
  const csv = path.join(dir, 'oval.csv');
  await page.getByTestId('path-field').fill(csv);
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('trace-message')).toContainText('a closed course', { timeout: 30_000 });
  const text = fs.readFileSync(csv, 'utf-8');
  expect(text).toContain('# Oval test course: a centreline traced from a picture in suspkin.');
  expect(text.split('\n').filter((l) => /^-?\d/.test(l)).length).toBe(25);          // 24 points and the first again
  expect(text).toContain(',4.000');

  // used: the Simulation's track is the traced one, in metres
  await page.getByTestId('trace-use').click();
  await expect(tr).toHaveCount(0);
  await page.waitForFunction(() => Math.abs(((window as any).__sim.get().trackGeo?.length_m ?? 0) - 508) < 8, null, { timeout: 60_000 });
  expect(await page.evaluate(() => (window as any).__sim.get().trackGeo.closed)).toBe(true);
  expect(await page.evaluate(() => (window as any).__sim.get().track.width_m)).toBe(4);
  // and the saved file is a course the Simulation opens
  await page.getByTestId('sim-track').selectOption('csv');
  await page.getByLabel('Centreline CSV').fill(csv);
  await page.getByLabel('Centreline CSV').press('Tab');
  await page.waitForFunction(() => { const g = (window as any).__sim.get().trackGeo; return g && g.name === 'oval' && Math.abs(g.length_m - 508) < 8; }, null, { timeout: 60_000 });
});
