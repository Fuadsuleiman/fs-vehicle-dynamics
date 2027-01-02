// Guided entry (File, New car step by step…): the hardpoint workbook asked one value at a time. The example car's
// own points are typed in through the screen, in a CAD frame that is not suspkin's, and the car that opens at the
// end is that car. A private engine: the entry is kept in a file of its own.
import { expect, test, type Page } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { freshEngine, SUSPKIN, tmpDir, TOKEN } from './fresh-engine';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
// its pictures go to the docs only on purpose (`npm run screenshots`); a normal run writes them with the test results
const DOCS = process.env.SUSPKIN_DOCS ? path.resolve(__dirname, '../../docs/screenshots') : path.resolve(__dirname, '../test-results/shots');

// the example car's points in a CAD frame like many teams': X to the left, Y up, Z forward, the origin 1 m behind
// the front axle (millimetres)
const POINTS: Record<string, Record<string, number[]>> = JSON.parse(execFileSync('python', ['-c', `
import json, sys
import numpy as np
from suspkin.io.workbook.fill import car_points
from suspkin.model.frames import rotation_from_axes
R = rotation_from_axes("+Z", "+Y")
_o, pts, _e = car_points({"front": sys.argv[1] + "/front.yaml", "rear": sys.argv[1] + "/rear.yaml"})
print(json.dumps({s: {k: [round(float(x), 3) for x in (R.T @ np.asarray(p, float) + np.array([0.0, 0.0, 1000.0]))] for k, p in d.items()} for s, d in pts.items()}))
`, path.join(SUSPKIN, 'data/examples/generic_fs_car')], { env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') } }).toString());

const cur = (page: Page) => page.evaluate(() => (window as any).__guided.get().st.current);
const idle = (page: Page) => page.waitForFunction(() => !(window as any).__guided.get().busy);

async function typePoint(page: Page, p: number[]) {
  await page.getByTestId('guided-x').fill(String(p[0]));
  await page.getByTestId('guided-y').fill(String(p[1]));
  await page.getByTestId('guided-z').fill(String(p[2]));
}

test('a car typed in row by row opens as that car, and an unfinished entry is taken up again', async ({ page }) => {
  test.setTimeout(420_000);
  const dir = tmpDir('guided-');
  const env = { SUSPKIN_GUIDED: path.join(dir, 'guided.json'), SUSPKIN_AUTOSAVE: '0', SUSPKIN_UPDATE_CHECK: '0', SUSPKIN_RECOVERY: path.join(dir, 'recovery'), SUSPKIN_LOGS: path.join(dir, 'logs') };
  let eng = await freshEngine(env);
  try {
    await page.addInitScript(() => { try { localStorage.setItem('suspkin.tourOffered', 'true'); } catch { /* */ } });
    await page.goto(eng.url);
    await page.getByTestId('card-guided').click();
    const start = page.getByTestId('guided-start');
    await expect(start).toBeVisible();
    // the frame in words follows the two axes chosen
    await expect(page.getByTestId('guided-axes')).toContainText('X points forward');
    await page.getByTestId('guided-forward').selectOption('+Z');
    await page.getByTestId('guided-up').selectOption('+Y');
    await expect(page.getByTestId('guided-axes')).toContainText("X points to the car's left");
    await expect(page.getByTestId('guided-axes')).toContainText('Z points forward');
    await page.getByTestId('guided-begin').click();

    // the car's name, then the origin; Enter goes on, an empty field skips
    await expect(page.getByTestId('guided-label')).toHaveText('Car name');
    await page.getByTestId('guided-value').fill('Typed car');
    await page.keyboard.press('Enter');
    await expect(page.getByTestId('guided-label')).toHaveText('Vehicle category');
    await page.keyboard.press('Enter');
    await expect(page.getByTestId('guided-label')).toHaveText("suspkin's origin in your CAD");
    await typePoint(page, [0, 0, 1000]);
    await page.keyboard.press('Enter');
    await expect(page.getByTestId('guided-label')).toHaveText('Where your CAD origin is');
    await page.keyboard.press('Enter');
    await expect(page.getByTestId('guided-frame')).toContainText("X to the car's left, Y up, Z forward");

    // the first point: the wheel centre, with where to measure it and the reference drawing, the point ringed
    await expect(page.getByTestId('guided-label')).toHaveText('Wheel centre');
    await expect(page.getByTestId('guided-why')).toContainText('spin axis');
    await expect(page.getByTestId('guided-ref-front').locator('g[data-current="true"]')).toHaveCount(1);
    await expect(page.getByTestId('guided-own-front')).toContainText('Your points appear here');
    // three numbers copied from a table are pasted into one field
    const wc = POINTS.FL.WC;
    await page.getByTestId('guided-x').evaluate((el, text) => {
      const dt = new DataTransfer(); dt.setData('text', text);
      el.dispatchEvent(new ClipboardEvent('paste', { clipboardData: dt, bubbles: true, cancelable: true }));
    }, wc.join('\t'));
    await expect(page.getByTestId('guided-y')).toHaveValue(String(wc[1]));
    await expect(page.getByTestId('guided-z')).toHaveValue(String(wc[2]));
    await page.getByTestId('guided-next').click();
    await expect(page.getByTestId('guided-row-point:FL:WC')).toContainText(String(wc[0]));

    // a point with the wrong sign: warned beside the row, and a second Next would keep it
    await expect(page.getByTestId('guided-label')).toHaveText('Spin axis point');
    const sp = POINTS.FL.SP;
    await typePoint(page, [-sp[0], sp[1], sp[2]]);
    await page.getByTestId('guided-next').click();
    await expect(page.getByTestId('guided-warning').first()).toContainText("on the car's right");
    await expect(page.getByTestId('guided-next')).toHaveText(/Keep it and go on/);
    await expect(page.getByTestId('guided-label')).toHaveText('Spin axis point');
    await page.getByTestId('guided-x').fill(String(sp[0]));
    await expect(page.getByTestId('guided-next')).toHaveText(/Next/);
    await page.getByTestId('guided-next').click();
    await expect(page.getByTestId('guided-label')).toHaveText('Contact patch');
    // the wheel now shows in "your points so far"
    await expect(page.getByTestId('guided-own-side').locator('circle')).not.toHaveCount(0);
    await page.getByTestId('guided-skip').click();
    await expect(page.getByTestId('guided-row-point:FL:CP')).toContainText('skipped');

    // closed half way: the engine is stopped and another one started; the entry is waiting and goes on where it was
    await page.getByTestId('guided-close').click();
    await expect(page.getByTestId('guided')).toHaveCount(0);
    eng.stop();
    eng = await freshEngine(env);
    await page.goto('about:blank');
    await page.goto(eng.url);
    await page.getByTestId('card-guided').click();
    await expect(page.getByTestId('guided-waiting')).toContainText('Typed car');
    await page.getByTestId('guided-resume').click();
    await expect(page.getByTestId('guided-label')).toHaveText('Lower wishbone, front pivot');
    await expect(page.getByTestId('guided-row-point:FL:WC')).toContainText(String(wc[0]));

    // every remaining row: the example's points, the loaded radius where the contact patch was skipped
    for (let guard = 0; guard < 120; guard++) {
      await idle(page);
      const c = await cur(page);
      if (!c || c.group === 'Car data') break;
      if (c.kind === 'point') {
        const p = POINTS[c.sheet]?.[c.key];
        if (p) { await typePoint(page, p); await page.keyboard.press('Enter'); } else await page.getByTestId('guided-skip').click();
      } else if (/loaded tyre radius/.test(c.label)) {
        await page.getByTestId('guided-value').fill(String(POINTS[c.axle === 'front' ? 'FL' : 'RL'].WC[1]));       // the wheel centre's height (Y is up)
        await page.keyboard.press('Enter');
      } else await page.getByTestId('guided-skip').click();
      await page.waitForFunction((id) => (window as any).__guided.get().st.current?.id !== id, c.id);
    }
    await expect(page.getByTestId('guided-card')).toContainText('Car data');           // the points are done: the car's own numbers
    await page.screenshot({ path: path.join(DOCS, 'guided-entry-sheet.png') });
    // back to a point to picture the row in hand with both drawings, then on to one car value and the end
    await page.getByTestId('guided-row-point:FL:UBJ').click();
    await expect(page.getByTestId('guided-label')).toHaveText('Upper ball joint');
    await expect(page.getByTestId('guided-x')).toHaveValue(String(POINTS.FL.UBJ[0]));
    await expect(page.getByTestId('guided-own-front').locator('g[data-current="true"]')).toHaveCount(1);
    await page.screenshot({ path: path.join(DOCS, 'guided-entry.png') });
    await page.getByTestId('guided-row-setup:car.mass_kg').click();
    await page.getByTestId('guided-value').fill('281');
    await page.keyboard.press('Enter');
    // a click on another row right after Enter is where the screen stays (Next is one call to the engine)
    await page.getByTestId('guided-row-end').click();
    await expect(page.getByTestId('guided-end')).toBeVisible();
    await page.waitForFunction(() => !(window as any).__guided.get().busy);
    expect(await page.evaluate(() => (window as any).__guided.get().st.current)).toBeNull();
    await expect(page.getByTestId('guided-allgood')).toBeVisible();
    await expect(page.getByTestId('guided-missing')).toHaveCount(0);

    // the end: the workbook is written, read by the workbook import and checked; saved, the car opens
    await page.getByTestId('guided-finish').click();
    const xlsx = path.join(dir, 'typed car hardpoints.xlsx');
    await page.getByTestId('path-field').fill(xlsx);
    await page.getByTestId('path-ok').click();
    await expect(page.getByTestId('wb-validation')).toBeVisible({ timeout: 120_000 });
    await expect(page.getByTestId('wb-ok')).toBeVisible();
    expect(fs.existsSync(xlsx)).toBe(true);
    await page.getByTestId('wb-save').click();
    await page.getByTestId('path-field').fill(path.join(dir, 'car', 'typed_car.yaml'));
    await page.getByTestId('path-ok').click();
    await page.waitForFunction(() => (window as any).__store.get().model?.name === 'Typed car', null, { timeout: 180_000 });
    // the car is the example: its upper ball joint, in suspkin's own frame, is where the example has it
    const got = await page.evaluate(() => (window as any).__store.get().model.axles.front.points.UBJ.xyz as number[]);
    const want = JSON.parse(execFileSync('python', ['-c', 'import json,sys\nfrom suspkin.io.workbook.fill import car_points\n_o,p,_e=car_points({"front":sys.argv[1]+"/front.yaml","rear":sys.argv[1]+"/rear.yaml"})\nprint(json.dumps([float(x) for x in p["FL"]["UBJ"]]))',
      path.join(SUSPKIN, 'data/examples/generic_fs_car')], { env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') } }).toString()) as number[];
    got.forEach((v, i) => expect(v).toBeCloseTo(want[i], 2));
    // done: nothing is waiting any more
    const st = await (await page.request.get(`${eng.base}/api/guided/state`, { headers: { 'X-Suspkin-Token': TOKEN } })).json();
    expect(st).toEqual({ active: false, waiting: null });
  } finally { eng.stop(); }
});
