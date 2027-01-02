// The Alignment panel (set a shim, see the camber change; type a target, see the adjuster), undo, the setup sheet
// export, the Car data form and its missing-data lines, and the bump slider following the damper stroke.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { report, watch } from './diag';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });
const GENERIC = path.resolve(__dirname, '../../../data/examples/generic_fs_car');

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  const discard = (d: any) => void d.accept();
  page.on('dialog', discard);
  await page.evaluate(async (ex) => { await (window as any).__kin.open({ example: ex }); }, example);
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && !s.model.edited && s.readoutSource.FL === 'exact'; }, null, { timeout: 120_000 });
  page.off('dialog', discard);
}

const num = async (page: Page, id: string) => parseFloat(await page.getByTestId(id).inputValue());

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('alignment panel: a shim changes the camber on both sides, a typed target solves the shims, undo', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('rb-alignment').click();
  await expect(page.getByTestId('align-panel')).toBeVisible();
  await expect(page.getByTestId('align-FL-camber_deg')).toBeVisible();
  const cam0 = await num(page, 'align-FL-camber_deg');
  const ro0 = await page.getByTestId('ro-camber').textContent();
  // set an adjuster: +1.0 mm of shims on the front left (linked: the front right follows)
  const shim = page.getByTestId('align-FL-camber_shim_mm');
  await shim.click(); await shim.fill('1'); await shim.press('Enter');
  await expect(page.getByTestId('align-FL-camber_shim_mm-garage')).toHaveText('add 1 shim of 1.0 mm');
  // the baseline is the CAD geometry: the change went into a new setup
  await expect(page.getByTestId('align-setup')).toHaveValue('setup 1');
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeGreaterThan(cam0 + 0.1);
  const cam1 = await num(page, 'align-FL-camber_deg');
  expect(await num(page, 'align-FR-camber_deg')).toBeCloseTo(cam1, 3);
  await expect(page.getByTestId('align-FL-camber_deg-diff')).toContainText('vs CAD');
  // the geometry and every readout follow: the exact solve in the 3D readout box
  await expect(page.getByTestId('ro-camber')).not.toHaveText(ro0 ?? '');
  expect(parseFloat((await page.getByTestId('ro-camber').textContent())!)).toBeCloseTo(cam1, 3);
  await expect(page.getByTestId('window-title')).toContainText('*');
  // a point the setup moved: Properties edit its CAD position and show the aligned one
  await page.evaluate(() => (window as any).__store.set({ selection: { type: 'point', corner: 'FL', key: 'UBJ' } }));
  await expect(page.getByTestId('pos-head')).toContainText('CAD position');
  await expect(page.getByTestId('pos-aligned')).toBeVisible();
  await page.evaluate(() => (window as any).__store.set({ selection: null }));
  await page.screenshot({ path: path.join(SHOTS, 'alignment-panel.png') });
  // type a target: camber -2.0 deg; the shims are solved and shown in garage units
  const cam = page.getByTestId('align-FL-camber_deg');
  await cam.click(); await cam.fill('-2'); await cam.press('Enter');
  await expect(page.getByTestId('align-solved')).toContainText('camber shims remove');
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(-2.0, 3);
  expect(await num(page, 'align-FL-camber_shim_mm')).toBeLessThan(-1);
  await expect(page.getByTestId('align-FL-camber_shim_mm-garage')).toContainText('remove');
  // a toe target on the rear: tie rod (toe link) turns
  const toe = page.getByTestId('align-RL-toe_deg');
  await toe.click(); await toe.fill('0.1'); await toe.press('Enter');
  await expect.poll(() => num(page, 'align-RL-toe_deg')).toBeCloseTo(0.1, 3);
  await expect(page.getByTestId('align-RL-toe_turns-garage')).toContainText('turns');
  await page.screenshot({ path: path.join(SHOTS, 'alignment-target.png') });
  // undo twice: back to +1.0 mm of shims, then redo
  await page.getByTestId('undo').click();
  await expect.poll(() => num(page, 'align-RL-toe_turns')).toBe(0);
  await page.getByTestId('undo').click();
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(cam1, 3);
  await page.getByTestId('redo').click();
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(-2.0, 3);
  // unlink the front right and give it its own shims
  await page.getByTestId('align-link-FR').click();
  await expect(page.getByTestId('align-link-FR')).toHaveAttribute('aria-pressed', 'true');
  const fr = page.getByTestId('align-FR-camber_shim_mm');
  await fr.click(); await fr.fill('0'); await fr.press('Enter');
  await expect.poll(() => num(page, 'align-FR-camber_deg')).toBeCloseTo(cam0, 3);
  expect(await num(page, 'align-FL-camber_deg')).toBeCloseTo(-2.0, 3);
  // the right corner differs from the left: refused until the symmetric approximation is chosen, said everywhere
  await expect(page.getByTestId('align-asym')).toContainText('FR is set on its own');
  await expect(page.getByTestId('asym-banner')).toBeVisible();
  await page.evaluate(() => (window as any).__store.set({ active: 'FR' }));
  await expect(page.getByTestId('ro-asym')).toContainText("Alignment panel");
  await expect(page.getByTestId('prop-asym')).toContainText('Alignment panel');
  await expect(page.getByTestId('prop-camber_deg')).toHaveCount(0);
  await page.getByTestId('align-symmetric').click();
  await expect(page.getByTestId('align-asym')).toContainText('Symmetric approximation');
  await expect(page.getByTestId('ro-asym')).toContainText("left corner's setting");
  await expect(page.getByTestId('prop-asym')).toContainText('Symmetric approximation');
  await expect(page.getByTestId('asym-banner')).toContainText('Symmetric approximation');
  await page.screenshot({ path: path.join(SHOTS, 'alignment-symmetric.png') });
  await page.evaluate(() => (window as any).__store.set({ active: 'FL' }));
  // a named setup, then reset to baseline
  await page.getByTestId('align-new').click();
  await page.getByTestId('name-field').fill('wet');
  await page.getByTestId('name-ok').click();
  await expect(page.getByTestId('align-setup')).toHaveValue('wet');
  await page.getByTestId('align-reset').click();
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(cam0, 3);
  await page.getByTestId('align-setup').selectOption('setup 1');
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(-2.0, 3);
  await page.getByTestId('align-setup').selectOption('baseline');
  await expect.poll(() => num(page, 'align-FL-camber_deg')).toBeCloseTo(cam0, 3);
  await expect(page.getByTestId('align-baseline-note')).toBeVisible();
});

test('setup sheet: PDF and workbook of a named setup', async ({ page }) => {
  await openExample(page);
  await page.getByTestId('rb-alignment').click();
  const shim = page.getByTestId('align-FL-camber_shim_mm');
  await shim.click(); await shim.fill('2.4'); await shim.press('Enter');
  await expect(page.getByTestId('align-FL-camber_shim_mm-garage')).toHaveText('add 2 shims of 1.0 mm plus 0.40 mm');
  await page.getByTestId('rb-setupsheet').click();
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-sheet-'));
  await page.getByTestId('sheet-path').fill(path.join(dir, 'car sheet'));
  await page.screenshot({ path: path.join(SHOTS, 'alignment-sheet-dialog.png') });
  await page.getByTestId('sheet-go').click();
  await expect(page.getByTestId('sheet-done')).toBeVisible({ timeout: 60_000 });
  for (const f of ['car sheet.pdf', 'car sheet.xlsx']) expect(fs.statSync(path.join(dir, f)).size, f).toBeGreaterThan(2000);
  expect(fs.readFileSync(path.join(dir, 'car sheet.pdf')).subarray(0, 4).toString()).toBe('%PDF');
});

test('car data: missing lines, the form, and the bump slider following the damper stroke', async ({ page }) => {
  // a car with no vehicle data (as a STEP import leaves it)
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-bare-'));
  for (const ax of ['front', 'rear']) {
    const t = fs.readFileSync(path.join(GENERIC, `${ax}.yaml`), 'utf8');
    fs.writeFileSync(path.join(dir, `${ax}.yaml`), t.replace(/\nvehicle:\n(  .*\n)+/, '\n'));
  }
  fs.writeFileSync(path.join(dir, 'project.yaml'), 'schema: suspkin.project/1\nschema_version: 1\nname: bare car\ncorners: {front: front.yaml, rear: rear.yaml}\n');
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  await page.evaluate(async (p) => { await (window as any).__kin.open({ path: p }); }, path.join(dir, 'project.yaml'));
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model?.name === 'bare car' && s.readoutSource.FL === 'exact'; }, null, { timeout: 120_000 });
  await expect(page.getByTestId('ro-wr')).toHaveText('not set');
  const line = page.getByTestId('missing-spring_rate_front');
  await expect(line).toContainText('Front spring rate not set: wheel rate, roll stiffness and the simulation need it');
  await expect(page.getByTestId('missing-damper_stroke_mm.front')).toContainText("the travel is the preset's 25 mm");
  // the slider: the preset's travel, and the hint says so
  const slider = page.getByTestId('slider');
  await expect(slider).toHaveAttribute('max', '30');
  await expect(page.locator('.motionbar .hint')).toContainText('preset design travel');
  await page.screenshot({ path: path.join(SHOTS, 'cardata-missing.png') });
  // Set opens the form on that field
  await page.getByTestId('missing-set-spring_rate_front').click();
  await expect(page.getByTestId('cardata-dialog')).toBeVisible();
  await expect(page.getByTestId('cd-spring_rate_front')).toBeFocused();
  await page.getByTestId('cd-spring_rate_front').fill('40');
  await page.getByTestId('cd-damper_stroke_mm.front').fill('50');
  await page.getByTestId('cd-damper_compressed_at_design_mm.front').fill('20');
  await page.getByTestId('cd-brake_reaction.rear').selectOption('inboard');
  await page.screenshot({ path: path.join(SHOTS, 'cardata-form.png') });
  await page.getByTestId('cardata-apply').click();
  await expect(page.getByTestId('cardata-done')).toContainText('Applied');
  await page.getByRole('dialog', { name: 'Car data' }).getByRole('button', { name: 'Close' }).first().click();
  await expect(page.getByTestId('missing-spring_rate_front')).toHaveCount(0);
  await expect(page.getByTestId('ro-wr')).not.toHaveText('not set');
  // the slider now spans the front damper's travel plus the shaded margin, and the hint names the limits
  const t = await page.evaluate(() => (window as any).__store.get().model.axles.front.travel.fs);
  expect(t.bump.source).toBe('damper');
  expect(t.rebound.source).toBe('damper');
  await expect(slider).toHaveAttribute('max', String(Math.ceil((t.range[1] + t.margin_mm) * 4) / 4));
  await expect(slider).toHaveAttribute('min', String(Math.floor((t.range[0] - t.margin_mm) * 4) / 4));
  await expect(page.locator('.motionbar .hint')).toContainText(`bump ${t.bump.value_mm.toFixed(1)} mm: damper fully compressed`);
  await expect(page.getByTestId('beyond-hi')).toBeVisible();
  // the beyond-limit shading has its tooltip: the slider's title names the limit under the pointer
  const box = (await slider.boundingBox())!;
  await page.mouse.move(box.x + box.width - 3, box.y + box.height / 2);
  await expect(slider).toHaveAttribute('title', /Beyond the bump travel: damper fully compressed/);
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await expect(slider).toHaveAttribute('title', '');
  // beyond the damper's bump end the slider still moves, and the banner says which limit it is past
  await page.getByTestId('slider-value').fill(String(Math.ceil(t.range[1]) + 2));
  await page.getByTestId('slider-value').press('Enter');
  await expect(page.getByTestId('limit')).toContainText('Beyond the bump travel');
  await expect(page.getByTestId('ro-bump')).toHaveText((Math.ceil(t.range[1]) + 2).toFixed(2));     // solved there
  await page.screenshot({ path: path.join(SHOTS, 'slider-damper-travel.png') });
  // a stiffer design position: less compressed at ride height gives more bump travel; a CG in metres is warned
  await page.getByTestId('rb-cardata').click();
  await page.getByTestId('cd-cg_height_mm').fill('0.28');
  await page.getByTestId('cd-damper_compressed_at_design_mm.front').fill('10');
  await page.getByTestId('cardata-apply').click();
  await expect(page.getByTestId('cardata-done')).toContainText('Applied');
  await expect(page.getByTestId('cardata-warning')).toContainText('metres');
  // a share typed as a percentage is refused with the hint, and nothing changes
  await page.getByTestId('cd-front_weight_fraction').fill('47');
  await page.getByTestId('cardata-apply').click();
  await expect(page.getByTestId('cardata-error')).toContainText('did you mean 0.47?');
  await page.getByTestId('cd-front_weight_fraction').fill('');
  const t2 = await page.evaluate(() => (window as any).__store.get().model.axles.front.travel.fs);
  expect(t2.range[1]).toBeGreaterThan(t.range[1] + 5);
  await expect(slider).toHaveAttribute('max', String(Math.ceil((t2.range[1] + t2.margin_mm) * 4) / 4));
});
