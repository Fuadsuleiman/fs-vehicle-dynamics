// Undo and redo beyond hardpoints: Car data, the Simulation setup and the Setup lab are steps of the same Ctrl+Z
// stack as a point move, in the order they were made, on whichever tab is open.
import { expect, test, type Page } from '@playwright/test';

async function openExample(page: Page, example = 'generic_fs_car') {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  const discard = (d: any) => void d.accept();
  page.on('dialog', discard);
  await page.evaluate(async (ex) => { await (window as any).__kin.open({ example: ex }); }, example);
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && !s.model.edited && s.readoutSource.FL === 'exact'; }, null, { timeout: 120_000 });
  page.off('dialog', discard);
}

const stack = (page: Page) => page.evaluate(() => { const s = (window as any).__store.get(); return { undo: s.undo.map((e: any) => e.kind ?? 'point'), redo: s.redo.map((e: any) => e.kind ?? 'point') }; });
const carValue = (page: Page, id: string) => page.evaluate(async (fid) => {
  const r = await fetch('/api/car_data', { headers: { 'X-Suspkin-Token': 'e2e' } }).then((x) => x.json());
  const f = r.fields.find((x: any) => x.id === fid);
  return f.source === 'project' ? f.value : null;
}, id);

test('car data, the simulation setup and the lab are undone and redone with Ctrl+Z and Ctrl+Y, in order', async ({ page }) => {
  test.setTimeout(420_000);
  await openExample(page);
  // reset what an earlier test may have left in the shared engine's simulation setup
  await page.evaluate(async () => { await fetch('/api/sim/setup', { method: 'POST', headers: { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' }, body: JSON.stringify({ reset: true }) }); });
  expect((await stack(page)).undo).toEqual([]);

  // 1. Car data: the CG height
  const cg0 = await carValue(page, 'cg_height_mm');
  await page.getByTestId('rb-cardata').click();
  await expect(page.getByTestId('cardata-dialog')).toBeVisible();
  await page.getByTestId('cd-cg_height_mm').fill('312');
  await page.getByTestId('cardata-apply').click();
  await expect(page.getByTestId('cardata-done')).toContainText('Applied');
  await page.getByTestId('cardata-dialog').getByRole('button', { name: 'Close' }).first().click();
  expect(await carValue(page, 'cg_height_mm')).toBe(312);
  expect((await stack(page)).undo).toEqual(['cardata']);
  await expect(page.getByTestId('undo')).toHaveAttribute('title', /Undo .*car data.* \(Ctrl\+Z\)/);

  // 2. the Simulation setup: the mass
  await page.getByTestId('tab-simulation').click();
  const mass = page.getByTestId('sim-field-mass.total_kg');
  await expect(mass).toBeVisible({ timeout: 120_000 });
  const m0 = parseFloat(await mass.inputValue());
  await mass.fill(String(m0 + 20));
  await mass.press('Enter');
  await expect.poll(async () => page.evaluate(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'mass.total_kg').value)).toBe(m0 + 20);
  expect((await stack(page)).undo).toEqual(['cardata', 'sim']);
  await expect.poll(() => page.evaluate(async () => (await fetch('/api/dirty', { headers: { 'X-Suspkin-Token': 'e2e' } }).then((r) => r.json())).simulation)).toBe(true);

  // 3. the Setup lab: the front spring of setup B, stepped three times quickly, is one step
  await page.getByTestId('tab-lab').click();
  await expect(page.getByTestId('lab-kpis')).toBeVisible({ timeout: 180_000 });
  const knob = await page.evaluate(() => { const l = (window as any).__lab.get(); const k = l.knobs.find((x: any) => x.id === 'spring_front'); return { v: l.values.b.spring_front as number, step: k.step as number }; });
  await page.evaluate((k) => { const l = (window as any).__lab; for (let i = 1; i <= 3; i++) l.setKnob('b', 'spring_front', k.v + i * k.step); }, knob);
  const labB = () => page.evaluate(() => (window as any).__lab.get().values.b.spring_front as number);
  expect(await labB()).toBeCloseTo(knob.v + 3 * knob.step, 6);
  expect((await stack(page)).undo).toEqual(['cardata', 'sim', 'lab']);
  await expect(page.getByTestId('undo')).toHaveAttribute('title', /setup B/);
  // typed into the knob's field: Ctrl+Z there is the field's own typing undo, not the app's
  const field = page.getByTestId('lab-b-spring_front');
  await field.focus();
  await page.keyboard.press('Control+z');
  expect((await stack(page)).undo).toEqual(['cardata', 'sim', 'lab']);
  await field.blur();

  // Ctrl+Z three times, from the lab tab: the lab, then the simulation setup, then the car data
  const simMass = () => page.evaluate(() => (window as any).__sim.get().setup.fields.find((f: any) => f.key === 'mass.total_kg').value as number);
  await page.locator('body').click({ position: { x: 5, y: 300 } });
  await page.keyboard.press('Control+z');
  await expect.poll(labB).toBeCloseTo(knob.v, 6);
  expect(await stack(page)).toEqual({ undo: ['cardata', 'sim'], redo: ['lab'] });
  expect(await page.evaluate(() => (window as any).__store.get().message)).toMatch(/^Undone: .*setup B/);
  await page.keyboard.press('Control+z');
  await expect.poll(simMass).toBe(m0);
  await expect.poll(async () => (await stack(page)).redo).toEqual(['lab', 'sim']);
  // the setup is exactly the saved one again: nothing unsaved in the simulation
  await expect.poll(() => page.evaluate(async () => (await fetch('/api/dirty', { headers: { 'X-Suspkin-Token': 'e2e' } }).then((r) => r.json())).simulation)).toBe(false);
  await page.keyboard.press('Control+z');
  await expect.poll(() => carValue(page, 'cg_height_mm')).toBe(cg0);
  await expect.poll(async () => await stack(page)).toEqual({ undo: [], redo: ['lab', 'sim', 'cardata'] });
  await expect(page.getByTestId('undo')).toBeDisabled();

  // Ctrl+Y and Ctrl+Shift+Z bring them back, in the order they were made
  await page.keyboard.press('Control+y');
  await expect.poll(() => carValue(page, 'cg_height_mm')).toBe(312);
  await page.keyboard.press('Control+Shift+z');
  await expect.poll(simMass).toBe(m0 + 20);
  await page.getByTestId('redo').click();
  await expect.poll(labB).toBeCloseTo(knob.v + 3 * knob.step, 6);
  await expect.poll(async () => await stack(page)).toEqual({ undo: ['cardata', 'sim', 'lab'], redo: [] });

  // a reset and a copy in the lab are steps too
  await page.getByTestId('lab-reset-b').click();
  expect(await labB()).toBeCloseTo(knob.v, 6);
  await page.getByTestId('undo').click();
  await expect.poll(labB).toBeCloseTo(knob.v + 3 * knob.step, 6);

  // sending B to the Simulation tab is one setup step; undone, the simulation's spring is the old one
  await page.getByTestId('lab-send-b').click();
  await expect(page.getByTestId('lab-message')).toContainText('Simulation');
  await expect.poll(async () => (await stack(page)).undo.slice(-1)).toEqual(['sim']);
  await page.getByTestId('undo').click();
  await expect.poll(async () => (await stack(page)).redo.slice(-1)).toEqual(['sim']);

  // another setup loaded as a whole: its steps leave the stack, the others stay
  await page.getByTestId('redo').click();
  await expect.poll(async () => (await stack(page)).undo.filter((k) => k === 'sim').length).toBe(2);
  await page.evaluate(async () => { await fetch('/api/sim/setup', { method: 'POST', headers: { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' }, body: JSON.stringify({ reset: true }) }); });
  // the engine refuses a step whose state it no longer keeps; the step is dropped and the next Ctrl+Z goes on
  await page.locator('body').click({ position: { x: 5, y: 300 } });
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await stack(page)).undo.filter((k) => k === 'sim').length).toBe(1);
  // leave the shared engine clean for the next test
  await page.evaluate(async () => {
    const h = { 'X-Suspkin-Token': 'e2e', 'Content-Type': 'application/json' };
    await fetch('/api/sim/setup', { method: 'POST', headers: h, body: JSON.stringify({ reset: true }) });
  });
});
