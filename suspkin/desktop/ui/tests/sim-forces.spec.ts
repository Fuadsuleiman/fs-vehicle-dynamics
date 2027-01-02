// The wheel force arrows on the replayed car (Simulation tab): the load, the tyre force and the grip ellipse of each
// wheel, their numbers, the camera from above and the larger view. Against the real engine server.
import { expect, test, type Page } from '@playwright/test';
import { report, watch } from './diag';

async function openSim(page: Page) {
  await page.goto('/#token=e2e');
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !s.booting && (s.openDialog || s.start || s.model); }, null, { timeout: 120_000 });
  page.on('dialog', (d) => void d.accept());
  if (await page.evaluate(() => (window as any).__store.get().model?.name !== 'generic FS car')) {
    if (!(await page.evaluate(() => (window as any).__store.get().openDialog))) await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId('example-generic_fs_car').click();
  }
  await page.waitForFunction(() => (window as any).__store.get().model?.name === 'generic FS car', null, { timeout: 120_000 });
  await page.getByTestId('tab-simulation').click();
  await expect(page.getByTestId('sim-workspace')).toBeVisible();
  await page.waitForFunction(() => !!(window as any).__sim.get().setup, null, { timeout: 60_000 });
}

async function runAndWait(page: Page) {
  const before = await page.evaluate(() => (window as any).__sim.get().runs.length);
  await page.getByTestId('sim-run').click();
  await page.waitForFunction(() => !!(window as any).__sim.get().job, null, { timeout: 10_000 }).catch(() => null);
  await page.waitForFunction((n) => { const s = (window as any).__sim.get(); return !s.job && s.runs.length > n && s.replay; }, before, { timeout: 240_000 });
}

const arrows = (page: Page) => page.evaluate(() => (window as any).__replayView.forceArrows());
const cell = async (page: Page, wheel: string, col: number) => parseFloat((await page.locator(`[data-testid="sim-wheel-forces"] tr[data-wheel="${wheel}"] td`).nth(col).innerText()).replace(/[^\d.-]/g, ''));

// a failure prints what the page and the engine were doing (tests/diag.ts)
test.beforeEach(({ page }) => { watch(page); });
test.afterEach(async ({ page }, info) => { await report(page, info); });

test('skidpad: every wheel carries a load arrow, a tyre force arrow toward the turn centre and a grip ellipse; the numbers are the run\'s', async ({ page }) => {
  await openSim(page);
  await page.getByTestId('sim-rb-skidpad').click();
  await page.waitForFunction(() => (window as any).__sim.get().trackGeo?.name?.includes('skidpad'));
  await runAndWait(page);
  // on by default, in the ribbon and on the bar under the view
  await expect(page.getByTestId('sim-forces')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.getByTestId('sim-rb-forces')).toHaveAttribute('aria-pressed', 'true');
  const hud = page.getByTestId('sim-wheel-forces');
  await expect(hud).toBeVisible();
  await expect(hud).toContainText('Grip used');
  // the frame of the hardest cornering
  const at = await page.evaluate(() => {
    const ch = (window as any).__sim.get().data.channels;
    let k = 0;
    ch.ay.forEach((a: number, i: number) => { if (Math.abs(a) > Math.abs(ch.ay[k])) k = i; });
    (window as any).__sim.set({ playing: false });
    (window as any).__replay.setT(ch.time[k]);
    return { t: ch.time[k], ay: ch.ay[k], Fz: ['FL', 'FR', 'RL', 'RR'].map((n) => ch['Fz_' + n][k]), Fy: ['FL', 'FR', 'RL', 'RR'].map((n) => ch['Fy_' + n][k]), Fx: ['FL', 'FR', 'RL', 'RR'].map((n) => ch['Fx_' + n][k]) };
  });
  expect(Math.abs(at.ay)).toBeGreaterThan(1.0);
  await page.getByTestId('sim-camera').selectOption('chase');
  await page.waitForTimeout(400);
  const a = await arrows(page);
  const view = await page.evaluate(() => { const v = (window as any).__replayView; return { yaw: v.pose.yaw, k: v.metresPerKN() }; });
  const toCentre = [-Math.sin(view.yaw) * Math.sign(at.ay), Math.cos(view.yaw) * Math.sign(at.ay)];
  const outer = at.ay > 0 ? [1, 3] : [0, 2], inner = at.ay > 0 ? [0, 2] : [1, 3];
  for (const n of [0, 1, 2, 3]) {
    // the arrows are the forces at the scale quoted in the key
    expect(a[n].load).toBeCloseTo((Math.max(at.Fz[n], 0) / 1000) * view.k, 1);
    expect(a[n].force).toBeCloseTo((Math.hypot(at.Fx[n], at.Fy[n]) / 1000) * view.k, 1);
    expect(a[n].ring).not.toBeNull();
    // the force lives inside its ellipse, give or take the combined-slip shape of the tyre
    expect(a[n].force).toBeLessThan(1.15 * Math.max(a[n].ring[0], a[n].ring[1]));
  }
  for (const n of outer) {
    expect(a[n].load).toBeGreaterThan(a[n === outer[0] ? inner[0] : inner[1]].load);     // the outer wheels carry more
    expect(a[n].dir[0] * toCentre[0] + a[n].dir[1] * toCentre[1]).toBeGreaterThan(0.8);  // and push the car into the turn
  }
  // the table reads the same numbers
  for (const [k, w] of ['FL', 'FR', 'RL', 'RR'].entries()) {
    expect(Math.abs(await cell(page, w, 0) - Math.max(at.Fz[k], 0))).toBeLessThan(25);
    expect(Math.abs(await cell(page, w, 1) - Math.hypot(at.Fx[k], at.Fy[k]))).toBeLessThan(25);
    const used = await cell(page, w, 2);
    expect(used).toBeGreaterThan(20);
    expect(used).toBeLessThan(125);
  }
  // a hard-worked tyre is not drawn in the colour of an idle one
  const okColour = await page.evaluate(() => getComputedStyle(document.documentElement).getPropertyValue('--ok').trim().toLowerCase());
  expect(a[outer[0]].colour.toLowerCase() === okColour && (await cell(page, ['FL', 'FR', 'RL', 'RR'][outer[0]], 2)) > 80).toBe(false);

  // arrow size: twice the size, twice the length, and the key says so
  const note = page.getByTestId('sim-force-scale-note');
  const before = await note.innerText();
  await page.getByTestId('sim-force-bigger').click();          // 1.5 times
  await page.getByTestId('sim-force-bigger').click();          // 2 times
  await page.waitForFunction((b) => document.querySelector('[data-testid="sim-force-scale-note"]')?.textContent !== b, before);
  expect(await page.evaluate(() => (window as any).__sim.get().forceScale)).toBe(2);
  const a2 = await arrows(page);
  expect(a2[outer[0]].load / a[outer[0]].load).toBeCloseTo(2, 1);
  expect(a2[outer[0]].ring[1] / a[outer[0]].ring[1]).toBeCloseTo(2, 1);
  await page.getByTestId('sim-force-bigger').click();          // 3 times: the longest
  await expect(page.getByTestId('sim-force-bigger')).toBeDisabled();
  for (let k = 0; k < 3; k++) await page.getByTestId('sim-force-smaller').click();
  expect(await page.evaluate(() => (window as any).__sim.get().forceScale)).toBe(1);
  await expect(note).toHaveText(before);

  // the whole-track view: longer arrows so they read from far, no ellipses, and the key follows
  await page.getByTestId('sim-rb-cam-track').click();
  await page.waitForFunction((b) => document.querySelector('[data-testid="sim-force-scale-note"]')?.textContent !== b, before);
  const far = await arrows(page);
  expect(far[outer[0]].load).toBeGreaterThan(1.5 * a[outer[0]].load);
  expect(far.every((x: any) => x.ring === null)).toBe(true);
  await expect(hud).not.toContainText('at the limit');

  // from above: the car's nose points up the screen and the ellipses are back
  await page.getByTestId('sim-rb-cam-top').click();
  await expect(page.getByTestId('sim-rb-cam-top')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.getByTestId('sim-camera')).toHaveValue('top');
  await page.waitForTimeout(400);
  const nose = await page.evaluate(() => { const v = (window as any).__replayView; const X = v.pose.X, y = v.pose.yaw; return [v.carScreen(), v.groundScreen(X.x + Math.cos(y), X.y + Math.sin(y))]; });
  expect(Math.abs(nose[1][0] - nose[0][0])).toBeLessThan(3);
  expect(nose[1][1]).toBeLessThan(nose[0][1] - 10);
  expect((await arrows(page)).every((x: any) => x.ring !== null)).toBe(true);

  // the acceleration trace: the dot sits where the car's acceleration is, a left turn on the left, in the larger view
  await page.getByTestId('sim-expand').click();
  await expect(page.getByTestId('sim-gg')).toBeVisible();
  await page.evaluate((t) => (window as any).__replay.setT(t), at.t);
  await expect(page.getByTestId('sim-gg-value')).toHaveText(`${Math.hypot(at.ay, await page.evaluate(() => { const s = (window as any).__sim.get(); const ch = s.data.channels; const i = Math.round((s.t - ch.time[0]) / (ch.time[1] - ch.time[0])); return ch.ax[i]; })).toFixed(2)} g`);
  const dot = await page.getByTestId('sim-gg-dot').evaluate((el) => [parseFloat(el.getAttribute('cx')!), parseFloat(el.getAttribute('cy')!)]);
  expect(Math.sign(59 - dot[0])).toBe(Math.sign(at.ay));
  expect(Math.abs(dot[0] - 59)).toBeGreaterThan(20);
  await page.getByTestId('sim-expand').click();

  // the replay's keys: F hides and shows the forces, 1 to 4 pick the camera, the arrows step a frame, Home rewinds, Space plays
  await page.getByTestId('sim-viewport').click({ position: { x: 300, y: 200 } });
  await page.keyboard.press('f');
  await expect(hud).toHaveCount(0);
  await page.keyboard.press('f');
  await expect(hud).toBeVisible();
  await page.keyboard.press('3');
  await expect(page.getByTestId('sim-camera')).toHaveValue('chase');
  await page.keyboard.press('4');
  await expect(page.getByTestId('sim-camera')).toHaveValue('top');
  const t0 = await page.evaluate(() => (window as any).__sim.get().t);
  await page.keyboard.press('ArrowRight');
  const t1 = await page.evaluate(() => (window as any).__sim.get().t);
  expect(t1).toBeGreaterThan(t0);
  await page.keyboard.press('Shift+ArrowLeft');
  expect(await page.evaluate(() => (window as any).__sim.get().t)).toBeLessThan(t0);
  await page.keyboard.press('Home');
  expect(await page.evaluate(() => { const s = (window as any).__sim.get(); return s.t - s.replay.t[0]; })).toBeCloseTo(0, 3);
  await page.keyboard.press(' ');
  await page.waitForFunction(() => (window as any).__sim.get().playing === true);
  await page.keyboard.press(' ');
  await page.waitForFunction(() => (window as any).__sim.get().playing === false);
  // typing in a field is typing, not a command
  const mass = page.getByTestId('sim-field-mass.total_kg');
  if (await mass.count()) { await mass.focus(); await page.keyboard.press('f'); await expect(hud).toBeVisible(); await mass.press('Escape'); }
  await page.evaluate((t) => (window as any).__replay.setT(t), at.t);

  // off: no arrows, no table; on again from the ribbon
  await page.getByTestId('sim-forces').click();
  await expect(hud).toHaveCount(0);
  await expect(page.getByTestId('sim-rb-forces')).toHaveAttribute('aria-pressed', 'false');
  // the 3D view follows the page a frame later: wait for it, do not read it in the same instant
  await expect.poll(async () => (await arrows(page)).every((x: any) => x.load === 0 && x.force === 0 && x.ring === null)).toBe(true);
  await page.getByTestId('sim-rb-forces').click();
  await expect(hud).toBeVisible();
  await expect.poll(async () => (await arrows(page))[outer[0]].load).toBeGreaterThan(0);

  // the arrows move with the car: another frame, other forces
  const l0 = (await arrows(page))[0].load;
  await page.evaluate(() => { const ch = (window as any).__sim.get().data.channels; (window as any).__replay.setT(ch.time[5]); });
  await page.waitForTimeout(200);
  expect(Math.abs((await arrows(page))[0].load - l0)).toBeGreaterThan(0.005);
});

test('larger view hides the plots and gives them back', async ({ page }) => {
  await openSim(page);
  const vp = page.getByTestId('sim-viewport');
  const h0 = (await vp.boundingBox())!.height;
  await page.getByTestId('sim-expand').click();
  await expect(page.getByTestId('sim-expand')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.locator('.simbottom')).toBeHidden();
  expect((await vp.boundingBox())!.height).toBeGreaterThan(1.5 * h0);
  await page.getByTestId('sim-expand').click();
  await expect(page.locator('.simbottom')).toBeVisible();
  expect(Math.abs((await vp.boundingBox())!.height - h0)).toBeLessThan(2);
});

test('4-post rig: the wheels show their load, and no tyre force or grip', async ({ page }) => {
  await openSim(page);
  await page.getByTestId('sim-rb-rig4').click();
  await page.waitForFunction(() => (window as any).__sim.get().track.kind === 'rig4');
  await runAndWait(page);
  const hud = page.getByTestId('sim-wheel-forces');
  await expect(hud).toBeVisible();
  await expect(hud).toContainText('Load');
  await expect(hud).not.toContainText('Grip used');
  await expect(hud).not.toContainText('Tyre force');
  const a = await arrows(page);
  expect(a.every((x: any) => x.load > 0.05 && x.force === 0 && x.ring === null)).toBe(true);
  expect(await cell(page, 'FL', 0)).toBeGreaterThan(300);
});
