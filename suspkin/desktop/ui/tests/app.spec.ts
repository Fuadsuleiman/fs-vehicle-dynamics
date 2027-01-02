// End-to-end tests of the desktop UI against the real engine server (see playwright.config.ts).
import { expect, test, type Page } from '@playwright/test';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

const SUSPKIN = path.resolve(__dirname, '../../..');
// test screenshots go to the ignored test-results folder; docs/screenshots is written only by `npm run screenshots`
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });
const PERF = path.join(__dirname, '../test-results/perf.json');
const TOKEN = 'e2e';

async function api(page: Page, p: string, body?: unknown) {
  const r = body === undefined
    ? await page.request.get(p, { headers: { 'X-Suspkin-Token': TOKEN } })
    : await page.request.post(p, { headers: { 'X-Suspkin-Token': TOKEN }, data: body });
  expect(r.ok()).toBeTruthy();
  return r.json();
}

async function openCar(page: Page, example = 'ulm019') {
  await page.goto('/#token=' + TOKEN);
  const ex = page.getByTestId(`example-${example}`);
  // a car already open on the server is reopened by the app (fresh pose, no edits); otherwise the dialog shows
  await page.waitForFunction(() => { const s = (window as any).__store.get();
    return !s.booting && (s.openDialog || s.start || (s.model && s.readoutSource[s.active] === 'exact' && s.message.startsWith('Opened'))); }, null, { timeout: 120_000 });
  const fresh = await page.evaluate(() => { const s = (window as any).__store.get(); return s.openDialog || s.start; });
  // a clean state whatever ran before: another spec may have left another car open (alignment.spec's bare car)
  const other = !fresh && await page.evaluate((n) => (window as any).__store.get().model?.name !== n, example === 'ulm019' ? 'ULM019' : example);
  if (other) {
    const discard = (d: any) => void d.accept();          // its unsaved changes are the other spec's: discarded
    page.on('dialog', discard);
    await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await ex.click();
    await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model?.name === 'ULM019' && s.readoutSource[s.active] === 'exact'; }, null, { timeout: 120_000 });
    page.off('dialog', discard);
  } else if (fresh) await ex.click();
  else expect(await page.evaluate(() => (window as any).__store.get().model.name)).toBe('ULM019');
  await expect(page.getByTestId('prop-camber_deg')).not.toHaveText('-');
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
}

async function waitTable(page: Page, key: string) {
  await page.waitForFunction((k) => !!(window as any).__store.get().tablesReady[k], key, { timeout: 120_000 });
}

/** A screen point on the tyre of a corner that picks that wheel (searched around the wheel centre). */
async function tyrePoint(page: Page, corner: string) {
  const p = await page.evaluate((c) => {
    const vp = (window as any).__vp;
    const r = vp.renderer.domElement.getBoundingClientRect();
    const wc = vp.toScreen(vp.wheelCentre(c));
    for (let rad = 10; rad < 200; rad += 6) for (let a = 0; a < 360; a += 20) {
      const x = wc.x + rad * Math.cos(a * Math.PI / 180), y = wc.y + rad * Math.sin(a * Math.PI / 180);
      if (x < 5 || y < 5 || x > r.width - 5 || y > r.height - 5) continue;
      const h = vp.pick({ clientX: r.left + x, clientY: r.top + y });
      if (h && h.kind === 'wheel' && h.corner === c) return { x: r.left + x, y: r.top + y };
    }
    return null;
  }, corner);
  expect(p).not.toBeNull();
  return p!;
}

const num = async (page: Page, id: string) => parseFloat((await page.getByTestId(id).textContent())!);

test('loads a car and shows the engine design values', async ({ page }) => {
  await openCar(page);
  await expect(page.getByTestId('tree-FL-LBJ')).toBeVisible();
  const ex = await api(page, '/api/solve', { corner: 'FL', bump: 0, rack: 0 });
  expect(await num(page, 'prop-camber_deg')).toBeCloseTo(ex.readouts.camber_deg, 3);
  expect(await num(page, 'prop-motion_ratio')).toBeCloseTo(ex.readouts.motion_ratio, 4);
  expect(await num(page, 'prop-krc_z_mm')).toBeCloseTo(ex.readouts.krc_z_mm, 2);
  await expect(page.getByTestId('residual')).toContainText('Residual');
  await expect(page.getByTestId('cond')).toContainText(ex.readouts.cond_scaled.toFixed(1));
  await expect(page.getByTestId('preset-label')).toHaveText('Formula Student limits');
});

test('middle-drag rotates the camera (Creo preset)', async ({ page }) => {
  await openCar(page);
  const q0 = await page.evaluate(() => (window as any).__vp.camera.quaternion.toArray());
  const box = (await page.getByTestId('viewport').boundingBox())!;
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down({ button: 'middle' });
  await page.mouse.move(box.x + box.width / 2 + 120, box.y + box.height / 2 + 40, { steps: 8 });
  await page.mouse.up({ button: 'middle' });
  const q1 = await page.evaluate(() => (window as any).__vp.camera.quaternion.toArray());
  const d = q0.reduce((a: number, v: number, i: number) => a + Math.abs(v - q1[i]), 0);
  expect(d).toBeGreaterThan(0.05);
});

test('wheel drag: interpolated readout matches the engine, release gives the exact value', async ({ page }) => {
  await openCar(page);
  await waitTable(page, 'bump:front:0');
  // closer view of the front left wheel, so a pixel is a fraction of a millimetre of travel
  await page.evaluate(() => { const vp = (window as any).__vp; vp.view('iso', false); });
  const p = await tyrePoint(page, 'FL');
  await page.evaluate(() => { (window as any).__kin.timings.readoutLatency = []; (window as any).__kin.timings.interpMs = []; });
  await page.mouse.move(p.x, p.y);
  await page.mouse.down();
  // aim for about 12.3 mm of bump: the screen length of a millimetre of wheel travel at the wheel centre
  const pxPerMm = await page.evaluate(() => { const vp = (window as any).__vp; const d = vp.screenZ(vp.wheelCentre('FL')); return Math.hypot(d.x, d.y); });
  // the drag gain is fixed (0.2 mm per pixel along the wheel's screen travel), not tied to the zoom
  expect(pxPerMm).toBeGreaterThan(0);
  const steps = 20, total = 12.3 / 0.2;
  for (let i = 1; i <= steps; i++) await page.mouse.move(p.x, p.y - (total * i) / steps);
  await expect(page.getByTestId('readout-source')).toHaveText('interpolated');
  const bump = await num(page, 'ro-bump');
  const mr = await num(page, 'ro-mr');
  const camber = await num(page, 'ro-camber');
  expect(bump).toBeGreaterThan(11);
  expect(bump).toBeLessThan(13.5);
  // the engine's exact value at the same bump (the readout shows 4 decimals; the 0.25 mm table is within 2e-4)
  const ex = await api(page, '/api/solve', { corner: 'FL', bump, rack: 0 });
  expect(Math.abs(mr - ex.readouts.motion_ratio)).toBeLessThan(2e-4 + 5e-5);
  expect(Math.abs(camber - ex.readouts.camber_deg)).toBeLessThan(2e-4 + 5e-4);
  // plot cursor follows the drag
  await expect(page.getByTestId('plot-value-motion_ratio')).toContainText(bump.toFixed(2));
  await page.screenshot({ path: path.join(SHOTS, 'drag-in-progress.png') });
  const perf = await page.evaluate(() => {
    const vp = (window as any).__vp, k = (window as any).__kin;
    const ft = vp.perf.frameTimes.slice(1);
    return { frameTimesMs: ft, renderMs: vp.perf.lastRenderMs, readoutLatencyMs: k.timings.readoutLatency, interpMs: k.timings.interpMs,
      sweeps: k.timings.sweepPrecompute };
  });
  await page.mouse.up();
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
  const mrExact = await num(page, 'ro-mr');
  const b2 = await num(page, 'ro-bump');
  const ex2 = await api(page, '/api/solve', { corner: 'FL', bump: b2, rack: 0 });
  expect(mrExact).toBeCloseTo(ex2.readouts.motion_ratio, 4);
  expect(await num(page, 'ro-wr')).toBeCloseTo(ex2.readouts.wheel_rate_N_per_mm, 2);
  const exp = await page.evaluate(() => (window as any).__kin.timings.exactSolveMs.slice(-1)[0]);
  fs.mkdirSync(path.dirname(PERF), { recursive: true });
  fs.writeFileSync(PERF, JSON.stringify({ ...perf, exactSolveRoundTripMs: exp }, null, 1));
});

test('a limit stop names the engine status', async ({ page }) => {
  await openCar(page);
  await waitTable(page, 'rack:front:0');
  await page.getByTestId('motion-steer').click();
  const v = page.getByTestId('slider-value');
  await v.fill('-29.5');
  await v.press('Enter');
  await expect(page.getByTestId('limit')).toContainText('TRAVEL_LIMIT');
  await expect(page.getByTestId('limit')).toContainText('Stopped at rack');
  // the rack is committed once both front corners have solved exactly at the clamped value
  await expect.poll(() => page.evaluate(() => (window as any).__store.get().rack)).toBeLessThan(-20);
  const rack = await page.evaluate(() => (window as any).__store.get().rack);
  expect(rack).toBeGreaterThan(-29.5);
  // and the bump drag stops at the end of the swept range with its own message
  await page.getByTestId('motion-bump').click();
  await v.fill('0'); await v.press('Enter');
  await waitTable(page, 'bump:front:0');
  await page.evaluate(() => (window as any).__store.set({ rack: 0, limit: null }));
  // inside the solved range but past the car's travel (its damper): the pose solves and the banner names the limit
  const t = await page.evaluate(() => (window as any).__store.get().model.axles.front.travel.fs);
  await v.fill(String(Math.ceil(t.range[1]) + 1)); await v.press('Enter');
  await expect(page.getByTestId('limit')).toContainText('Beyond the bump travel');
  await page.evaluate(() => (window as any).__store.set({ limit: null }));
  // past the precomputed table (the car's travel plus its margin, both axles): the end of the swept range
  const R = await page.evaluate(() => (window as any).__kin.range());
  await v.fill(String(R + 5)); await v.press('Enter');
  await expect(page.getByTestId('limit')).toContainText('end of the swept range');
});

test('theme switch: light, dark, follow system', async ({ page }) => {
  await openCar(page);
  await waitTable(page, 'bump:front:0');
  await page.waitForFunction(() => (window as any).__store.get().progress === null, null, { timeout: 120_000 });
  await page.getByTestId('tab-view').click();
  await page.getByTestId('theme-light').click();
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'light');
  const bgLight = await page.evaluate(() => getComputedStyle(document.body).backgroundColor);
  await page.screenshot({ path: path.join(SHOTS, 'main-light.png') });
  await page.getByTestId('theme-dark').click();
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'dark');
  const bgDark = await page.evaluate(() => getComputedStyle(document.body).backgroundColor);
  expect(bgDark).not.toEqual(bgLight);
  await page.getByTestId('tab-kinematics').click();
  await page.waitForTimeout(500);
  await page.screenshot({ path: path.join(SHOTS, 'main-dark.png') });
  const linkColour = () => page.evaluate(() => (window as any).__vp.corners.FL.links[0].mesh.material.color.getHexString());
  await page.emulateMedia({ colorScheme: 'dark' });
  await page.getByTestId('tab-view').click();
  await page.getByTestId('theme-system').click();
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'dark');
  await expect.poll(linkColour).toBe('5b9be0');                 // the 3D view follows the OS theme too
  await page.emulateMedia({ colorScheme: 'light' });
  await expect(page.locator('html')).toHaveAttribute('data-theme', 'light');
  await expect.poll(linkColour).toBe('2b6cb0');
  await page.getByTestId('theme-light').click();
});

test('checker shows the same findings as python -m suspkin check', async ({ page }) => {
  await openCar(page);
  await page.getByTestId('tab-checks').click();
  await page.getByTestId('run-checks').click();
  const rows = page.getByTestId('finding-row');
  await expect(rows.first()).toBeVisible({ timeout: 120_000 });
  const ui = await rows.evaluateAll((els) => els.map((e) => `${(e as HTMLElement).dataset.check} ${(e as HTMLElement).dataset.corner} ${(e as HTMLElement).dataset.pose}`));
  let out: string;
  try {
    out = execFileSync('python', ['-m', 'suspkin', 'check', 'data/examples/ulm019/project.yaml', '--preset', 'fs'],
      { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, encoding: 'utf8' });
  } catch (e: any) { out = e.stdout; }              // the CLI exits 2 when it finds critical issues
  const cli = out.split('\n').filter((l) => /^(CRITICAL|WARNING|INFO)\s/.test(l)).map((l) => {
    const m = l.match(/^(\S+)\s+(\S+)\s+(\S+)\s+(.*?)\s{2,}/)!;
    return `${m[2]} ${m[3]} ${m[4]}`;
  });
  expect(ui).toEqual(cli);
  // the ribbon's counts are the engine's: passed = checks run - errors - warnings
  const sm = out.match(/(\d+) critical, (\d+) warning, \d+ info; (\d+) checks run/)!;
  const passed = Number(sm[3]) - Number(sm[1]) - Number(sm[2]);
  await expect(page.getByTestId('passed')).toHaveText(`${passed} passed`);
  expect(passed).toBeGreaterThan(30);               // the count moves as checks are added; the UI must equal the CLI (above)
  await rows.first().click();
  await expect(page.getByText('Why it matters')).toBeVisible();
  // select the damper finding, see its detail, then show it in 3D at its pose
  await page.locator('[data-testid=finding-row][data-check="damper.stroke"][data-corner="FL"]').click();
  await page.screenshot({ path: path.join(SHOTS, 'checker.png') });
  await page.getByTestId('show-in-3d').click();
  // the travel follows the car: the damper tops out short of the preset's 25 mm, and the finding is posed there
  const pose = await page.evaluate(() => (window as any).__store.get().report.findings.find((f: any) => f.id === 'damper.stroke' && f.where.corner === 'FL').pose.bump);
  expect(pose).toBeGreaterThan(-25);
  await expect(page.getByTestId('info-bump')).toHaveText(pose.toFixed(2));
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
  const sel = await page.evaluate(() => (window as any).__store.get().selection);
  expect(sel).toEqual({ type: 'corner', corner: 'FL' });
});

test('steer typed before the rack table is ready stops at the rack limit with consistent geometry', async ({ page }) => {
  await openCar(page);
  // straight away: the rack table is still being computed
  await page.getByTestId('motion-steer').click();
  const v = page.getByTestId('slider-value');
  await v.fill('-29.5');
  await v.press('Enter');
  await expect(page.getByTestId('limit')).toContainText(/rack -?\d/);
  await expect(page.getByTestId('limit')).toContainText('TRAVEL_LIMIT');
  await expect(page.getByTestId('limit')).not.toContainText('bump');
  await page.waitForFunction(() => { const k = (window as any).__kin; return !k.inflight; });
  const st = await page.evaluate(() => { const s = (window as any).__store.get(); return { rack: s.rack, bump: s.bump.FL, src: s.readoutSource.FL }; });
  expect(st.rack).toBeGreaterThan(-29.5);
  // what is shown is the engine's solve at the pose the store says
  const ex = await api(page, '/api/solve', { corner: 'FL', bump: st.bump, rack: st.rack });
  expect(ex.ok).toBeTruthy();
  await expect.poll(async () => num(page, 'prop-toe_deg')).toBeCloseTo(ex.readouts.toe_deg, 3);
  const tro = await page.evaluate(() => (window as any).__kin.points.FL.TRO);
  expect(Math.hypot(tro[0] - ex.points.TRO[0], tro[1] - ex.points.TRO[1], tro[2] - ex.points.TRO[2])).toBeLessThan(0.05);
});

test('when the engine stops the app says so, keeps the last pose and restarts', async ({ page }) => {
  // a private engine on its own port, so stopping it does not affect the other tests
  const { spawn } = await import('node:child_process');
  const start = () => spawn('python', ['-m', 'suspkin', 'serve', '--port', '8779', '--token', 'down', '--ui', path.join(SUSPKIN, 'desktop/ui/dist')],
    { cwd: SUSPKIN, env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') }, stdio: ['ignore', 'pipe', 'inherit'] });
  const ready = (p: ReturnType<typeof start>) => new Promise<void>((res) => p.stdout!.on('data', (d) => { if (String(d).includes('listening')) res(); }));
  let proc = start();
  await ready(proc);
  try {
    await page.goto('http://127.0.0.1:8779/#token=down');
    await page.getByTestId('example-ulm019').click();
    await expect(page.getByTestId('readout-source')).toHaveText('exact');
    const before = await num(page, 'ro-camber');
    proc.kill('SIGKILL');
    await new Promise((r) => setTimeout(r, 300));
    const v = page.getByTestId('slider-value');
    await v.fill('12');
    await v.press('Enter');
    await expect(page.getByTestId('engine-down')).toBeVisible();
    await expect(page.getByTestId('engine-down')).toContainText('Engine stopped');
    await expect(page.locator('body')).not.toContainText('Failed to fetch');
    // geometry, readouts and the pose label still belong together: back at the last solved pose
    expect(await num(page, 'ro-camber')).toBe(before);
    expect(await page.evaluate(() => (window as any).__store.get().bump.FL)).toBe(0);
    proc = start();
    await ready(proc);
    await page.getByTestId('restart-engine').click();
    await expect(page.getByTestId('engine-down')).toBeHidden();
    await expect(page.getByTestId('readout-source')).toHaveText('exact');
  } finally {
    proc.kill('SIGKILL');
  }
});
