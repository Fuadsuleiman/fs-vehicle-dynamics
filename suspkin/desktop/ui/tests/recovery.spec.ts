// Autosave and crash recovery: unsaved work survives the loss of the engine process and of the whole app, and is
// offered back; choosing to lose it removes the copy. An engine of its own, so it can be killed.
import { expect, test, type Page } from '@playwright/test';
import { spawn, type ChildProcess } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SUSPKIN = path.resolve(__dirname, '../../..');
const PORT = '8781';
const URL = `http://127.0.0.1:${PORT}/#token=rec`;

function engine(dir: string): Promise<ChildProcess> {
  const p = spawn('python', ['-m', 'suspkin', 'serve', '--port', PORT, '--token', 'rec', '--ui', path.join(SUSPKIN, 'desktop/ui/dist')],
    { cwd: SUSPKIN, stdio: ['ignore', 'pipe', 'inherit'], env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src'), SUSPKIN_AUTOSAVE: '1', SUSPKIN_AUTOSAVE_DELAY_S: '0',
      SUSPKIN_RECOVERY: path.join(dir, 'recovery'), SUSPKIN_RECENT: path.join(dir, 'recent.json'), SUSPKIN_SIM_STORE: path.join(dir, 'runs') } });
  return new Promise((res) => p.stdout!.on('data', (d) => { if (String(d).includes('listening')) res(p); }));
}

/** A car of the user's own (a copy of the example), so it can be saved. */
function ownCar(dir: string): string {
  const src = path.join(SUSPKIN, 'data/examples/generic_fs_car'), dst = path.join(dir, 'car');
  fs.mkdirSync(dst, { recursive: true });
  for (const f of ['front.yaml', 'rear.yaml', 'project.yaml']) fs.copyFileSync(path.join(src, f), path.join(dst, f));
  return path.join(dst, 'project.yaml');
}

const copies = (dir: string) => (fs.existsSync(path.join(dir, 'recovery')) ? fs.readdirSync(path.join(dir, 'recovery')).filter((f) => f.endsWith('.json')) : []);
const openCar = (page: Page, p: string) => page.evaluate((q) => (window as any).__kin.open({ path: q }), p);
const point = (page: Page, key: string) => page.evaluate((k) => (window as any).__store.get().model.axles.front.points[k].xyz as number[], key);
/** A fresh start of the page (a new app window) against the engine now running. */
async function ready(page: Page) {
  await page.goto('about:blank');
  await page.goto(URL);
  await page.waitForFunction(() => { const s = (window as any).__store?.get(); return s && !s.booting; }, null, { timeout: 120_000 });
}

test('unsaved work survives a crash of the engine and of the app, and is put back or discarded as the user says', async ({ page }) => {
  test.setTimeout(300_000);
  page.on('dialog', (d) => void d.accept());
  await page.addInitScript(() => { try { localStorage.setItem('suspkin.tourOffered', 'true'); } catch { /* about:blank */ } });
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-rec-'));
  const car = ownCar(dir);
  let proc = await engine(dir);
  try {
    await ready(page);
    await openCar(page, car);
    await expect(page.getByTestId('readout-source')).toHaveText('exact');
    const before = await point(page, 'UF');
    const moved = [before[0] + 6, before[1], before[2] + 4];
    expect(await page.evaluate((v) => (window as any).__kin.edit('front', 'UF', v), moved)).toBe(true);
    await expect.poll(() => copies(dir).length).toBe(1);

    // 1. the engine dies: after the restart the move is back without a question, and the app says so
    proc.kill('SIGKILL');
    await new Promise((r) => setTimeout(r, 300));
    const v = page.getByTestId('slider-value');
    await v.fill('8');
    await v.press('Enter');
    await expect(page.getByTestId('engine-down')).toBeVisible();
    proc = await engine(dir);
    await page.getByTestId('restart-engine').click();
    await expect(page.getByTestId('engine-down')).toBeHidden();
    await expect.poll(() => page.evaluate(() => (window as any).__store.get().message), { timeout: 60_000 }).toContain('Engine restarted. Recovered 1 hardpoint move');
    await expect(page.getByTestId('recovery-dialog')).toHaveCount(0);
    expect(await point(page, 'UF')).toEqual(moved);
    await expect(page.getByTestId('readout-source')).toHaveText('exact');
    expect(await page.evaluate(() => (window as any).__files.get().dirty.kinematics)).toBe(true);

    // 2. the whole app goes (a power cut): a new start offers the work on the start screen
    proc.kill('SIGKILL');
    proc = await engine(dir);
    await ready(page);
    const cards = page.getByTestId('recovery-cards');
    await expect(cards).toBeVisible();
    await expect(page.getByTestId('recovery-row')).toHaveCount(1);
    await expect(cards).toContainText('generic FS car');
    await expect(cards).toContainText('1 hardpoint move');
    // opening the car the usual way asks first, and nothing can be changed behind the question
    await openCar(page, car);
    const dlg = page.getByTestId('recovery-dialog');
    await expect(dlg).toBeVisible();
    await expect(dlg).toContainText('1 hardpoint move');
    expect(await point(page, 'UF')).toEqual(before);
    await page.getByTestId('recovery-dialog-recover').click();
    await expect(dlg).toHaveCount(0);
    await expect.poll(() => point(page, 'UF')).toEqual(moved);
    await expect(page.getByTestId('readout-source')).toHaveText('exact');

    // 3. saving keeps the work and the copy has done its job
    await page.keyboard.press('Control+s');
    await expect.poll(() => copies(dir).length).toBe(0);
    expect(fs.readFileSync(path.join(dir, 'car', 'front.yaml'), 'utf8')).toContain('UF');
    proc.kill('SIGKILL');
    proc = await engine(dir);
    await ready(page);
    await expect(page.getByTestId('recovery-cards')).toHaveCount(0);
    await openCar(page, car);
    await expect(page.getByTestId('recovery-dialog')).toHaveCount(0);
    expect((await point(page, 'UF'))[0]).toBeCloseTo(moved[0], 3);

    // 4. choosing to lose the work (open another car, "lose them") removes the copy: it is not offered again
    const again = [moved[0] + 2, moved[1], moved[2]];
    expect(await page.evaluate((v2) => (window as any).__kin.edit('front', 'UF', v2), again)).toBe(true);
    await expect.poll(() => copies(dir).length).toBe(1);
    await page.evaluate(() => (window as any).__store.set({ openDialog: true }));
    await page.getByTestId('example-generic_fs_car').click();            // the confirm is accepted above
    await page.waitForFunction(() => (window as any).__store.get().model?.path?.includes('examples'), null, { timeout: 60_000 });
    await expect.poll(() => copies(dir).length).toBe(0);

    // 5. a copy can be thrown away from the start screen
    await openCar(page, car);
    expect(await page.evaluate((v3) => (window as any).__kin.edit('front', 'UF', v3), again)).toBe(true);
    await expect.poll(() => copies(dir).length).toBe(1);
    proc.kill('SIGKILL');
    proc = await engine(dir);
    await ready(page);
    await expect(page.getByTestId('recovery-row')).toHaveCount(1);
    await page.getByTestId('recovery-discard').click();
    await expect(page.getByTestId('recovery-cards')).toHaveCount(0);
    expect(copies(dir).length).toBe(0);
  } finally {
    proc.kill('SIGKILL');
    fs.rmSync(dir, { recursive: true, force: true });
  }
});
