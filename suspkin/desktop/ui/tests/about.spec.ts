// About suspkin, the check for a newer version, Report a problem and the key list. An engine of its own with a
// release list served by the test (the shared engine asks no network).
import { expect, test, type Page } from '@playwright/test';
import { spawn, type ChildProcess } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { execFileSync } from 'node:child_process';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SUSPKIN = path.resolve(__dirname, '../../..');
const PORT = '8782';
const APP = JSON.parse(fs.readFileSync(path.join(SUSPKIN, 'desktop/src-tauri/tauri.conf.json'), 'utf8')).version as string;

function engine(dir: string, releases: string): Promise<ChildProcess> {
  const p = spawn('python', ['-m', 'suspkin', 'serve', '--port', PORT, '--token', 'abt', '--ui', path.join(SUSPKIN, 'desktop/ui/dist')],
    { cwd: SUSPKIN, stdio: ['ignore', 'pipe', 'inherit'], env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src'), SUSPKIN_AUTOSAVE: '0', SUSPKIN_UPDATE_CHECK: '1',
      SUSPKIN_RELEASES_URL: releases, SUSPKIN_UPDATE_CACHE: path.join(dir, 'update.json'), SUSPKIN_LOGS: path.join(dir, 'logs'),
      SUSPKIN_RECOVERY: path.join(dir, 'recovery'), SUSPKIN_RECENT: path.join(dir, 'recent.json'), SUSPKIN_SIM_STORE: path.join(dir, 'runs') } });
  return new Promise((res) => p.stdout!.on('data', (d) => { if (String(d).includes('listening')) res(p); }));
}

async function start(page: Page) {
  await page.addInitScript(() => { try { localStorage.setItem('suspkin.tourOffered', 'true'); } catch { /* */ } });
  await page.goto(`http://127.0.0.1:${PORT}/#token=abt`);
  await page.waitForFunction(() => { const s = (window as any).__store?.get(); return s && !s.booting; }, null, { timeout: 120_000 });
}

test('About shows the versions and a newer release; a report is written without tyre or CAD files; the keys are listed', async ({ page }) => {
  test.setTimeout(240_000);
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'suspkin-abt-'));
  // a release list of the test's own: one version above the app's, one below
  const [maj, min] = APP.split('.').map(Number);
  let list = [{ tag_name: `suspkin-desktop-v${maj}.${min + 1}.0`, html_url: `https://github.com/x/y/releases/tag/suspkin-desktop-v${maj}.${min + 1}.0`, published_at: '2027-03-01T00:00:00Z' },
    { tag_name: 'suspkin-desktop-v0.1.0', html_url: 'https://github.com/x/y/old' }];
  let hits = 0;
  const srv = http.createServer((_q, r) => { hits++; r.setHeader('Content-Type', 'application/json'); r.end(JSON.stringify(list)); });
  await new Promise<void>((res) => srv.listen(0, '127.0.0.1', () => res()));
  const releases = `http://127.0.0.1:${(srv.address() as any).port}/releases`;
  const proc = await engine(dir, releases);
  try {
    await start(page);
    // the start asked once by itself, and the title bar says a newer version is out
    const note = page.getByTestId('update-note');
    await expect(note).toBeVisible();
    await expect(note).toContainText(`Version ${maj}.${min + 1}.0`);
    expect(hits).toBe(1);
    await note.click();
    const about = page.getByTestId('about-dialog');
    await expect(about).toBeVisible();
    await expect(page.getByTestId('about-app-version')).toHaveText(APP);
    const engineVersion = execFileSync('python', ['-c', 'import suspkin; print(suspkin.__version__)'], { env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src') } }).toString().trim();
    await expect(page.getByTestId('about-engine-version')).toHaveText(engineVersion);
    await expect(page.getByTestId('about-update')).toContainText(`${maj}.${min + 1}.0 is released`);
    await expect(page.getByTestId('about-update')).toContainText(`You have ${APP}`);
    await expect(about).toContainText(path.join(dir, 'logs'));
    // asked again by hand after the list changed: nothing newer now
    list = [{ tag_name: `suspkin-desktop-v${APP}`, html_url: 'https://github.com/x/y/same' }];
    await page.getByTestId('about-check').click();
    await expect(page.getByTestId('about-update')).toContainText('You have the newest version');
    expect(hits).toBe(2);
    await expect(page.getByTestId('update-note')).toHaveCount(0);
    // switched off: the choice is kept
    await page.getByTestId('about-auto-update').uncheck();
    expect(await page.evaluate(() => localStorage.getItem('suspkin.updateCheck'))).toBe('"off"');

    // the keys
    await page.getByTestId('about-keys').click();
    const keys = page.getByTestId('keys-dialog');
    await expect(keys).toBeVisible();
    await expect(keys).toContainText('Find a number, a panel or a command');
    await expect(keys).toContainText('Show or hide the wheel forces');
    await page.keyboard.press('Escape');
    await expect(keys).toHaveCount(0);

    // a problem report from the File menu, with a car open and a tyre file beside it that must never be taken
    const car = path.join(dir, 'car');
    fs.mkdirSync(car);
    for (const f of ['front.yaml', 'rear.yaml', 'project.yaml']) fs.copyFileSync(path.join(SUSPKIN, 'data/examples/generic_fs_car', f), path.join(car, f));
    fs.writeFileSync(path.join(car, 'secret.tir'), '[MODEL]\nFITTYP = 61\nPDY1 = 9.99\n');
    await page.evaluate((p) => (window as any).__kin.open({ path: p }), path.join(car, 'project.yaml'));
    await expect(page.getByTestId('readout-source')).toHaveText('exact');
    await page.getByTestId('file-menu').click();
    await page.getByTestId('fm-problem').click();
    const dlg = page.getByTestId('problem-dialog');
    await expect(dlg).toBeVisible();
    await expect(dlg).toContainText('Nothing is sent');
    await page.getByTestId('problem-note').fill('The lap time tab showed an error after I changed the mass.');
    await page.getByTestId('problem-car').check();
    await page.getByTestId('problem-write').click();
    const out = path.join(dir, 'report.zip');
    await page.getByTestId('path-field').fill(out);
    await page.getByTestId('path-ok').click();
    await expect(page.getByTestId('problem-done')).toContainText('The report is written');
    const names = execFileSync('python', ['-c', 'import sys,zipfile; print("\\n".join(sorted(zipfile.ZipFile(sys.argv[1]).namelist())))', out]).toString().trim().split(/\r?\n/);
    expect(names).toEqual(['README.txt', 'car.json', 'car/front.yaml', 'car/project.yaml', 'car/rear.yaml', 'logs/engine.log', 'system.json', 'what_happened.txt']);
    const all = execFileSync('python', ['-c', 'import sys,zipfile; z=zipfile.ZipFile(sys.argv[1]); sys.stdout.buffer.write(b"".join(z.read(n) for n in z.namelist()))', out]).toString();
    expect(all).toContain('The lap time tab showed an error');
    expect(all).toContain(`"app": "${APP}"`);
    expect(all).not.toContain('PDY1');
    // the engine's log holds what the page itself caught
    await page.evaluate(() => { setTimeout(() => { throw new Error('a page error for the log test'); }, 0); });
    await expect.poll(() => fs.readFileSync(path.join(dir, 'logs', 'engine.log'), 'utf8')).toContain('page: Uncaught Error: a page error for the log test');
  } finally {
    proc.kill('SIGKILL');
    srv.close();
    fs.rmSync(dir, { recursive: true, force: true });
  }
});
