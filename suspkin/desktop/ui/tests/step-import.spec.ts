// The Import STEP wizard end to end against the real engine (playwright.config.ts): a synthetic, unnamed STEP
// assembly of the generic FS car (suspkin.cad.demo --realistic, CAD frame +Z forward, +Y up, origin offset) is
// read, every hardpoint is proposed, the frame and loaded radius are confirmed, one point is picked again on its
// face in the 3D view, the checks pass, the car is saved and opened, and its kinematics and CAD part bodies are
// compared with the known car (to 1e-6).
import { expect, test } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { freshEngine } from './fresh-engine';
import { api, FRONT_YAML, HABITS_STEP, HABITS_TOE, HABITS_TRUTH, makeHabitsStep, makeNoDamperStep, makeNoTieStep, makeNoToeStep, makeStep, NODAMPER_STEP, NOTIE_STEP, NOTOE_STEP, openWizard, OUT, readAndFrame, STEP, store, TRUTH, wizState } from './step-import-helpers';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
test.beforeAll(() => { makeStep(); makeHabitsStep(); });

test('Import STEP: an unnamed assembly becomes the known car, its parts on their bodies', async ({ page }) => {
  const truth = JSON.parse(fs.readFileSync(TRUTH, 'utf-8'));
  await openWizard(page);
  // the wizard is keyboard reachable and closes with Escape before anything is read
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('step-wizard')).toBeHidden();
  if (await page.getByTestId('start-screen').isVisible()) await page.getByTestId('card-step').click();
  else await page.getByTestId('rb-import-step').click();
  await readAndFrame(page);

  // step 3: every proposal is exact and at the known point (vehicle frame) before anything is confirmed
  let w = await wizState(page);
  for (const [c, cs] of Object.entries<any>(w.st.corners)) {
    for (const r of cs.rows) {
      expect(r.status, `${c} ${r.key}`).toBe('proposed');
      expect(r.exact, `${c} ${r.key}`).toBe(true);
      const want = truth.iso[c][r.key];
      for (let i = 0; i < 3; i++) expect(Math.abs(r.vehicle[i] - want[i]), `${c} ${r.key}`).toBeLessThan(1e-6);
    }
  }
  await page.getByTestId('sw-confirm-high').click();
  await expect(page.getByTestId('sw-progress')).toHaveText('64 of 64 confirmed');

  // pick one point again by clicking its face in the view: undo LBJ, find a screen point on its bearing, snap, use
  await page.getByTestId('sw-row-LBJ').click();
  await expect(page.getByTestId('sw-detail')).toContainText('sphere centre');
  await page.getByTestId('sw-undo').click();
  await expect(page.getByTestId('sw-row-LBJ')).toContainText('Proposed');
  await page.getByTestId('sw-focus').click();
  await page.getByTestId('sw-isolate').click();
  await page.getByTestId('sw-pick').click();
  await page.waitForFunction(() => { const v = (window as any).__stepvp; return !!v.iso && !v.mesh.visible; });
  w = await wizState(page);
  const lbj = w.st.corners.FL.rows.find((r: any) => r.key === 'LBJ');
  const at = await page.evaluate(({ p, faces }) => {
    const vp = (window as any).__stepvp;
    const r = vp.renderer.domElement.getBoundingClientRect();
    const c = vp.toScreen(p);
    let best: any = null;
    const seen: Record<number, number> = {};
    for (let x = 2; x < r.width; x += 4) for (let y = 2; y < r.height; y += 4) {
      const h = vp.pickAt(r.left + x, r.top + y);
      if (h) seen[h.face] = (seen[h.face] ?? 0) + 1;
      if (h && faces.includes(h.face)) { const d = Math.hypot(x - c.x, y - c.y); if (!best || d < best.d) best = { x: r.left + x, y: r.top + y, d }; }
    }
    return best ?? { seen, faces, iso: !!vp.iso };
  }, { p: lbj.point, faces: lbj.faces });
  expect(at.x, `a screen point on the LBJ bearing: ${JSON.stringify(at)}`).toBeDefined();
  await page.mouse.click(at!.x, at!.y);
  // the click snaps to the joint: the ball's centre, said so, offered first (the face's own snaps below it)
  await expect(page.getByTestId('sw-snap-joint').first()).toContainText('Snapped: sphere centre');
  await expect(page.getByTestId('sw-pickbox')).toContainText('Sphere centre');
  await page.getByTestId('sw-snap-joint').first().getByRole('button', { name: 'Use' }).click();
  await expect(page.getByTestId('sw-row-LBJ')).toContainText('Picked');
  w = await wizState(page);
  const back = w.st.corners.FL.rows.find((r: any) => r.key === 'LBJ');
  expect(back.source).toBe('picked');
  expect([back.how, back.confidence, back.note]).toEqual(['joint', 'high', 'snapped: sphere centre']);
  await expect(page.getByTestId('sw-detail-cad')).toContainText('snapped: sphere centre');
  await page.getByTestId('sw-isolate').click();
  for (let i = 0; i < 3; i++) expect(Math.abs(back.vehicle[i] - truth.iso.FL.LBJ[i])).toBeLessThan(1e-9);
  // keyboard: arrow keys move through the rows
  await page.getByTestId('sw-row-LBJ').focus();
  await page.keyboard.press('ArrowDown');
  expect((await wizState(page)).key).not.toBe('LBJ');

  // step 4: the checks pass and every part is proposed on its body
  await page.getByTestId('sw-next').click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await page.getByTestId('sw-advanced').locator('summary').click();
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  w = await wizState(page);
  const wrong = w.parts.filter((p: any) => p.body && p.body !== truth.bodies[p.path]);
  expect(wrong, JSON.stringify(wrong.slice(0, 3))).toEqual([]);
  // save: the path field (browser), then the car opens with its CAD parts
  const proj = path.join(OUT, `imported_${Date.now()}.yaml`);
  await page.getByTestId('sw-save').click();
  await page.getByTestId('path-field').fill(proj);
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('step-wizard')).toBeHidden({ timeout: 180_000 });
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.model && s.cad && s.readoutSource.FL === 'exact'; }, null, { timeout: 180_000 });
  const s = await store(page);
  expect(s.model.name).toBe(path.basename(proj, '.yaml'));
  expect(fs.existsSync(proj.replace(/\.yaml$/, '_front.yaml'))).toBeTruthy();
  expect(fs.existsSync(proj.replace(/\.yaml$/, '.picks.yaml'))).toBeTruthy();
  // every CAD part on its body (the frame tubes too: no hardpoint feature, so the nearest-hardpoint proposal, chassis)
  const bad = s.cad.parts.filter((p: any) => p.body !== truth.bodies[p.path]);
  expect(bad.map((p: any) => [p.path, p.body, truth.bodies[p.path]])).toEqual([]);
  expect(s.cad.parts.length).toBe(Object.keys(truth.bodies).length);
  const reasons = s.cad.parts.filter((p: any) => /spin axis|carries|line|bush|bearing|bolt|bracket|rack/.test(p.proposal?.reason ?? '')).length;
  expect(reasons).toBeGreaterThan(150);

  // kinematics: camber, toe, roll centre and motion ratio over bump (and rack) equal the known car's to 1e-6
  await api(page, '/api/compare/open', { example: 'generic_fs_car' });
  try {
    for (const [kind, axle] of [['bump', 'front'], ['bump', 'rear'], ['rack', 'front']] as const) {
      const q = { kind, axle, at: 0, lo: kind === 'bump' ? -25 : -15, hi: kind === 'bump' ? 25 : 15, step: 2.5 };
      const a = await api(page, '/api/table', q);
      const b = await api(page, '/api/compare/table', q);
      expect(a.x).toEqual(b.x);
      for (const k of ['camber_deg', 'toe_deg', 'krc_y_mm', 'krc_z_mm', 'motion_ratio', 'damper_length_mm']) {
        const A = a.columns[k], B = b.columns[k];
        expect(A.length, k).toBe(B.length);
        for (let i = 0; i < A.length; i++) {
          if (A[i] === null && B[i] === null) continue;
          expect(Math.abs(A[i] - B[i]), `${kind} ${axle} ${k} at ${a.x[i]}`).toBeLessThan(1e-6);
        }
      }
    }
  } finally { await api(page, '/api/compare/close', {}); }
});

test('Import STEP: a bad path is reported, and the wizard works at 1024 x 640 in both themes', async ({ page }) => {
  await page.setViewportSize({ width: 1024, height: 640 });
  await openWizard(page);
  await page.getByTestId('sw-path').fill(path.join(OUT, 'no_such.step'));
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-error')).toContainText('no such file');
  await readAndFrame(page);
  for (const theme of ['light', 'dark'] as const) {
    await page.evaluate((t) => (window as any).__store.set({ theme: t }), theme);
    await expect(page.locator('html')).toHaveAttribute('data-theme', theme);
    await page.getByTestId('sw-row-UBJ').click();
    // nothing overflows the window: the footer buttons and the detail are on screen
    for (const id of ['sw-next', 'sw-back', 'sw-detail', 'sw-confirm-high']) {
      const b = await page.getByTestId(id).boundingBox();
      expect(b, id).not.toBeNull();
      expect(b!.x + b!.width, id).toBeLessThanOrEqual(1024);
      expect(b!.y + b!.height, id).toBeLessThanOrEqual(640);
    }
    const sideOverflow = await page.evaluate(() => { const e = document.querySelector('.sw-side') as HTMLElement; return e.scrollWidth - e.clientWidth; });
    expect(sideOverflow).toBeLessThanOrEqual(1);
    await page.screenshot({ path: path.join(__dirname, '../test-results', `wizard-1024-${theme}.png`) });
  }
  await page.evaluate(() => (window as any).__store.set({ theme: 'light' }));
  await page.getByTestId('sw-close').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
});

test('Import STEP: a file that never finishes reading is cancelled at once, by the button or by Escape', async ({ page }) => {
  const eng = await freshEngine({ SUSPKIN_TEST_STEP_HANG: '1' });
  try {
    await page.addInitScript(() => localStorage.setItem('suspkin.tourOffered', 'true'));
    await page.goto(eng.url);
    await expect(page.getByTestId('card-step')).toBeVisible({ timeout: 60_000 });
    await page.getByTestId('card-step').click();
    await page.getByTestId('sw-path').fill(STEP);
    await page.getByTestId('sw-read').click();
    await expect(page.getByTestId('sw-cancel')).toBeVisible();
    const t0 = Date.now();
    await page.getByTestId('sw-cancel').click();
    await expect(page.getByTestId('sw-cancel')).toBeHidden({ timeout: 8000 });
    expect(Date.now() - t0).toBeLessThan(8000);
    await expect(page.getByTestId('sw-error')).toHaveCount(0);
    await expect(page.getByTestId('sw-read')).toBeEnabled();
    // again, and Escape: cancels the reading and closes the wizard; reopening answers at once
    await page.getByTestId('sw-read').click();
    await expect(page.getByTestId('sw-cancel')).toBeVisible();
    await page.keyboard.press('Escape');
    await expect(page.getByTestId('step-wizard')).toBeHidden({ timeout: 8000 });
    await page.getByTestId('card-step').click();
    await expect(page.getByTestId('sw-path')).toBeVisible({ timeout: 5000 });
    const st = await (await page.request.get(`${eng.base}/api/step/state`, { headers: { 'X-Suspkin-Token': 'fresh' } })).json();
    expect(st.loading).toBe(false);
    expect(st.loaded).toBe(false);
  } finally { eng.stop(); }
});

test('Import STEP: real CAD habits: free uprights turned to the toe set, missing points asked for, suggestions and designs listed', async ({ page }) => {
  const truth = JSON.parse(fs.readFileSync(HABITS_TRUTH, 'utf-8'));
  const row = (w: any, c: string, k: string) => w.st.corners[c].rows.find((r: any) => r.key === k);
  const dist = (a: number[], b: number[]) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  await openWizard(page);
  await page.getByTestId('sw-path').fill(HABITS_STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 corners', { timeout: 180_000 });
  await page.getByTestId('sw-next').click();
  // step 2: the front uprights are free to steer in the CAD; their points follow the toe set here
  await expect(page.getByTestId('sw-free-front')).toContainText('free to steer');
  await expect(page.getByTestId('sw-free-front')).toContainText('steered');
  // by default the steer is removed and the static toe kept: the field shows the toe used
  const w0 = await wizState(page);
  const fs0 = w0.st.free_steer.front;
  expect(fs0.target_toe_deg).toBeCloseTo(fs0.default_toe_deg, 9);
  await expect(page.getByTestId('sw-toe-front')).toHaveValue(fs0.default_toe_deg.toFixed(2));
  await page.getByTestId('sw-free-front').scrollIntoViewIfNeeded();
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-habits-frame.png') });
  await page.getByTestId('sw-toe-front').fill(String(HABITS_TOE));
  await page.getByTestId('sw-toe-front').press('Tab');
  await page.waitForFunction((t) => (window as any).__wiz.get().st.toe?.front === t, HABITS_TOE);
  let w = await wizState(page);
  expect(dist(row(w, 'FL', 'WC').point, truth.points.FL.WC)).toBeLessThan(1e-6);
  await page.getByTestId('sw-toe-keep-front').click();
  await page.waitForFunction(() => (window as any).__wiz.get().st.toe?.front === null);
  w = await wizState(page);
  expect(dist(row(w, 'FL', 'WC').point, truth.points.FL.WC)).toBeGreaterThan(1);
  await page.getByTestId('sw-toe-keep-front').click();
  await page.waitForFunction(() => (window as any).__wiz.get().st.toe?.front === undefined);
  await page.getByTestId('sw-toe-front').fill(String(HABITS_TOE));
  await page.getByTestId('sw-toe-front').press('Tab');
  await page.waitForFunction((t) => (window as any).__wiz.get().st.toe?.front === t, HABITS_TOE);
  await expect(page.getByTestId('sw-steer-front')).toHaveValue('rack');
  await page.getByTestId('sw-lr-front').fill('230');
  await page.getByTestId('sw-lr-rear').fill('230');
  await page.getByTestId('sw-frame-confirm').click();
  await expect(page.getByTestId('sw-frame-ok')).toBeVisible();
  await page.getByTestId('sw-next').click();
  // step 3: the front tie rods are not in the CAD: asked for; the rear-left toe link is suggested from its clevises
  await expect(page.getByTestId('sw-missing')).toContainText('FL Tie rod outer (TRO), Tie rod inner (TRI)');
  await expect(page.getByTestId('sw-missing')).toContainText('FR Tie rod outer (TRO), Tie rod inner (TRI)');
  await expect(page.getByTestId('sw-suggested')).toContainText('RL TRO, TRI');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-habits-points.png') });
  await page.getByTestId('sw-missing-next').click();
  await expect(page.getByTestId('sw-ask')).toContainText('enter its coordinates');
  await page.getByTestId('sw-type').click();
  const tro = truth.points.FL.TRO;
  for (const [i, a] of ['x', 'y', 'z'].entries()) await page.getByTestId(`sw-xyz-${a}`).fill(String(tro[i]));
  await page.getByTestId('sw-xyz-apply').click();
  await expect(page.getByTestId('sw-row-TRO')).toContainText('Typed');
  w = await wizState(page);
  expect(dist(row(w, 'FL', 'TRO').point, tro)).toBeLessThan(1e-9);
  // the suggested rear-left toe link: medium, exact from the clevis; the overlapping pushrod designs are alternatives
  await page.getByTestId('sw-corner-RL').click();
  await page.getByTestId('sw-row-TRO').click();
  await expect(page.getByTestId('sw-row-TRO')).toContainText('Suggested');
  await expect(page.getByTestId('sw-detail')).toContainText('NOT IN THE CAD');
  w = await wizState(page);
  expect(row(w, 'RL', 'TRO').confidence).toBe('medium');
  expect(dist(row(w, 'RL', 'TRO').point, truth.points.RL.TRO)).toBeLessThan(1e-6);
  await page.getByTestId('sw-row-PO').click();
  await expect(page.getByTestId('sw-detail')).toContainText('another design');
  // nothing proposed at high confidence is off the truth
  for (const [c, cs] of Object.entries<any>(w.st.corners)) {
    for (const r of cs.rows) if (r.confidence === 'high' && r.point) expect(dist(r.point, truth.points[c][r.key]), `${c} ${r.key}`).toBeLessThan(0.1);
  }
});

test('Import STEP: Accept and check takes a clean car from the file to a saved project', async ({ page }) => {
  await openWizard(page);
  await page.getByTestId('sw-path').fill(STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 corners, 64 hardpoints', { timeout: 180_000 });
  await expect(page.getByTestId('sw-express')).toBeVisible();
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express-box').screenshot({ path: path.join(__dirname, '../test-results', 'wizard-express-file.png') });
  await page.getByTestId('sw-express').click();
  // straight to the checks: they ran once, everything passed, nothing accepted below high confidence
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  expect((await wizState(page)).step).toBe(4);
  await expect(page.getByTestId('sw-accepted')).toHaveCount(0);
  await page.getByTestId('sw-advanced').locator('summary').click();
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  const proj = path.join(OUT, `express_${Date.now()}.yaml`);
  await page.getByTestId('sw-save').click();
  await page.getByTestId('path-field').fill(proj);
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('step-wizard')).toBeHidden({ timeout: 180_000 });
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 180_000 });
  expect(fs.existsSync(proj.replace(/\.yaml$/, '_front.yaml'))).toBeTruthy();
  expect((await store(page)).model.name).toBe(path.basename(proj, '.yaml'));
});

test('Import STEP: points not in the CAD are filled from a hardpoint file and checked at once', async ({ page }) => {
  makeNoTieStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(NOTIE_STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 not found', { timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  // the front is a guess (no tie rods in the CAD): it stops on step 2 and says why, in one line
  await expect(page.getByTestId('sw-express-frame')).toContainText(/The frame is proposed at (low|medium) confidence/);
  expect((await wizState(page)).st.summary.confirmed).toBe(0);
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-express-frame.png') });
  await page.getByTestId('sw-express-continue').click();
  // stops on step 3 with only the missing rows, the accepted list frame first
  await expect(page.getByTestId('sw-missing')).toContainText('FL Tie rod outer (TRO), Tie rod inner (TRI)');
  await expect(page.getByTestId('sw-accepted-3')).toContainText('with the frame and the toe');
  await page.getByTestId('sw-accepted-all').click();
  await expect(page.getByTestId('sw-accepted-3').locator('li').first()).toContainText('Frame');
  await expect(page.getByTestId('sw-accepted-3')).toContainText('toe');
  await expect(page.getByTestId('sw-only-missing')).toBeChecked();
  await expect(page.getByTestId('sw-rows').locator('tbody tr')).toHaveCount(2);
  await expect(page.getByTestId('sw-ask')).toContainText('fill it from a hardpoint file');
  // the axes of typed coordinates are said in words, from the confirmed frame
  await page.getByTestId('sw-type').click();
  await expect(page.getByTestId('sw-xyz-axes')).toContainText("STEP file's axes, mm: X left, Y up, Z forward");
  // the axes named at each field, the toggle's state and the Apply button say which axes the numbers are in
  for (const [a, word] of [['x', 'left'], ['y', 'up'], ['z', 'forward']]) await expect(page.getByTestId(`sw-xyz-word-${a}`)).toHaveText(word);
  await expect(page.getByTestId('sw-xyz-cad')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.getByTestId('sw-xyz-apply')).toHaveText("Apply in the STEP file's axes");
  await page.getByTestId('sw-xyz-vehicle').click();
  await expect(page.getByTestId('sw-xyz-axes')).toContainText('vehicle frame, mm: x forward, y left, z up');
  for (const [a, word] of [['x', 'forward'], ['y', 'left'], ['z', 'up']]) await expect(page.getByTestId(`sw-xyz-word-${a}`)).toHaveText(word);
  await expect(page.getByTestId('sw-xyz-vehicle')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.getByTestId('sw-xyz-apply')).toHaveText('Apply in the vehicle frame');
  await page.getByTestId('sw-type').click();
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-express-missing.png') });
  await page.getByTestId('sw-fill').click();
  await page.getByTestId('path-field').fill(FRONT_YAML);
  await page.getByTestId('path-ok').click();
  // every point given: straight to the checks, the fill's note shown there
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await expect(page.getByTestId('sw-found-line')).toContainText('4 filled from front.yaml');
  const w = await wizState(page);
  // the count of points found automatically: the engine's own points accepted unchanged (not the filled ones)
  const own = (st: any) => Object.values<any>(st.corners).flatMap((c) => c.rows).filter((r) => r.status === 'confirmed' && r.source === 'detected' && !r.how && r.choice < 0).length;
  expect(w.st.summary.found_auto).toBe(own(w.st));
  expect(w.st.summary.found_auto).toBeLessThanOrEqual(w.st.summary.confirmed - 4);
  await expect(page.getByTestId('sw-found-line')).toContainText(`${w.st.summary.found_auto} points found automatically`);
  const tro = w.st.corners.FL.rows.find((r: any) => r.key === 'TRO');
  expect(tro.source).toBe('typed');
  expect(tro.confidence).toBe('medium');
  expect(tro.note).toBe('from front.yaml');
  // every message has a Go to: the filled points' warning opens FL TRO in step 3
  // step 4 shows only what needs the user; the rest is one line away
  await expect(page.getByTestId('sw-issues')).toHaveCount(0);
  await page.getByTestId('sw-more').click();
  const note = page.getByTestId('sw-issue').filter({ hasText: 'FL Tie rod outer (TRO), Tie rod inner (TRI) filled from front.yaml' });
  await expect(note).toHaveCount(1);
  await expect(page.getByTestId('sw-accepted')).toBeVisible();
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-express-check.png') });
  await note.getByTestId('sw-issue-goto').click();
  const w2 = await wizState(page);
  expect([w2.step, w2.corner, w2.key]).toEqual([3, 'FL', 'TRO']);
  await expect(page.getByTestId('sw-row-TRO')).toContainText('Typed');
  await expect(page.getByTestId('sw-live')).toContainText('solves from -25 to +25 mm bump', { timeout: 60_000 });
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-express-filled.png') });
  await page.getByTestId('sw-close').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
});

test('Import STEP: the corner diagram shows the missing points in red; clicking one selects its row', async ({ page }) => {
  makeNoTieStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(NOTIE_STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 not found', { timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  await page.getByTestId('sw-express-continue').click();
  // points missing: the right pane is the diagram, the missing points red, named in plain words
  await expect(page.getByTestId('sw-diagram')).toBeVisible();
  await expect(page.getByTestId('sw-diagram-missing')).toContainText('2 missing');
  await expect(page.getByTestId('sw-dp-TRI')).toHaveClass(/missing/);
  await expect(page.getByTestId('sw-dp-LBJ')).not.toHaveClass(/missing/);
  await expect(page.getByTestId('sw-dp-TRI')).toContainText('Tie rod inner');
  await page.getByTestId('sw-dp-TRI').click();
  expect((await wizState(page)).key).toBe('TRI');
  await expect(page.getByTestId('sw-row-TRI')).toHaveClass(/sel/);
  await expect(page.getByTestId('sw-dp-TRI')).toHaveClass(/sel/);
  await expect(page.getByTestId('sw-diagram-sel')).toContainText('Tie rod inner (TRI): ball joint at the end of the steering rack');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-diagram.png') });
  // the 3D view on request, and back
  await page.getByTestId('sw-diagram-3d').click();
  await expect(page.getByTestId('sw-diagram')).toBeHidden();
  await page.getByTestId('sw-view-diagram').click();
  await expect(page.getByTestId('sw-diagram')).toBeVisible();
  for (const theme of ['dark', 'light'] as const) {
    await page.evaluate((t) => (window as any).__store.set({ theme: t }), theme);
    await page.screenshot({ path: path.join(__dirname, '../test-results', `wizard-diagram-${theme}.png`) });
  }
  await page.getByTestId('sw-close').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
});

test('Import STEP: a car with no steering designed yet saves in four clicks, the steering assumed and labelled', async ({ page }) => {
  makeNoTieStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(NOTIE_STEP);
  await page.getByTestId('sw-read').click();                                         // click 1 (Browse in the app)
  await expect(page.getByTestId('sw-found')).toContainText('4 not found', { timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();                                      // click 2
  await page.getByTestId('sw-express-skip-steering').click();                        // click 3
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await expect(page.getByTestId('sw-assumed-line')).toContainText('front steering not designed');
  await expect(page.getByTestId('sw-assumed-line')).toContainText('rack about');
  await expect(page.getByTestId('sw-issues')).toHaveCount(0);
  // step 3 no longer asks for the tie rods once they are assumed (its note says what is left, here nothing)
  await page.getByTestId('sw-step-3').click();
  await page.getByTestId('sw-corner-FL').click();
  await expect(page.getByTestId('sw-rows')).toBeVisible();
  expect(await page.getByTestId('sw-corner-notes').count() === 0 || !(await page.getByTestId('sw-corner-notes').innerText()).includes('give TRO')).toBe(true);
  await page.getByTestId('sw-step-4').click();
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-skip-check.png') });
  // nothing is preselected among the CAD parts
  await page.getByTestId('sw-advanced').locator('summary').click();
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  await expect(page.getByTestId('sw-bulk-apply')).toHaveText('Assign selected (0)');
  expect(await page.getByTestId('sw-parts').locator('input[type=checkbox]:checked').count()).toBe(0);
  await page.getByTestId('sw-advanced').locator('summary').click();
  const proj = path.join(OUT, `norack_${Date.now()}.yaml`);
  await page.getByTestId('sw-save').click();                                         // click 4
  await page.getByTestId('path-field').fill(proj);
  await page.getByTestId('path-ok').click();                                         // the save dialog's OK
  await expect(page.getByTestId('step-wizard')).toBeHidden({ timeout: 180_000 });
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 180_000 });
  const s = await store(page);
  expect(s.model.axles.front.assumed.steering).toEqual(['TRI', 'TRO']);
  expect(s.model.axles.rear.assumed ?? null).toBeNull();
  await expect(page.getByTestId('plot-toe-assumed')).toHaveText('(assumed)');
  await expect(page.getByTestId('plot-toe-assumed')).toHaveAttribute('title', /bump steer zero by construction, not measured/);
  await expect(page.getByTestId('prop-assumed-bump_steer_deg_per_m')).toBeVisible();
  const front = fs.readFileSync(proj.replace(/\.yaml$/, '_front.yaml'), 'utf-8');
  expect(front).toContain('assumed: steering not designed');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-skip-saved.png') });
  // the design moves on in the main app: a ball joint edited, the assumed steering no longer zero by construction
  const lbj = s.model.axles.front.points.LBJ.xyz as number[];
  expect(await page.evaluate((x) => (window as any).__kin.edit('front', 'LBJ', x), [lbj[0], lbj[1], lbj[2] + 20])).toBe(true);
  await expect(page.getByTestId('plot-toe-assumed')).toHaveText('(assumed, moved)');
  await expect(page.getByTestId('plot-toe-assumed')).toHaveAttribute('title', /no longer gives zero bump steer/);
  await expect(page.getByTestId('prop-assumed-bump_steer_deg_per_m')).toHaveText('(assumed, moved)');
  expect((await store(page)).model.axles.front.assumed.state).toBe('stale');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-skip-edited.png') });
});

test('Import STEP: parts selected on one file are not selected on the next; the diagram says where each point came from', async ({ page }) => {
  makeNoTieStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 corners, 64 hardpoints', { timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await page.getByTestId('sw-advanced').locator('summary').click();
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  for (let i = 0; i < 3; i++) await page.getByTestId('sw-part').nth(i).locator('input[type=checkbox]').check();
  await expect(page.getByTestId('sw-bulk-apply')).toHaveText('Assign selected (3)');
  // another file: nothing selected
  await page.getByTestId('sw-step-1').click();
  await page.getByTestId('sw-path').fill(NOTIE_STEP);
  await page.getByTestId('sw-read').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
  await expect(page.getByTestId('sw-found')).toContainText('4 not found', { timeout: 180_000 });
  expect((await wizState(page)).partSel).toEqual([]);
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  await page.getByTestId('sw-express-skip-steering').click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await page.getByTestId('sw-advanced').locator('summary').click();
  await expect(page.getByTestId('sw-part').first()).toBeVisible({ timeout: 60_000 });
  await expect(page.getByTestId('sw-bulk-apply')).toHaveText('Assign selected (0)');
  expect(await page.getByTestId('sw-parts').locator('input[type=checkbox]:checked').count()).toBe(0);
  // the count of points found automatically leaves out the four assumed ones (the engine counts them)
  const w = await wizState(page);
  const own = Object.values<any>(w.st.corners).flatMap((c) => c.rows).filter((r) => r.status === 'confirmed' && r.source === 'detected' && !r.how && r.choice < 0).length;
  expect(w.st.summary.found_auto).toBe(own);
  expect(w.st.summary.found_auto).toBeLessThanOrEqual(w.st.summary.confirmed - 4);
  await expect(page.getByTestId('sw-found-line')).toContainText(`${w.st.summary.found_auto} points found automatically`);
  // the diagram: a group of buttons; assumed and found told apart, in words and in the drawing
  await page.getByTestId('sw-step-3').click();
  await page.getByTestId('sw-corner-FL').click();
  await page.getByTestId('sw-view-diagram').click();
  await expect(page.getByTestId('sw-diagram').locator('svg')).toHaveAttribute('role', 'group');
  await expect(page.getByTestId('sw-dp-TRO')).toHaveAttribute('data-state', 'assumed');
  await expect(page.getByTestId('sw-dp-TRO')).toHaveClass(/assumed/);
  await expect(page.getByTestId('sw-dp-LBJ')).toHaveAttribute('data-state', 'found');
  await expect(page.getByTestId('sw-diagram').locator('.member.tierod text')).toHaveText('Tie rod');
  await page.getByTestId('sw-dp-TRO').click();
  await expect(page.getByTestId('sw-diagram-state')).toContainText('Assumed: the steering is not designed yet.');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-diagram-assumed.png') });
  await page.getByTestId('sw-corner-RL').click();
  // the rear has no steering: its link is a toe link, fixed, and the rows say so too
  await expect(page.getByTestId('sw-diagram').locator('.member.tierod text')).toHaveText('Toe link (fixed, no steering)');
  await expect(page.getByTestId('sw-row-TRO')).toContainText('Toe link outer (fixed, no steering)');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-diagram-states.png') });
  await page.getByTestId('sw-close').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
});

test('Import STEP: a damper not designed yet is skipped, put back, and its skip is kept in the saved car', async ({ page }) => {
  makeNoDamperStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(NODAMPER_STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-express')).toBeVisible({ timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  if (await page.getByTestId('sw-express-continue').isVisible({ timeout: 60_000 }).catch(() => false)) await page.getByTestId('sw-express-continue').click();
  await expect(page.getByTestId('sw-missing')).toBeVisible({ timeout: 120_000 });
  await page.getByTestId('sw-corner-RL').click();
  await page.getByTestId('sw-row-DC').click();
  await page.getByTestId('sw-skip').click();
  await expect(page.getByTestId('sw-damper-skipped-rear')).toContainText('The rear damper is left out (not designed yet)');
  await expect(page.getByTestId('sw-row-DC')).toHaveCount(0);
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-damper-skipped.png') });
  await page.getByTestId('sw-damper-putback-rear').click();
  await expect(page.getByTestId('sw-row-DC')).toBeVisible();
  await expect(page.getByTestId('sw-damper-skipped-rear')).toHaveCount(0);
  await page.getByTestId('sw-row-DC').click();
  await page.getByTestId('sw-skip').click();
  await expect(page.getByTestId('sw-damper-skipped-rear')).toBeVisible();
  await page.getByTestId('sw-step-4').click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await expect(page.getByTestId('sw-assumed-line')).toContainText('rear damper is left out');
  await expect(page.getByTestId('sw-damper-putback-rear')).toBeVisible();
  const proj = path.join(OUT, `nodamper_${Date.now()}.yaml`);
  await page.getByTestId('sw-save').click();
  await page.getByTestId('path-field').fill(proj);
  await page.getByTestId('path-ok').click();
  await expect(page.getByTestId('step-wizard')).toBeHidden({ timeout: 180_000 });
  await page.waitForFunction(() => !!(window as any).__store.get().model, null, { timeout: 180_000 });
  expect((await store(page)).model.axles.rear.skipped).toBeTruthy();
  const rear = fs.readFileSync(proj.replace(/\.yaml$/, '_rear.yaml'), 'utf-8');
  expect(rear).toContain('skipped');
  const rep = await api(page, '/api/check', { preset: 'fs' });
  expect(rep.findings.some((f: any) => f.id === 'topology.skipped' && f.severity === 'info')).toBeTruthy();
});

test('Import STEP: the rear has no steering: its toe links are said to be fixed, skipped as toe links, never as steering', async ({ page }) => {
  makeNoToeStep();
  await openWizard(page);
  await page.getByTestId('sw-path').fill(NOTOE_STEP);
  await page.getByTestId('sw-read').click();
  await expect(page.getByTestId('sw-found')).toContainText('4 not found', { timeout: 180_000 });
  await page.getByTestId('sw-express-lr-front').fill('230');
  await page.getByTestId('sw-express-lr-rear').fill('230');
  await page.getByTestId('sw-express').click();
  const cont = page.getByTestId('sw-express-continue');
  if (await cont.isVisible({ timeout: 5000 }).catch(() => false)) {
    await expect(page.getByTestId('sw-express-skip-steering')).toContainText('rear toe links (fixed, no steering): not designed yet');
    await expect(page.getByTestId('sw-express-links-rear')).toContainText('toe links (fixed, no steering) are not in the CAD');
    await cont.click();
  }
  await expect(page.getByTestId('sw-missing')).toContainText('RL Toe link outer (fixed, no steering) (TRO)', { timeout: 120_000 });
  const skip = page.getByTestId('sw-skip-steering-rear');
  await expect(skip).toHaveText('Skip the rear toe links (fixed, no steering): not designed yet');
  await page.getByTestId('sw-corner-RL').click();
  await expect(page.getByTestId('sw-row-TRO')).toContainText('Toe link outer (fixed, no steering)');
  await page.getByTestId('sw-row-TRO').click();
  await expect(page.getByTestId('sw-skip')).toHaveText('Skip the toe links (fixed, no steering): not designed yet');
  await page.getByTestId('sw-view-diagram').click();
  await expect(page.getByTestId('sw-diagram').locator('.member.tierod text')).toHaveText('Toe link (fixed, no steering)');
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-rear-toe-links.png') });
  // nowhere in the wizard is the rear called steering
  expect(await page.getByTestId('step-wizard').innerText()).not.toMatch(/rear steer/i);
  await skip.click();
  await expect(page.getByTestId('sw-validation')).toContainText('Every check passed', { timeout: 120_000 });
  await expect(page.getByTestId('sw-assumed-line')).toContainText('rear toe links (fixed, no steering) not designed');
  expect(await page.getByTestId('step-wizard').innerText()).not.toMatch(/rear steer/i);
  await page.screenshot({ path: path.join(__dirname, '../test-results', 'wizard-rear-toe-links-skipped.png') });
  await page.getByTestId('sw-close').click();
  await page.getByRole('button', { name: /OK|Yes/ }).click({ timeout: 2000 }).catch(() => null);
});
