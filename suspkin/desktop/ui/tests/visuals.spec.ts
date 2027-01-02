// End-to-end tests of the visual upgrades against the real engine server (see playwright.config.ts): wheels and
// rims, 2D views, CAD parts, clearance, force colouring, measuring, section, video and PNG export, and the
// readout box beside the view toolbar. Each test opens its car through the API first, so the app reopens it.
import { expect, test, type Page } from '@playwright/test';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SHOTS = path.join(__dirname, '../test-results/shots');
fs.mkdirSync(SHOTS, { recursive: true });
const PERF = path.join(__dirname, '../test-results/perf-visuals.json');
const TOKEN = 'e2e';

async function api(page: Page, p: string, body?: unknown) {
  const r = body === undefined
    ? await page.request.get(p, { headers: { 'X-Suspkin-Token': TOKEN } })
    : await page.request.post(p, { headers: { 'X-Suspkin-Token': TOKEN }, data: body });
  expect(r.ok(), await r.text()).toBeTruthy();
  return r.json();
}

async function open(page: Page, example: string) {
  await api(page, '/api/open', { example });
  await page.goto('about:blank');
  await page.goto('/#token=' + TOKEN);
  await page.waitForFunction((ex) => { const s = (window as any).__store.get();
    return s.model && s.readoutSource.FL === 'exact' && s.readoutSource[s.active] === 'exact' && s.message.startsWith('Opened') || s.message.startsWith('Loaded'); }, example, { timeout: 120_000 });
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
}

const store = (page: Page) => page.evaluate(() => (window as any).__store.get());
const text = async (page: Page, id: string) => (await page.getByTestId(id).textContent())!.trim();

async function theme(page: Page, t: 'light' | 'dark') {
  await page.evaluate((x) => { (window as any).__store.set({ theme: x }); }, t);
  await expect(page.locator('html')).toHaveAttribute('data-theme', t);
  await page.waitForTimeout(250);
}

/** Screenshot in both themes (the visual check; test-results/shots is ignored). */
async function both(page: Page, name: string) {
  await theme(page, 'light');
  await page.screenshot({ path: path.join(SHOTS, `${name}-light.png`) });
  await theme(page, 'dark');
  await page.screenshot({ path: path.join(SHOTS, `${name}-dark.png`) });
  await theme(page, 'light');
}

/** A screen point (page px) where the viewport's pick returns ``want`` (searched around a world point). */
async function screenWhere(page: Page, corner: string, key: string, want: (h: any) => boolean, src = 'point') {
  const p = await page.evaluate(({ corner, key, src, fn }) => {
    const vp = (window as any).__vp;
    const ok = new Function('h', `return (${fn})(h)`) as (h: any) => boolean;
    const r = vp.renderer.domElement.getBoundingClientRect();
    const ends = src === 'mid' ? key.split('-') : [key, key];
    const A = vp.pointWorld(corner, ends[0]), B = vp.pointWorld(corner, ends[1]);
    for (const t of src === 'mid' ? [0.5, 0.4, 0.6, 0.3, 0.7, 0.25, 0.75] : [0]) {
      const c = vp.toScreen(A.clone().lerp(B, t));
      for (let rad = 0; rad < 40; rad += 2) for (let a = 0; a < 360; a += rad ? 30 : 360) {
        const x = c.x + rad * Math.cos(a * Math.PI / 180), y = c.y + rad * Math.sin(a * Math.PI / 180);
        const h = vp.pick({ clientX: r.left + x, clientY: r.top + y }, vp.pickCad, true);
        if (h && ok(h)) return { x: r.left + x, y: r.top + y };
      }
    }
    return null;
  }, { corner, key, src, fn: want.toString() });
  expect(p, `no screen point for ${corner} ${key}`).not.toBeNull();
  return p!;
}

test('wheels: parametric tyre and rim, camber and toe exactly on the engine spin axis', async ({ page }) => {
  await open(page, 'generic_fs_car');
  const m = (await store(page)).model;
  const w = m.axles.front.wheel;
  expect(w.tyre.section_width_mm).toBe(200);
  expect(w.rim.spokes).toBe(5);
  const geo = await page.evaluate(() => {
    const t = (window as any).__vp.corners.FL.tyre;
    const tyre = t.getObjectByName('tyre-mesh'); tyre.geometry.computeBoundingBox();
    const bb = tyre.geometry.boundingBox;
    return { r: bb.max.x, w: bb.max.y - bb.min.y, spokes: t.getObjectByName('rim').userData.spokes,
      shared: (window as any).__vp.corners.FL.tyre.getObjectByName('tyre-mesh').geometry === (window as any).__vp.corners.FR.tyre.getObjectByName('tyre-mesh').geometry };
  });
  expect(geo.r).toBeGreaterThan(w.tyre.outer_radius_mm - 1);
  expect(geo.r).toBeLessThan(w.tyre.outer_radius_mm + 2);
  expect(geo.w).toBeCloseTo(w.tyre.section_width_mm, 0);
  expect(geo.spokes).toBe(5);
  expect(geo.shared).toBe(true);                               // one geometry for the wheels of one spec
  // camber and toe of the drawn wheel against the engine at several poses, both sides
  for (const [c, bump, rack] of [['FL', 0, 0], ['FL', 22, 0], ['FR', -18, 10], ['RL', 15, 0]] as [string, number, number][]) {
    await page.evaluate(async ({ c, bump, rack }) => {
      const s = (window as any).__store, k = (window as any).__kin;
      s.set({ rack, bump: { ...s.get().bump, [c]: bump } });
      await k.exact(c);
    }, { c, bump, rack });
    const got = await page.evaluate(({ c }) => {
      const vp = (window as any).__vp;
      const t = vp.corners[c].tyre;
      const a = t.up.clone().set(0, 1, 0).applyQuaternion(t.getWorldQuaternion(t.quaternion.clone()));
      if (c === 'FR' || c === 'RR') a.y = -a.y;
      const deg = 180 / Math.PI;
      return { camber: Math.atan2(-a.z, Math.hypot(a.x, a.y)) * deg, toe: Math.atan2(a.x, a.y) * deg, ro: (window as any).__store.get().readouts[c] };
    }, { c });
    const ex = await api(page, '/api/solve', { corner: c, bump, rack });
    expect(Math.abs(got.camber - ex.readouts.camber_deg)).toBeLessThan(2e-4);
    expect(Math.abs(got.toe - ex.readouts.toe_deg)).toBeLessThan(2e-4);
    expect(got.ro.camber_deg).toBeCloseTo(ex.readouts.camber_deg, 9);
  }
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'iso', false));
  await both(page, 'wheels');
  // a car without a wheel spec: the default is labelled
  await open(page, 'ulm019');
  await expect(page.locator('.legend .note')).toContainText('default visual size');
});

test('2D views: front and side values match the Properties panel and follow the wheel drag', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.getByTestId('toggle-2d').click();
  await expect(page.getByTestId('view-front')).toBeVisible();
  await expect(page.getByTestId('view-side')).toBeVisible();
  const keys = ['fvic_y', 'fvic_z', 'svic_x', 'svic_z', 'anti_braking', 'anti_driving'];
  const check = async () => {
    for (const k of keys) expect(await text(page, `v2d-${k}`), k).toBe(await text(page, `prop-${k}`));
    const s = await store(page);
    // the roll centre is drawn only when both corners of the axle are at the same pose (as in 3D)
    if (s.bump.FL === s.bump.FR) expect(await text(page, 'v2d-krc_z')).toBe(await text(page, 'prop-krc_z_mm'));
  };
  await check();
  // the engine's numbers (left template, offsets 0 for this car)
  const ex = await api(page, '/api/solve', { corner: 'FL', bump: 0, rack: 0 });
  expect(parseFloat(await text(page, 'v2d-fvic_y'))).toBeCloseTo(ex.readouts.fvic_y_mm, 2);
  expect(parseFloat(await text(page, 'v2d-svic_x'))).toBeCloseTo(ex.readouts.svic_x_mm, 2);
  expect(parseFloat(await text(page, 'v2d-anti_braking'))).toBeCloseTo(ex.readouts.anti_braking_full_share_pct, 2);
  await expect(page.getByTestId('v2d-rc')).toBeVisible();
  await page.waitForFunction(() => !!(window as any).__store.get().tablesReady['bump:front:0'], null, { timeout: 120_000 });
  // live during a wheel drag
  const before = await text(page, 'v2d-fvic_y');
  const p = await screenWhere(page, 'FL', 'WC', (h) => h.kind === 'wheel' && h.corner === 'FL');
  await page.mouse.move(p.x, p.y);
  await page.mouse.down();
  for (let i = 1; i <= 15; i++) await page.mouse.move(p.x, p.y - i * 6);
  await expect(page.getByTestId('readout-source')).toHaveText('interpolated');
  const during = await text(page, 'v2d-fvic_y');
  expect(during).not.toBe(before);
  await check();
  await page.mouse.up();
  await expect(page.getByTestId('readout-source')).toHaveText('exact');
  await check();
  const b = (await store(page)).bump.FL;
  const ex2 = await api(page, '/api/solve', { corner: 'FL', bump: b, rack: 0 });
  expect(parseFloat(await text(page, 'v2d-fvic_z'))).toBeCloseTo(ex2.readouts.fvic_z_mm, 2);
  await both(page, 'views-2d');
  // the rear axle: anti-rise and anti-squat
  await page.evaluate(() => (window as any).__store.set({ active: 'RL', selection: { type: 'corner', corner: 'RL' } }));
  await expect(page.getByTestId('view-side')).toContainText('Anti-squat');
  await check();
  // one wheel moved: no roll centre, and the note says why
  await page.evaluate(() => (window as any).__store.set({ active: 'FL', selection: { type: 'corner', corner: 'FL' } }));
  await expect(page.getByTestId('v2d-rc-note')).toContainText('different bumps');
  // in roll: the rolled car's instant centres and roll centre from the engine's vehicle pose
  await page.evaluate(async () => { (window as any).__store.set({ motion: 'roll' }); (window as any).__kin.setRoll(1.5, false); });
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return s.roll === 1.5 && s.readoutSource.FL === 'exact' && s.readouts.FL.ic_frame_vehicle === 1; }, null, { timeout: 60_000 });
  const vr = await api(page, '/api/vehicle', { roll: 1.5, rack: 0 });
  for (const c of ['FL', 'FR']) {
    await page.evaluate((c) => (window as any).__store.set({ active: c, selection: { type: 'corner', corner: c } }), c);
    await check();
    expect(parseFloat(await text(page, 'v2d-fvic_y'))).toBeCloseTo(vr.corners[c].readouts.fvic_y_mm, 2);
    expect(parseFloat(await text(page, 'v2d-svic_x'))).toBeCloseTo(vr.corners[c].readouts.svic_x_mm, 2);
  }
  expect(await text(page, 'v2d-krc_z')).toBe(vr.axles.front.krc_z_mm.toFixed(2));
  await expect(page.getByTestId('v2d-rc')).toBeVisible();
  await expect(page.getByTestId('v2d-rc-note')).toContainText('rolled car');
  await page.evaluate(() => (window as any).__kin.setRoll(0, false));
  // parallel side-view arms: the side-view instant centre is at infinity, drawn as parallel force lines
  await open(page, 'ulm019');
  await page.evaluate(() => (window as any).__store.set({ views2d: true }));
  await expect(page.getByTestId('v2d-svic_x')).toHaveText('at infinity');
  await expect(page.getByTestId('v2d-svic-inf')).toBeVisible();
  await check();
});

test('CAD parts: proposals, per-part visibility and transparency, parts follow their body', async ({ page }) => {
  await open(page, 'generic_fs_car_cad');
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 120_000 });
  const cad = (await store(page)).cad;
  expect(cad.parts.length).toBe(33);
  const id = (name: string) => cad.parts.findIndex((p: any) => p.display === name);
  expect(cad.parts[id('upright_fl')].body).toBe('FL:upright');
  expect(cad.parts[id('rocker_rr')].body).toBe('RR:rocker');
  expect(cad.parts[id('chassis_frame')].body).toBe('chassis');
  await expect(page.getByTestId('tree-cad')).toContainText('33 parts');
  // a moving part follows its body's engine transform; a chassis part stays
  const up = id('upright_fl'), ch = id('chassis_frame');
  const boxOf = (k: number) => page.evaluate((k) => {
    const vp = (window as any).__vp, THREE = (window as any).__THREE;
    const p = vp.cad.parts[k];
    return [0, 1].map((i) => vp.cad.worldOf(k, new THREE.Vector3(...p.bbox[i])).toArray());
  }, k);
  const u0 = await boxOf(up), c0 = await boxOf(ch);
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ bump: { ...s.get().bump, FL: 20 } }); await (window as any).__kin.exact('FL'); });
  const u1 = await boxOf(up), c1 = await boxOf(ch);
  expect(u1[0][2] - u0[0][2]).toBeGreaterThan(15);
  expect(u1[0][2] - u0[0][2]).toBeLessThan(25);
  expect(c1).toEqual(c0);
  const ex = await api(page, '/api/solve', { corner: 'FL', bump: 20, rack: 0 });
  const mat = await page.evaluate((k) => (window as any).__vp.cad.batch.getMatrixAt((window as any).__vp.cad['inst'][k], new (window as any).__THREE.Matrix4()).elements, up);
  // three.js stores column-major; the engine sends row-major
  const T = ex.transforms.upright;
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) expect(mat[c * 4 + r]).toBeCloseTo(T[r * 4 + c], 5);
  // tree: visibility and transparency of one part
  await page.getByTestId('tree-cad').locator('span').first().click();
  await page.getByTestId('tree-body-FL:upright').locator('span').first().click();
  await page.getByTestId(`part-eye-${up}`).click();
  expect(await page.evaluate((k) => (window as any).__vp.cad.batch.getVisibleAt((window as any).__vp.cad['inst'][k]), up)).toBe(false);
  await page.getByTestId(`part-eye-${up}`).click();
  await page.getByTestId(`tree-part-${up}`).click();
  await expect(page.getByTestId('part-props')).toContainText('upright_fl');
  await page.getByTestId(`part-opacity-${up}`).selectOption('0.5');
  const loose = await page.evaluate((k) => { const m = (window as any).__vp.cad['loose'].get(k); return m && { vis: m.visible, op: m.material.opacity }; }, up);
  expect(loose).toEqual({ vis: true, op: 0.5 });
  // change one body and confirm
  const dmp = id('damper_fl');
  await page.getByTestId('tree-body-FL:damper').locator('span').first().click();
  await page.getByTestId(`tree-part-${dmp}`).click();
  await page.getByTestId(`part-body-${dmp}`).selectOption('FL:rocker');
  await expect.poll(async () => (await store(page)).cad.parts[dmp].body).toBe('FL:rocker');
  await page.getByTestId('cad-confirm').click();
  await expect.poll(async () => (await store(page)).cad.confirmed).toBe(true);
  await page.evaluate(() => (window as any).__vp.view('iso', false));
  await page.waitForTimeout(300);
  await both(page, 'cad-parts');
  // frame time with the parts loaded during a wheel drag
  await page.waitForFunction(() => !!(window as any).__store.get().tablesReady['bump:front:0'], null, { timeout: 120_000 });
  const p = await screenWhere(page, 'FL', 'WC', (h) => h.kind === 'wheel' && h.corner === 'FL');
  await page.mouse.move(p.x, p.y);
  await page.mouse.down();
  for (let i = 1; i <= 40; i++) await page.mouse.move(p.x, p.y - i * 2);
  const perf = await page.evaluate(() => { const vp = (window as any).__vp; return { frameTimesMs: vp.perf.frameTimes.slice(1), renderMs: vp.perf.lastRenderMs,
    cad: vp.cad.stats, fetch: (window as any).__visuals.perf }; });
  await page.mouse.up();
  const ft = [...perf.frameTimesMs].sort((a: number, b: number) => a - b);
  fs.mkdirSync(path.dirname(PERF), { recursive: true });
  fs.writeFileSync(PERF, JSON.stringify({ cadSynthetic: { ...perf, median: ft[Math.floor(ft.length / 2)], p95: ft[Math.floor(ft.length * 0.95)] } }, null, 1));
});

test('clearance: nominated pairs now and over the sweep, red and amber against the threshold', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.getByTestId('bottom-clearance').click();
  await expect(page.getByTestId('clr-row').first()).toBeVisible();
  const rows = (await store(page)).clearance.rows;
  const ex = await api(page, '/api/clearance', { corner: 'FL', bump: 0, rack: 0, pairs: rows.map((r: any) => [r.a, r.b]) });
  for (const r of ex.pairs) {
    await expect(page.locator(`[data-testid=clr-row][data-pair="${r.pair}"] [data-testid=clr-now]`)).toHaveText(r.now.mm.toFixed(1));
  }
  // threshold between the smallest values: red below it, amber within twice it
  const vals = ex.pairs.map((r: any) => r.now.mm).sort((a: number, b: number) => a - b);
  const thr = (vals[0] + vals[1]) / 2;
  await page.getByTestId('clr-threshold').fill(thr.toFixed(2));
  await page.getByTestId('clr-threshold').press('Enter');
  await page.getByTestId('clr-threshold').blur();
  const lv = await page.locator('[data-testid=clr-row]').evaluateAll((els) => els.map((e) => (e as HTMLElement).dataset.level));
  expect(lv.filter((x) => x === 'bad').length).toBe(1);
  expect(lv).toContain('near');
  await expect(page.locator('.olabel.clabel.bad')).toHaveCount(1);
  const red = await page.evaluate(() => (window as any).__visuals['clrLines'].children[0].material.color.getHexString());
  expect(['c62828', 'ff6b6b']).toContain(red);
  // over the sweep: the minimum is never above the current value
  await page.getByTestId('clr-sweep').click();
  await expect(page.locator('[data-testid=clr-min]').first()).not.toHaveText('-', { timeout: 60_000 });
  const sw = (await store(page)).clearance.rows;
  for (const r of sw) expect(r.sweep.min_mm).toBeLessThanOrEqual(r.now.mm + 1e-9);
  // linked to the checker's clearance findings
  await page.evaluate(() => {
    const s = (window as any).__store;
    s.set({ report: { subject: 'x', worst: 'warning', counts: { critical: 0, warning: 1, info: 0 }, evaluated: [], skipped: {}, meta: {}, preset: 'fs',
      preset_label: 'Formula Student', areas_passed: [], passed: 0,
      findings: [{ id: 'clearance.clash', severity: 'warning', title: 'tie_rod~rim: below required clearance', measured: 1, unit: 'mm', threshold: '',
        where: { corner: 'FL', pose: 'bump 10 mm' }, why: '', remedies: [], reference: '', data: { pair: 'tie_rod~rim' }, pose: { bump: 10, rack: 0, roll: 0 },
        area: 'Clearance', measured_text: '' }] } });
  });
  await page.locator('[data-testid=clr-row][data-pair="tie_rod~rim"] [data-testid=clr-finding]').click();
  await expect(page.getByTestId('info-bump')).toHaveText('10.00');
  expect((await store(page)).bottom).toBe('clearance');
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'front', false));
  await both(page, 'clearance');
});

test('forces: links coloured by axial force under a load case, legend in N and hover readout', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.getByTestId('bottom-forces').click();
  await page.getByTestId('case-brake_corner').click();
  await page.getByTestId('colour-force').click();
  await expect(page.getByTestId('force-legend')).toBeVisible();
  const st = await store(page);
  expect(st.forceCase.ax_g).toBe(-1);
  expect(st.forceCase.ay_g).toBe(1.2);
  const ex = await api(page, '/api/forces', { case: st.forceCase, poses: {} });
  const lf = ex.corners.FL.members.find((m: any) => m.name === 'lower_wishbone_front_leg');
  await expect(page.locator('[data-member=lower_wishbone_front_leg] .val')).toHaveText((lf.axial_N > 0 ? '+' : '') + lf.axial_N.toFixed(0));
  // the drawn colour is the ramp's colour of the engine's force
  const col = await page.evaluate(() => {
    const vp = (window as any).__vp, v = (window as any).__visuals;
    const l = vp.corners.FL.links.find((x: any) => x.a === 'LF' && x.b === 'LBJ');
    return { got: l.mesh.material.color.getHexString(), scale: v.forceScale() };
  });
  const want = await page.evaluate(({ n, s }) => (window as any).__forceColor(n, s).getHexString(), { n: lf.axial_N, s: col.scale });
  expect(col.got).toBe(want);
  await expect(page.getByTestId('legend-max')).toHaveText(`+${col.scale}`);
  // g values are editable: a stronger lateral case changes the forces
  await page.getByTestId('g-ay').fill('1.6');
  await page.getByTestId('g-ay').press('Enter');
  await page.getByTestId('g-ay').blur();
  await expect.poll(async () => (await store(page)).forces?.case?.ay_g).toBe(1.6);
  // hover readout
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'iso', false));
  await page.waitForTimeout(500);                       // the bottom panel settles (the view size depends on it)
  await expect.poll(async () => {
    const p = await screenWhere(page, 'FL', 'LF-LBJ', (h) => h.kind === 'link' && h.key === 'LF-LBJ', 'mid');
    await page.mouse.move(p.x - 30, p.y - 30);
    await page.mouse.move(p.x, p.y, { steps: 3 });
    await page.waitForTimeout(200);
    return page.getByTestId('force-tip').isVisible();
  }, { timeout: 30_000 }).toBe(true);
  await expect(page.getByTestId('force-tip')).toContainText(' N ');
  await page.evaluate(() => (window as any).__vp.view('iso', false));
  await page.mouse.move(5, 5);
  await both(page, 'forces');
  // every ramp stop has at least 3:1 contrast against both ends of the viewport gradient, in both themes
  for (const t of ['light', 'dark'] as const) {
    await theme(page, t);
    const worst = await page.evaluate(() => {
      const css = (n: string) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
      const lum = (h: string) => { const c = [1, 3, 5].map((i) => parseInt(h.slice(i, i + 2), 16) / 255).map((x) => (x <= 0.04045 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4));
        return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]; };
      const cr = (a: string, b: string) => { const [x, y] = [lum(a), lum(b)].sort((p, q) => p - q); return (y + 0.05) / (x + 0.05); };
      let w = 99;
      for (const s of ['--force-c2', '--force-c1', '--force-0', '--force-t1', '--force-t2', '--force-none']) for (const b of ['--viewport-top', '--viewport-bottom']) w = Math.min(w, cr(css(s), css(b)));
      return w;
    });
    expect(worst, t).toBeGreaterThanOrEqual(3);
  }
  // the ramp is themed: the tension end differs between light and dark
  await theme(page, 'dark');
  const dark = await page.evaluate(() => getComputedStyle(document.documentElement).getPropertyValue('--force-t2').trim());
  await theme(page, 'light');
  const light = await page.evaluate(() => getComputedStyle(document.documentElement).getPropertyValue('--force-t2').trim());
  expect(dark).not.toBe(light);
});

test('measuring: point to point, point to line, angle and ground; measurements follow the car', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'iso', false));
  await page.getByTestId('bottom-measure').click();
  await page.getByTestId('measure-p2p').click();
  const isPt = (k: string) => new Function('h', `return h.kind === 'point' && h.corner === 'FL' && h.key === '${k}'`) as any;
  const a = await screenWhere(page, 'FL', 'LF', isPt('LF'));
  const b = await screenWhere(page, 'FL', 'UBJ', isPt('UBJ'));
  await page.mouse.click(a.x, a.y);
  await page.mouse.click(b.x, b.y);
  await expect(page.getByTestId('measure-row')).toHaveCount(1);
  const dist = (p: number[], q: number[]) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
  let ex = await api(page, '/api/solve', { corner: 'FL', bump: 0, rack: 0 });
  await expect(page.getByTestId('measure-value').first()).toHaveText(`${dist(ex.points.LF, ex.points.UBJ).toFixed(2)} mm`);
  // ground and angle by API-level picks of the same kind as a click
  await page.evaluate(() => {
    const v = (window as any).__visuals;
    v.setMeasureMode('ground'); v.measureClick({ kind: 'point', corner: 'FL', key: 'LBJ' });
    v.setMeasureMode('angle'); v.measureClick({ kind: 'link', corner: 'FL', key: 'LF-LBJ' }); v.measureClick({ kind: 'link', corner: 'FL', key: 'UF-UBJ' });
    v.setMeasureMode('p2l'); v.measureClick({ kind: 'point', corner: 'FL', key: 'TRO' }); v.measureClick({ kind: 'link', corner: 'FL', key: 'LBJ-UBJ' });
    v.setMeasureMode(null);
  });
  await expect(page.getByTestId('measure-row')).toHaveCount(4);
  // the car moves: every measurement is recomputed from the engine's new points
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ bump: { ...s.get().bump, FL: 18 } }); await (window as any).__kin.exact('FL'); });
  ex = await api(page, '/api/solve', { corner: 'FL', bump: 18, rack: 0 });
  const P = ex.points;
  const vals = await page.getByTestId('measure-value').allTextContents();
  expect(vals[0]).toBe(`${dist(P.LF, P.UBJ).toFixed(2)} mm`);
  expect(vals[1]).toBe(`${P.LBJ[2].toFixed(2)} mm`);
  const d1 = [0, 1, 2].map((i) => P.LBJ[i] - P.LF[i]), d2 = [0, 1, 2].map((i) => P.UBJ[i] - P.UF[i]);
  const ang = Math.acos((d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2]) / Math.hypot(...d1) / Math.hypot(...d2)) * 180 / Math.PI;
  expect(vals[2]).toBe(`${ang.toFixed(2)} deg`);
  expect(vals[3]).toMatch(/ mm$/);
  await expect(page.getByTestId('measure-label-1')).toBeVisible();
  // CAD vertices snap too
  await open(page, 'generic_fs_car_cad');
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 120_000 });
  await page.getByTestId('bottom-measure').click();
  // with the CAD parts drawn in front of the joints, a click on a hardpoint still snaps to the hardpoint
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'iso', false));
  await page.getByTestId('measure-p2p').click();
  for (const k of ['UBJ', 'LBJ']) {
    const q = await page.evaluate((k) => { const vp = (window as any).__vp; const r = vp.renderer.domElement.getBoundingClientRect();
      const s = vp.toScreen(vp.pointWorld('FL', k)); return { x: r.left + s.x + 2, y: r.top + s.y - 2 }; }, k);
    await page.mouse.click(q.x, q.y);
  }
  const m0 = (await store(page)).measurements[0];
  expect(m0.refs).toEqual([{ kind: 'point', corner: 'FL', key: 'UBJ' }, { kind: 'point', corner: 'FL', key: 'LBJ' }]);
  await page.evaluate(() => (window as any).__store.set({ measurements: [] }));
  await page.evaluate(() => (window as any).__vp.view('iso', false));
  await page.getByTestId('measure-ground').click();
  const box = (await page.getByTestId('viewport').boundingBox())!;
  const hit = await page.evaluate(({ x, y, w, h }) => {
    const vp = (window as any).__vp;
    for (let i = 0; i < 400; i++) {
      const px = x + w * (0.3 + 0.4 * ((i * 37) % 100) / 100), py = y + h * (0.3 + 0.4 * ((i * 61) % 100) / 100);
      const r = vp.pick({ clientX: px, clientY: py }, true);
      if (r && r.kind === 'cad') return { x: px, y: py };
    }
    return null;
  }, { x: box.x, y: box.y, w: box.width, h: box.height });
  expect(hit).not.toBeNull();
  await page.mouse.click(hit!.x, hit!.y);
  await expect(page.getByTestId('measure-row')).toHaveCount(1);
  const ms = (await store(page)).measurements[0];
  expect(ms.refs[0].kind).toBe('cad');
  // the snapped vertex is a vertex of that part (inside its box) and the value is its height above the ground
  const part = (await store(page)).cad.parts[ms.refs[0].part];
  const loc = ms.refs[0].local;
  for (let i = 0; i < 3; i++) { expect(loc[i]).toBeGreaterThanOrEqual(part.bbox[0][i] - 1e-3); expect(loc[i]).toBeLessThanOrEqual(part.bbox[1][i] + 1e-3); }
  expect(await text(page, 'measure-value')).toBe(`${loc[2].toFixed(2)} mm`);
  await page.evaluate(() => (window as any).__visuals.setMeasureMode(null));
  await both(page, 'measure');
});

test('section view: clipping plane along x, y or z with an offset and caps', async ({ page }) => {
  await open(page, 'generic_fs_car_cad');
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 120_000 });
  await page.getByTestId('rb-section').click();
  await expect(page.getByTestId('section-bar')).toBeVisible();
  await page.getByTestId('section-axis').selectOption('y');
  await page.getByTestId('section-offset').fill('300');
  const st = await page.evaluate(() => { const vp = (window as any).__vp; const m = vp.cad.material;
    return { on: vp.section.on, axis: vp.section.axis, off: vp.section.offset, planes: m.clippingPlanes?.length, c: m.clippingPlanes?.[0]?.constant, n: m.clippingPlanes?.[0]?.normal.toArray(),
      link: vp.corners.FL.links[0].mesh.material.clippingPlanes?.length }; });
  expect(st).toMatchObject({ on: true, axis: 'y', off: 300, planes: 1, link: 1 });
  expect(st.n).toEqual([0, -1, 0]);
  expect(st.c).toBeCloseTo(300, 6);
  await page.evaluate(() => (window as any).__vp.view('front', false));
  await both(page, 'section');
  await page.getByTestId('rb-section').click();
  expect(await page.evaluate(() => (window as any).__vp.cad.material.clippingPlanes)).toBeNull();
});

test.describe('export at device scale 1', () => {
  test.use({ deviceScaleFactor: 1 });
  test('export: a short bump sweep video at a fixed 30 fps (WebM) and a PNG snapshot at 2x', async ({ page }) => {
    await open(page, 'generic_fs_car');
    await page.waitForFunction(() => !!(window as any).__store.get().tablesReady['bump:front:0'], null, { timeout: 120_000 });
    await page.evaluate(() => { (window as any).__visuals.recordFrames = 12; });      // 25 frames, 0.83 s
    await page.getByTestId('tab-view').click();
    const dl = page.waitForEvent('download', { timeout: 120_000 });
    await page.getByTestId('rec-bump').click();
    const d = await dl;
    expect(d.suggestedFilename()).toMatch(/-bump\.webm$/);
    const f = (await d.path())!;
    const bytes = fs.readFileSync(f);
    expect([...bytes.subarray(0, 4)]).toEqual([0x1a, 0x45, 0xdf, 0xa3]);              // EBML (WebM) magic
    await expect.poll(async () => (await store(page)).recording).toBeNull();
    const info = await page.evaluate(() => (window as any).__lastVideo);
    expect(info.frames).toBe(25);
    expect(info.method).toContain('WebCodecs');
    // the browser plays it for frames / 30 s, however long the drawing took
    const dur = await page.evaluate(async (b64) => {
      const v = document.createElement('video');
      v.src = URL.createObjectURL(new Blob([Uint8Array.from(atob(b64), (c) => c.charCodeAt(0))], { type: 'video/webm' }));
      await new Promise((r, j) => { v.onloadedmetadata = r; v.onerror = () => j(new Error('not playable')); });
      return v.duration;
    }, bytes.toString('base64'));
    expect(Math.abs(dur - 25 / 30)).toBeLessThan(0.05);
    // a key frame of a large window is hundreds of kilobytes: the writer takes it. It once failed with "Maximum call
    // stack size exceeded" on any video of more than about 100 kB, which is every real one
    const big = await page.evaluate(async () => {
      const frames = [{ data: new Uint8Array(400_000).fill(7), key: true, timestampUs: 0 }, { data: new Uint8Array(250_000).fill(9), key: false, timestampUs: 33_333 },
        ...Array.from({ length: 200 }, (_, i) => ({ data: new Uint8Array(40_000).fill(i & 255), key: false, timestampUs: (i + 2) * 33_333 }))];
      const t0 = performance.now();
      const b: Blob = (window as any).__webm(frames, 'V_VP8', 1920, 1080, 202 * 1000 / 30);
      const ms = performance.now() - t0;
      return { size: b.size, head: [...new Uint8Array(await b.slice(0, 4).arrayBuffer())], ms };
    });
    expect(big.head).toEqual([0x1a, 0x45, 0xdf, 0xa3]);
    expect(big.size).toBeGreaterThan(8_650_000);                                      // every byte of every frame is in it
    expect(big.ms).toBeLessThan(2000);                                                // and the page is not held
    const dl2 = page.waitForEvent('download');
    await page.getByTestId('snapshot').click();
    const png = fs.readFileSync((await (await dl2).path())!);
    const w = png.readUInt32BE(16), h = png.readUInt32BE(20);
    const css = (await page.getByTestId('viewport').boundingBox())!;
    expect(w).toBe(Math.round(css.width) * 2);
    expect(h).toBe(Math.round(css.height) * 2);
  });
});

test('overlays free their GPU buffers: geometries stay flat over 50 drag frames with measurements and clearance', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.waitForFunction(() => !!(window as any).__store.get().tablesReady['bump:front:0'], null, { timeout: 120_000 });
  await page.getByTestId('bottom-clearance').click();
  await expect(page.getByTestId('clr-row').first()).toBeVisible();
  await page.evaluate(() => {
    const v = (window as any).__visuals;
    v.setMeasureMode('p2p'); v.measureClick({ kind: 'point', corner: 'FL', key: 'LF' }); v.measureClick({ kind: 'point', corner: 'FL', key: 'UBJ' });
    v.setMeasureMode('ground'); v.measureClick({ kind: 'point', corner: 'FL', key: 'LBJ' });
    v.setMeasureMode(null);
  });
  const geoms = () => page.evaluate(() => (window as any).__vp.renderer.info.memory.geometries);
  const drag = async (from: number, n: number) => {
    for (let i = 0; i < n; i++) {
      await page.evaluate((b) => { (window as any).__kin.setBump('FL', b, true); (window as any).__vp.renderNow(); }, from + i * 0.4);
      await page.waitForTimeout(20);
    }
  };
  await drag(-10, 10);                                     // warm up: every overlay drawn once
  await page.waitForFunction(() => !(window as any).__store.get().clearance?.busy);
  // the background precompute (bump, rack and roll tables) finishes first: a table arriving inside the measured
  // window is not a leak. The tables are computed one after another and the progress is empty for an instant
  // between two of them, so "finished" is no progress for a second and a half, not no progress at one look
  await page.waitForFunction(() => {
    const w = window as any;
    if (w.__store.get().progress) { w.__quietSince = null; return false; }
    w.__quietSince ??= performance.now();
    return performance.now() - w.__quietSince > 1500;
  }, null, { timeout: 180_000, polling: 100 });
  // both counts are taken with the overlays settled: no clearance asked for or waiting, and the result drawn. An
  // answer that arrives between a draw and the count replaces the six dimension lines, and the count then
  // depends on which side of that instant it was taken (six apart, which is not a leak)
  const settled = async () => {
    await page.waitForFunction(() => { const v = (window as any).__visuals; return !(window as any).__store.get().clearance?.busy && !v.clrInflight && !v.clrQueued; });
    await page.evaluate(() => (window as any).__vp.renderNow());
  };
  await drag(-10, 3);
  await settled();
  const g0 = await geoms();
  await drag(-6, 50);
  await settled();
  const g1 = await geoms();
  expect(g1 - g0).toBeLessThanOrEqual(2);
});

test('CAD parts without WEBGL_multi_draw: merged meshes per body, still visible per part and following their body', async ({ page }) => {
  await api(page, '/api/open', { example: 'generic_fs_car_cad' });
  await page.goto('about:blank');
  await page.goto('/#token=' + TOKEN);
  await page.waitForFunction(() => !!(window as any).__store.get().cad, null, { timeout: 120_000 });
  await page.evaluate(() => { (window as any).__cadOptions.forceMerged = true; (window as any).__visuals.loadCad(); });
  await page.waitForFunction(() => { const s = (window as any).__store.get(); return !!s.cad && (window as any).__vp.cad.batch?.drawCalls > 0; }, null, { timeout: 120_000 });
  const st = await page.evaluate(() => { const c = (window as any).__vp.cad; return { merged: c.merged, calls: c.batch.drawCalls, bodies: new Set(c.parts.map((p: any) => p.body)).size }; });
  expect(st.merged).toBe(true);
  expect(st.calls).toBe(st.bodies);
  const cad = (await store(page)).cad;
  const up = cad.parts.findIndex((p: any) => p.display === 'upright_fl');
  await page.evaluate(async () => { const s = (window as any).__store; s.set({ bump: { ...s.get().bump, FL: 20 } }); await (window as any).__kin.exact('FL'); (window as any).__vp.renderNow(); });
  const ex = await api(page, '/api/solve', { corner: 'FL', bump: 20, rack: 0 });
  const m = await page.evaluate((k) => (window as any).__vp.cad.batch.getMatrixAt((window as any).__vp.cad['inst'][k], new (window as any).__THREE.Matrix4()).elements, up);
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) expect(m[c * 4 + r]).toBeCloseTo(ex.transforms.upright[r * 4 + c], 5);
  const calls0 = st.calls;
  await page.evaluate((k) => { (window as any).__store.set((s: any) => ({ cadHidden: { ...s.cadHidden, [k]: true } })); (window as any).__vp.renderNow(); }, up);
  expect(await page.evaluate((k) => (window as any).__vp.cad.batch.getVisibleAt((window as any).__vp.cad['inst'][k]), up)).toBe(false);
  expect(await page.evaluate(() => (window as any).__vp.cad.batch.drawCalls)).toBe(calls0);   // the body still has its rim
  await page.evaluate(() => { (window as any).__cadOptions.forceMerged = false; });
});

test('the readout box never covers the view toolbar', async ({ page }) => {
  await open(page, 'generic_fs_car');
  await page.getByTestId('projection').click();
  for (const [c, v] of [['FL', 'front'], ['FR', 'front'], ['FL', 'right'], ['RR', 'back'], ['FL', 'iso']] as [string, string][]) {
    await page.evaluate(({ c, v }) => { (window as any).__store.set({ active: c }); (window as any).__vp.viewCorner(c, v, false); }, { c, v });
    await page.waitForTimeout(150);
    const ro = (await page.getByTestId('readout').boundingBox())!, tb = (await page.getByTestId('vtools').boundingBox())!;
    const overlap = ro.x < tb.x + tb.width && ro.x + ro.width > tb.x && ro.y < tb.y + tb.height && ro.y + ro.height > tb.y;
    expect(overlap, `${c} ${v}`).toBe(false);
  }
  await page.evaluate(() => (window as any).__vp.viewCorner('FL', 'front', false));
  await page.screenshot({ path: path.join(SHOTS, 'readout-toolbar.png') });
  await page.getByTestId('projection').click();
});
