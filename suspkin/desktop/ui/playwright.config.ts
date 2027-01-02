import { defineConfig } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

// Runs against the production build (`npm run build`) served by the real engine server:
//   python -m suspkin serve --port 8777 --token e2e --ui desktop/ui/dist
const SUSPKIN = path.resolve(__dirname, '../..');
// another checkout may hold the default port: SUSPKIN_E2E_PORT picks a free one
const PORT = process.env.SUSPKIN_E2E_PORT ?? '8777';
export default defineConfig({
  testDir: './tests',
  // the docs screenshots are regenerated only on purpose: `npm run screenshots`
  testIgnore: process.env.SUSPKIN_DOCS ? [] : ['**/docs-*.spec.ts'],
  timeout: 180_000,
  expect: { timeout: 60_000 },
  workers: 1,
  // in CI one retry tells a flaky run on a loaded runner from a fault (a retried pass is reported as flaky)
  retries: process.env.CI ? 1 : 0,
  reporter: [['list']],
  use: {
    baseURL: `http://127.0.0.1:${PORT}/`,
    viewport: { width: 1440, height: 900 },
    deviceScaleFactor: 2,
    // on the runner a failed test leaves a picture of the page (CI keeps it with the page's text)
    screenshot: process.env.CI ? 'only-on-failure' : 'off',
    // the guided tour is offered once on a first launch; the tests that are not about it start as if it was seen
    // (tests/welcome.spec.ts clears this); 8779 is the engine-restart test's own server
    storageState: { cookies: [], origins: [PORT, '8779'].map((p) => ({ origin: `http://127.0.0.1:${p}`, localStorage: [{ name: 'suspkin.tourOffered', value: 'true' }] })) },
    launchOptions: { args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] },
  },
  webServer: {
    command: `python -m suspkin serve --port ${PORT} --token e2e --ui ${path.join(SUSPKIN, 'desktop/ui/dist')}`,
    cwd: SUSPKIN,
    // simulation runs and CAD tessellations go to ignored folders inside the UI folder
    env: { PYTHONPATH: path.join(SUSPKIN, 'src'), SUSPKIN_SIM_STORE: path.join(__dirname, 'test-results', `sim-store-${Date.now()}`), SUSPKIN_CACHE: path.join(__dirname, '.cad-cache'),
      SUSPKIN_RECENT: path.join(__dirname, 'test-results', `recent-${Date.now()}.json`),
      // the shared engine keeps no recovery copies: a test must not be asked about the work another one left
      // unsaved (tests/recovery.spec.ts starts an engine of its own with them on)
      SUSPKIN_AUTOSAVE: '0', SUSPKIN_RECOVERY: path.join(__dirname, 'test-results', `recovery-${Date.now()}`),
      // its log goes with the test results, and it asks no release list (tests/about.spec.ts serves its own)
      SUSPKIN_LOGS: path.join(__dirname, 'test-results', `logs-${Date.now()}`), SUSPKIN_UPDATE_CHECK: '0' },
    url: `http://127.0.0.1:${PORT}/`,
    reuseExistingServer: false,
    timeout: 60_000,
  },
});
