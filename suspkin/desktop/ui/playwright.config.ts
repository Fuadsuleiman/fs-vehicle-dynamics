import { defineConfig } from '@playwright/test';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

// Runs against the production build (`npm run build`) served by the real engine server:
//   python -m suspkin serve --port 8777 --token e2e --ui desktop/ui/dist
const SUSPKIN = path.resolve(__dirname, '../..');
export default defineConfig({
  testDir: './tests',
  // the docs screenshots are regenerated only on purpose: `npm run screenshots`
  testIgnore: process.env.SUSPKIN_DOCS ? [] : ['**/docs-screenshots.spec.ts'],
  timeout: 180_000,
  expect: { timeout: 60_000 },
  workers: 1,
  reporter: [['list']],
  use: {
    baseURL: 'http://127.0.0.1:8777/',
    viewport: { width: 1440, height: 900 },
    deviceScaleFactor: 2,
    launchOptions: { args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] },
  },
  webServer: {
    command: `python -m suspkin serve --port 8777 --token e2e --ui ${path.join(SUSPKIN, 'desktop/ui/dist')}`,
    cwd: SUSPKIN,
    // CAD tessellations go to an ignored cache inside the UI folder (cold on a fresh checkout)
    env: { PYTHONPATH: path.join(SUSPKIN, 'src'), SUSPKIN_CACHE: path.join(__dirname, '.cad-cache') },
    url: 'http://127.0.0.1:8777/',
    reuseExistingServer: false,
    timeout: 60_000,
  },
});
