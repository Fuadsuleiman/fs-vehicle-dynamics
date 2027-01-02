import { defineConfig } from 'vite';
import preact from '@preact/preset-vite';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

// Dev: `python -m suspkin serve --port 8765 --token dev` and `npm run dev`; /api is proxied to the server.
const target = process.env.SUSPKIN_SERVER ?? 'http://127.0.0.1:8765';

// the desktop app's version, shown in About and compared with the newest release (one source: tauri.conf.json)
const appVersion = JSON.parse(readFileSync(fileURLToPath(new URL('../src-tauri/tauri.conf.json', import.meta.url)), 'utf8')).version;

export default defineConfig({
  plugins: [preact()],
  define: { __APP_VERSION__: JSON.stringify(appVersion) },
  base: './',
  // changeOrigin: the server checks the Host header, so the proxy sends the server's own host
  server: { port: 5173, strictPort: true, proxy: { '/api': { target, changeOrigin: true } } },
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
});
