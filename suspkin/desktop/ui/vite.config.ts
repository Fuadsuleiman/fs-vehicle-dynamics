import { defineConfig } from 'vite';
import preact from '@preact/preset-vite';

// Dev: `python -m suspkin serve --port 8765 --token dev` and `npm run dev`; /api is proxied to the server.
const target = process.env.SUSPKIN_SERVER ?? 'http://127.0.0.1:8765';

export default defineConfig({
  plugins: [preact()],
  base: './',
  // changeOrigin: the server checks the Host header, so the proxy sends the server's own host
  server: { port: 5173, strictPort: true, proxy: { '/api': { target, changeOrigin: true } } },
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
});
