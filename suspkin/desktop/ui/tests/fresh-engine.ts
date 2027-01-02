// A private engine with no car open (the start screen shows), on a free port, with its own recent-files list.
// A new port is a new origin, so the page's localStorage starts empty too (the tour has not been offered).
import { spawn, type ChildProcess } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
export const SUSPKIN = path.resolve(__dirname, '../../..');
export const TOKEN = 'fresh';

export type Engine = { url: string; base: string; port: number; proc: ChildProcess; stop: () => void };

export async function freshEngine(extraEnv: Record<string, string> = {}): Promise<Engine> {
  const tmp = tmpDir('fresh-');
  const proc = spawn('python', ['-m', 'suspkin', 'serve', '--port', '0', '--token', TOKEN, '--ui', path.join(SUSPKIN, 'desktop/ui/dist')], {
    cwd: SUSPKIN, stdio: ['pipe', 'pipe', 'inherit'],
    env: { ...process.env, PYTHONPATH: path.join(SUSPKIN, 'src'), SUSPKIN_RECENT: path.join(tmp, 'recent.json'),
      SUSPKIN_SIM_STORE: path.join(tmp, 'sim-store'), SUSPKIN_CACHE: path.join(__dirname, '..', '.cad-cache'), ...extraEnv },
  });
  const port = await new Promise<number>((res, rej) => {
    let buf = '';
    const t = setTimeout(() => rej(new Error('the engine did not start')), 60_000);
    proc.stdout!.on('data', (d) => {
      buf += String(d);
      const m = /"event": "listening".*?"port": (\d+)/.exec(buf);
      if (m) { clearTimeout(t); res(Number(m[1])); }
    });
    proc.on('exit', (c) => rej(new Error(`the engine exited (${c})`)));
  });
  const base = `http://127.0.0.1:${port}`;
  return { base, port, url: `${base}/#token=${TOKEN}`, proc, stop: () => { proc.kill('SIGKILL'); } };
}

export function tmpDir(prefix: string): string {
  fs.mkdirSync(path.join(__dirname, '..', 'test-results'), { recursive: true });
  return fs.mkdtempSync(path.join(__dirname, '..', 'test-results', prefix));
}
