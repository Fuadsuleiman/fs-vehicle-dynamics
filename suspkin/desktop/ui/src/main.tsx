import { render } from 'preact';
import { useEffect } from 'preact/hooks';
import '@fontsource/source-sans-3/400.css';
import '@fontsource/source-sans-3/600.css';
import '@fontsource/source-sans-3/700.css';
import './styles.css';
import { api } from './api';
import { kin } from './kin';
import { store, useStore } from './store';
import { OpenDialog, Ribbon, StatusBar, TitleBar } from './components/Chrome';
import { ViewportPanel } from './components/ViewportPanel';
import { ModelTree, Properties } from './components/Panels';
import { Plots } from './components/Plots';
import { Checker, ChecksBottom } from './components/Checker';

function applyTheme() {
  const t = store.get().theme;
  const dark = t === 'dark' || (t === 'system' && window.matchMedia('(prefers-color-scheme: dark)').matches);
  document.documentElement.dataset.theme = dark ? 'dark' : 'light';
}

function Results() {
  const bottom = useStore((s) => s.bottom);
  const report = useStore((s) => s.report);
  const n = report ? report.counts.critical + report.counts.warning : null;
  return <section class="panel results" aria-label="Results">
    <div class="ptabs" role="tablist" aria-label="Result panels">
      <button role="tab" aria-selected={(bottom === 'curves')} onClick={() => store.set({ bottom: 'curves' })}>Curves</button>
      <button role="tab" aria-selected={(bottom === 'checks')} onClick={() => store.set({ bottom: 'checks' })} data-testid="bottom-checks">Checks{n !== null ? ` (${n})` : ''}</button>
    </div>
    <div style={{ flex: 1, minHeight: 0, display: bottom === 'curves' ? 'grid' : 'none' }}><Plots /></div>
    {bottom === 'checks' && <ChecksBottom />}
  </section>;
}

function App() {
  const tab = useStore((s) => s.tab);
  useStore((s) => s.theme);
  useEffect(() => {
    applyTheme();
    const un = store.sub(applyTheme);
    const mq = window.matchMedia('(prefers-color-scheme: dark)');
    mq.addEventListener('change', applyTheme);
    api<any>('/api/examples').then((r) => store.set({ examples: r.examples })).catch((e) => store.set({ message: `Server not reachable: ${e.message}` }));
    api<any>('/api/model').then(async (m) => { await kin.open({ path: m.path }); }).catch(() => store.set({ openDialog: true }));
    return () => { un(); mq.removeEventListener('change', applyTheme); };
  }, []);
  return <div class="shell">
    <TitleBar />
    <Ribbon />
    <div class="work" style={{ display: tab === 'checks' ? 'none' : 'flex' }}>
      <ModelTree />
      <div class="center">
        <ViewportPanel />
        <Results />
      </div>
      <Properties />
    </div>
    {tab === 'checks' && <Checker />}
    <StatusBar />
    <OpenDialog />
  </div>;
}

render(<App />, document.getElementById('app')!);
