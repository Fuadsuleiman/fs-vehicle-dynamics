import { render } from 'preact';
import { useEffect } from 'preact/hooks';
import '@fontsource/source-sans-3/400.css';
import '@fontsource/source-sans-3/600.css';
import '@fontsource/source-sans-3/700.css';
import './styles.css';
import { api, EngineDown, waitForEngine, watchEngine } from './api';
import { Icon } from './icons';
import { kin } from './kin';
import { store, useStore } from './store';
import { FileMenu, OpenDialog, PathDialog, Ribbon, StatusBar, TitleBar } from './components/Chrome';
import { installFileKeys } from './files';
import { ViewportPanel } from './components/ViewportPanel';
import { ModelTree, Properties } from './components/Panels';
import { Plots } from './components/Plots';
import { Checker, ChecksBottom } from './components/Checker';
import { Simulation } from './components/Simulation';
import { Palette } from './components/Palette';
import { Guided } from './components/Guided';
import { TraceTrack } from './components/TraceTrack';
import { RecoveryDialog } from './components/Recovery';
import { AboutDialog, KeysDialog, ProblemDialog, checkUpdateAtStart, installPageErrorLog } from './components/About';
import { ClearancePanel, ForcesPanel, MeasurePanel } from './components/Analysis';
import { CompareDialog, ComparePanel, ReportDialog } from './components/Compare';
import { useCmp } from './compare';
import { StartScreen, useStartShown } from './components/Start';
import { runTour, Tour, TourOffer } from './components/Tour';
import { StepImport } from './components/StepImport';
import { Workbook } from './components/WorkbookImport';
import { AlignmentPanel, NameDialog, SetupSheetDialog } from './components/Alignment';
import { CarDataDialog, CarDataOffer } from './components/CarData';
import { GroundPanel } from './components/Ground';
import { NumbersPanel, SteeringPanel } from './components/Numbers';
import { MovesPanel } from './components/Moves';
import { SetupLab } from './components/Lab';
import { LapTime } from './components/LapTime';
import { offerTourOnce, refreshCadAvailable } from './welcome';
import './polish.css';   // shape, depth and motion: after every other stylesheet

function applyTheme() {
  const s = store.get();
  const dark = s.theme === 'dark' || (s.theme === 'system' && s.systemDark);
  document.documentElement.dataset.theme = dark ? 'dark' : 'light';
}

function Results() {
  const bottom = useStore((s) => s.bottom);
  const report = useStore((s) => s.report);
  const n = report ? report.counts.critical + report.counts.warning : null;
  const comparing = useCmp((s) => !!s.model);
  // the tables of numbers need more room than the curves: these tabs take a taller results panel
  const strengthView = useStore((s) => s.strengthView);
  const tall = bottom === 'numbers' || bottom === 'steering' || bottom === 'moves' || (bottom === 'forces' && strengthView);
  return <section class={'panel results' + (tall ? ' tall' : '')} aria-label="Results">
    <div class="ptabs" role="tablist" aria-label="Result panels">
      <button role="tab" aria-selected={(bottom === 'curves')} onClick={() => store.set({ bottom: 'curves' })}>Curves</button>
      <button role="tab" aria-selected={(bottom === 'numbers')} onClick={() => store.set({ bottom: 'numbers' })} data-testid="bottom-numbers">Car numbers</button>
      <button role="tab" aria-selected={(bottom === 'steering')} onClick={() => store.set({ bottom: 'steering' })} data-testid="bottom-steering">Steering</button>
      <button role="tab" aria-selected={(bottom === 'moves')} onClick={() => store.set({ bottom: 'moves' })} data-testid="bottom-moves">What moves this</button>
      <button role="tab" aria-selected={(bottom === 'alignment')} onClick={() => store.set({ bottom: 'alignment' })} data-testid="bottom-alignment">Alignment</button>
      <button role="tab" aria-selected={(bottom === 'checks')} onClick={() => store.set({ bottom: 'checks' })} data-testid="bottom-checks">Checks{n !== null ? ` (${n})` : ''}</button>
      <button role="tab" aria-selected={(bottom === 'clearance')} onClick={() => store.set({ bottom: 'clearance' })} data-testid="bottom-clearance">Clearance</button>
      <button role="tab" aria-selected={(bottom === 'ground')} onClick={() => store.set({ bottom: 'ground' })} data-testid="bottom-ground">Ground clearance</button>
      <button role="tab" aria-selected={(bottom === 'forces')} onClick={() => store.set({ bottom: 'forces' })} data-testid="bottom-forces">Forces</button>
      <button role="tab" aria-selected={(bottom === 'measure')} onClick={() => store.set({ bottom: 'measure' })} data-testid="bottom-measure">Measurements</button>
      {comparing && <button role="tab" aria-selected={(bottom === 'compare')} onClick={() => store.set({ bottom: 'compare' })} data-testid="bottom-compare">Compare</button>}
    </div>
    <div style={{ flex: 1, minHeight: 0, display: bottom === 'curves' ? 'grid' : 'none' }}><Plots /></div>
    {bottom === 'numbers' && <NumbersPanel />}
    {bottom === 'steering' && <SteeringPanel />}
    {bottom === 'moves' && <MovesPanel />}
    {bottom === 'alignment' && <AlignmentPanel />}
    {bottom === 'checks' && <ChecksBottom />}
    {bottom === 'clearance' && <ClearancePanel />}
    {bottom === 'ground' && <GroundPanel />}
    {bottom === 'forces' && <ForcesPanel />}
    {bottom === 'measure' && <MeasurePanel />}
    {bottom === 'compare' && <ComparePanel />}
  </section>;
}

/** Shown when the engine stops answering: the last solved pose stays on screen; Restart brings it back. */
function EngineBanner() {
  const down = useStore((s) => s.engineDown);
  const msg = useStore((s) => s.message);
  if (!down) return null;
  return <div class="backdrop" role="alertdialog" aria-label="Engine stopped" data-testid="engine-down">
    <div class="dialog">
      <div class="phead"><span style={{ display: 'flex', gap: '6px', alignItems: 'center' }}><Icon name="alert-triangle" class="sev-critical" />Engine stopped</span></div>
      <div class="body"><div>The suspkin engine is not answering, so nothing can be solved. The view shows the last pose the engine solved.</div>
        <div class="muted">{msg}</div></div>
      <div class="row"><button class="btn" data-testid="restart-engine" onClick={() => kin.restart()}>Restart</button></div>
    </div>
  </div>;
}

/** An unlinked right corner that differs from the left one: the 3D view, curves, checks, Compare and the simulation
 *  are symmetric. Shown on every tab while it holds: as the accepted approximation, or as the reason they refuse. */
function AsymBanner() {
  const al = useStore((s) => (s.model as any)?.alignment as { unlinked_right: string[]; symmetric: boolean; notes: string[]; active: string } | undefined);
  if (!al || !al.unlinked_right?.length) return null;
  const text = al.notes.find((n) => /set on its own|Symmetric approximation/.test(n)) ?? '';
  return <div class={'asymbanner' + (al.symmetric ? '' : ' refused')} role="status" data-testid="asym-banner">
    <Icon name="alert-triangle" size={14} class={al.symmetric ? 'sev-warning' : 'sev-critical'} /><span>Setup '{al.active}': {text}.</span>
    <button class="btn link" onClick={() => store.set({ tab: 'kinematics', bottom: 'alignment' })}>Alignment</button>
  </div>;
}

// Escape closes whatever is on top, wherever the keyboard focus is. A dialog opened with the mouse leaves the focus on
// the button behind it, so the dialog's own key handler never saw the key and Escape seemed dead. This is the
// fallback only: it waits a moment, and acts if the dialog that was on top is still there (the dialogs that answer
// Escape themselves, the STEP wizard, the tour and the path dialog among them, have closed by then).
const shownEl = (el: Element) => (el as HTMLElement).offsetParent !== null || getComputedStyle(el).position === 'fixed';
const topLayer = () => { const all = [...document.querySelectorAll('.dialog, [role="dialog"], .filemenu')].filter(shownEl); return all[all.length - 1] ?? null; };
window.addEventListener('keydown', (e) => {
  if (e.key !== 'Escape' || e.isComposing) return;
  const top = topLayer();
  if (!top) return;
  window.setTimeout(() => {
    if (!document.body.contains(top) || topLayer() !== top) return;          // something already answered the key
    if (top.classList.contains('filemenu')) { document.querySelector<HTMLElement>('.menuback')?.click(); return; }
    const buttons = [...top.querySelectorAll<HTMLButtonElement>('button:not(:disabled)')];
    const close = buttons.find((b) => b.getAttribute('aria-label') === 'Close') ?? buttons.find((b) => /^(Cancel|Close|Not now|Skip)$/.test((b.textContent ?? '').trim()));
    close?.click();
  }, 60);
});

function App() {
  const tab = useStore((s) => s.tab);
  const covered = useStartShown();
  useStore((s) => s.theme);
  useEffect(() => {
    applyTheme();
    const un = store.sub(applyTheme);
    // follow-system: the OS theme goes into the store, so the document, the 3D view and the plots all re-theme
    const mq = window.matchMedia('(prefers-color-scheme: dark)');
    const onOs = () => store.set({ systemDark: mq.matches });
    mq.addEventListener('change', onOs);
    (async () => {
      try {
        await waitForEngine();
      } catch (e: any) {
        store.set({ engineDown: true, booting: false, message: e.message });
        return;
      }
      kin.connect();
      installPageErrorLog();
      checkUpdateAtStart();
      watchEngine((why) => { if (!store.get().engineDown) store.set({ engineDown: true, message: why }); });
      api<any>('/api/examples').then((r) => store.set({ examples: r.examples, examplesError: null }))
        .catch((e) => store.set({ examplesError: `The example cars could not be listed: ${e.message}` }));
      void refreshCadAvailable();
      // after the first car opens, offer the guided tour once
      kin.openListeners.add(() => setTimeout(offerTourOnce, 0));
      // a car already open on the server is reopened; otherwise the start screen
      api<any>('/api/model').then(async (m) => {
        try { await kin.open({ path: m.path }); } catch (e: any) {
          if (!(e instanceof EngineDown)) store.set({ start: true, notice: `The last car could not be reopened: ${e.message}` });
        }
      }).catch((e) => { if (!(e instanceof EngineDown)) store.set({ start: true }); })
        .finally(() => store.set({ booting: false }));
    })();
    return () => { un(); mq.removeEventListener('change', onOs); };
  }, []);
  return <div class="shell">
    <TitleBar />
    <Ribbon covered={covered} />
    <div class="covered" inert={covered} aria-hidden={covered || undefined}>
    <AsymBanner />
    <div class="work" style={{ display: tab === 'checks' || tab === 'simulation' || tab === 'lab' || tab === 'laptime' ? 'none' : 'flex' }}>
      <ModelTree />
      <div class="center">
        <ViewportPanel />
        <Results />
      </div>
      <Properties />
    </div>
    {tab === 'checks' && <Checker />}
    {tab === 'lab' && <SetupLab />}
    {tab === 'laptime' && <LapTime />}
    {tab === 'simulation' && <Simulation />}
    <StatusBar />
    </div>
    <StartScreen />
    <StepImport />
    <Workbook />
    <OpenDialog />
    <FileMenu />
    <CompareDialog />
    <ReportDialog />
    <CarDataDialog />
    <CarDataOffer />
    <SetupSheetDialog />
    <NameDialog />
    <TourOffer />
    <Tour />
    <Palette />
    <Guided />
    <TraceTrack />
    <RecoveryDialog />
    <AboutDialog />
    <ProblemDialog />
    <KeysDialog />
    {/* asked for by other dialogs (Report a problem, Save as), so it is drawn last and lies on top of them */}
    <PathDialog />
    <EngineBanner />
  </div>;
}

installFileKeys();
// F1: the guided tour, from anywhere
window.addEventListener('keydown', (e) => { if (e.key === 'F1') { e.preventDefault(); runTour(); } });
// Ctrl+Z and Ctrl+Y (Ctrl+Shift+Z too): undo and redo on every tab. A text field keeps its own typing undo; a
// slider or a tick box has none, so the app's undo answers there.
window.addEventListener('keydown', (e) => {
  if (!(e.ctrlKey || e.metaKey) || e.altKey || e.isComposing) return;
  const k = e.key.toLowerCase();
  if (k !== 'z' && k !== 'y') return;
  const t = e.target as HTMLElement | null;
  const typing = !!t && (t.tagName === 'TEXTAREA' || t.isContentEditable
    || (t.tagName === 'INPUT' && !/^(range|checkbox|radio|button|submit|color)$/.test((t as HTMLInputElement).type)));
  if (typing) return;
  e.preventDefault();
  if (k === 'y' || e.shiftKey) void kin.redo(); else void kin.undo();
});
render(<App />, document.getElementById('app')!);
