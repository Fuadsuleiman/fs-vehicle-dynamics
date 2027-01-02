// The start screen: shown at launch when no car is open (and from File, Start screen). Your own car first (new
// from hardpoints, open a project, import STEP parts, recent projects); the bundled examples are a smaller section
// to explore. Every action reports a failure on the screen.
import { useEffect, useLayoutEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { store, useStore } from '../store';
import { askPath, files } from '../files';
import { openStepImport } from './StepImport';
import { RecoveryCards } from './Recovery';
import {
  checkExisting, HARDPOINT_FILTER, newFromTemplate, openCar, openProjectDialog, recentProjects,
  refreshCadAvailable, startTour, type RecentProject,
} from '../welcome';

/** True while the start screen covers the workspace (the workspace behind it is then inert). */
export function useStartShown() {
  const start = useStore((s) => s.start);
  const booting = useStore((s) => s.booting);
  const dlg = useStore((s) => s.openDialog);
  const down = useStore((s) => s.engineDown);
  return (start || booting) && !dlg && !down;
}

function useRecent(shown: boolean): RecentProject[] {
  const [rows, setRows] = useState(() => recentProjects.get());
  useEffect(() => { const l = () => setRows(recentProjects.get()); const un = recentProjects.sub(l); l(); return un; }, []);
  useEffect(() => { if (shown) setRows(recentProjects.get()); }, [shown]);
  return rows;
}

/** A small modal for the start screen's flows: Escape and the close button close it, Tab stays inside it. */
function Modal(p: { title: string; onClose: () => void; children: any; footer: any; testid: string }) {
  const ref = useRef<HTMLDivElement>(null);
  // a layout effect: the keys and the focus work from the first frame (effects may wait for a paint)
  useLayoutEffect(() => {
    const back = document.activeElement as HTMLElement | null;
    const first = ref.current?.querySelector<HTMLElement>('input, select, button:not(.iconbtn)');
    (first ?? ref.current)?.focus();
    // Escape closes wherever the focus is (a path dialog on top answers its own keys first)
    const onEsc = (e: KeyboardEvent) => { if (e.key === 'Escape' && !files.get().pathDialog) { e.stopPropagation(); close.current(); } };
    window.addEventListener('keydown', onEsc, true);
    return () => { window.removeEventListener('keydown', onEsc, true); back?.focus?.(); };
  }, []);
  const close = useRef(p.onClose);
  close.current = p.onClose;
  const onKey = (e: KeyboardEvent) => {
    if (e.key !== 'Tab' || !ref.current) return;
    const f = [...ref.current.querySelectorAll<HTMLElement>('button:not(:disabled), input:not(:disabled), select:not(:disabled)')];
    if (!f.length) return;
    const i = f.indexOf(document.activeElement as HTMLElement);
    if (e.shiftKey && i <= 0) { e.preventDefault(); f[f.length - 1].focus(); } else if (!e.shiftKey && i === f.length - 1) { e.preventDefault(); f[0].focus(); }
  };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) p.onClose(); }}>
    <div class="dialog" role="dialog" aria-modal="true" aria-label={p.title} ref={ref} tabIndex={-1} onKeyDown={onKey} data-testid={p.testid}>
      <div class="phead">{p.title}<button class="iconbtn" aria-label="Close" onClick={p.onClose}><Icon name="x" size={14} /></button></div>
      <div class="body">{p.children}</div>
      <div class="row">{p.footer}</div>
    </div>
  </div>;
}

/** A path field with a Browse button (the native dialog in the desktop app, the path field in a browser). */
function PathField(p: { label: string; value: string; set: (v: string) => void; placeholder: string; testid: string; filters: any[] }) {
  return <label>{p.label}<span class="pathfield">
    <input class="field" value={p.value} placeholder={p.placeholder} data-testid={p.testid} onInput={(e) => p.set((e.target as HTMLInputElement).value)} />
    <button type="button" class="btn" aria-label={`Browse for the ${p.label.toLowerCase()}`} data-testid={`${p.testid}-browse`}
      onClick={async () => { const v = await askPath(p.label, p.label, p.value, 'open', p.filters); if (v) p.set(v); }}>Browse…</button>
  </span></label>;
}

function NewCarDialog(p: { onClose: () => void }) {
  const [front, setFront] = useState('');
  const [rear, setRear] = useState('');
  const [busy, setBusy] = useState('');
  const [err, setErr] = useState('');
  const run = async (what: string, fn: () => Promise<boolean>) => {
    setBusy(what); setErr('');
    try { if (await fn()) p.onClose(); } catch (e: any) { setErr(e.message || String(e)); } finally { setBusy(''); }
  };
  return <Modal title="New car from hardpoints" onClose={p.onClose} testid="new-car-dialog"
    footer={<button class="btn" onClick={p.onClose}>Cancel</button>}>
    <div class="muted">Your car is described by two hardpoint files, one per axle (YAML: the pickup points in mm,
      ISO 8855 axes or the frame the file names). Use your own, or start from a copy of the template and edit the
      points in the app.</div>
    <div class="subhead">Your hardpoint files</div>
    <PathField label="Front hardpoints" value={front} set={setFront} placeholder="front.yaml" testid="new-front" filters={HARDPOINT_FILTER} />
    <PathField label="Rear hardpoints" value={rear} set={setRear} placeholder="rear.yaml" testid="new-rear" filters={HARDPOINT_FILTER} />
    <div class="actions"><button class="btn primary" disabled={!!busy || !front.trim() || !rear.trim()} data-testid="new-open-pair"
      onClick={() => run('pair', () => openCar({ front: front.trim(), rear: rear.trim() }))}>Open these files</button></div>
    <div class="subhead">Or start from a template</div>
    <div class="muted">Copies the generic FS car (a made-up car with typical Formula Student geometry) to a project
      file you name, with its two hardpoint files beside it, and opens the copy.</div>
    <div class="actions"><button class="btn" disabled={!!busy} data-testid="new-template"
      onClick={() => run('template', newFromTemplate)}>Copy the template to…</button></div>
    {busy && <div class="muted" role="status">{busy === 'template' ? 'Copying the template and opening it…' : 'Opening and solving the design pose…'}</div>}
    {err && <div class="err" role="alert" data-testid="new-error">{err}</div>}
  </Modal>;
}

/** Import from STEP where this engine cannot read STEP files: what to do instead. (With OpenCascade the card opens the
 *  Import STEP wizard, components/StepImport.tsx.) */
function StepDialog(p: { onClose: () => void; onHardpoints: () => void }) {
  return <Modal title="Import from STEP" onClose={p.onClose} testid="step-dialog"
    footer={<><button class="btn" onClick={p.onClose}>Close</button>
      <button class="btn primary" data-testid="step-to-hardpoints" onClick={p.onHardpoints}>New car from hardpoints</button></>}>
    <div role="alert" data-testid="step-unavailable"><b>STEP import is not available in this installation.</b> Reading
      STEP files needs OpenCascade (the suspkin[cad] extra), which this engine does not have.</div>
    <div class="muted">suspkin does not need CAD to work: the kinematics, checks and simulation all run from the
      hardpoints. Take the pickup point coordinates from your CAD model into a front and a rear hardpoint file (or
      start from the template and edit its points in the app), then use New car from hardpoints.</div>
  </Modal>;
}

function Card(p: { icon: string; title: string; text: string; onClick: () => void; testid: string; note?: string; busy?: boolean }) {
  const booting = useStore((s) => s.booting);
  return <button class="scard" data-testid={p.testid} onClick={p.onClick} disabled={p.busy || booting}>
    <Icon name={p.icon} size={24} stroke={1.5} />
    <span class="t">{p.title}</span>
    <span class="d">{p.text}</span>
    {p.note && <span class="n">{p.note}</span>}
  </button>;
}

const when = (iso: string) => { const d = new Date(iso); return isNaN(+d) ? '' : d.toLocaleString(undefined, { dateStyle: 'medium', timeStyle: 'short' }); };

export function StartScreen() {
  const shown = useStartShown();
  const has = useStore((s) => !!s.model);
  const ex = useStore((s) => s.examples);
  const exErr = useStore((s) => s.examplesError);
  const avail = useStore((s) => s.cadAvailable);
  const booting = useStore((s) => s.booting);
  const start = useStore((s) => s.start);
  const rows = useRecent(shown);
  const [exists, setExists] = useState<Record<string, boolean> | null>(null);
  const [existsErr, setExistsErr] = useState('');
  const [sub, setSub] = useState<null | 'new' | 'step'>(null);
  const [busy, setBusy] = useState('');
  const [err, setErr] = useState('');
  const root = useRef<HTMLDivElement>(null);
  const key = rows.map((r) => r.path).join('\n');
  useEffect(() => {
    if (!shown || booting) return;                    // nothing is asked of an engine that is still starting
    void refreshCadAvailable();
    setExistsErr('');
    checkExisting(rows).then(setExists).catch((e) => { setExists(null); setExistsErr(`Could not check which files still exist: ${e.message}`); });
  }, [shown, key, booting]);
  // the first card takes the keyboard focus as soon as it can be pressed (it is disabled while the engine starts)
  useEffect(() => { if (shown && !booting) root.current?.querySelector<HTMLElement>('.scard')?.focus(); }, [shown, booting]);
  if (!shown) return null;
  const act = async (what: string, fn: () => Promise<unknown>) => {
    setBusy(what); setErr('');
    try { await fn(); } catch (e: any) { setErr(e.message || String(e)); } finally { setBusy(''); }
  };
  const openRecent = (r: RecentProject) => act(r.path, async () => {
    if (exists && exists[r.path] === false) throw new Error(`${r.path} was moved or deleted. Remove it from the list, or open the project from its new place.`);
    await openCar(r.front && r.rear ? { front: r.front, rear: r.rear } : { path: r.path });
  });
  // while the engine starts this is the waiting screen: it becomes the start screen (and takes its test id) only when
  // the engine has said no car is open; a car that is reopened replaces it instead
  return <div class="startscreen" ref={root} role="region" aria-label="Start" data-testid={start ? 'start-screen' : 'boot-screen'}
    onKeyDown={(e) => { if (e.key === 'Escape' && has && !sub) store.set({ start: false }); }}>
    <div class="sinner">
      <header class="shead">
        <div>
          <h1>suspkin</h1>
          <p class="muted">Suspension kinematics, setup checks and vehicle dynamics for your own car, from its hardpoints.</p>
        </div>
        <div class="sside">
          <button class="btn" data-testid="start-tour" disabled={booting || !!busy} onClick={() => act('tour', startTour)}><Icon name="compass" size={15} />Take the tour</button>
          {has && <button class="btn" data-testid="start-close" onClick={() => store.set({ start: false })}>Back to the car</button>}
        </div>
      </header>

      <div class="scards">
        <Card icon="file-plus" title="New car from hardpoints" testid="card-new"
          text="Your front and rear hardpoint files, or a copy of the template to edit." onClick={() => setSub('new')} />
        <Card icon="folder-open" title="Open project" testid="card-open" busy={busy === 'open'}
          text="A suspkin project file (.yaml) you saved before." onClick={() => act('open', openProjectDialog)} />
        <Card icon="file-import" title="Import from STEP" testid="card-step"
          text="Your assembly's hardpoints are found in its geometry; you confirm them, and the CAD parts move with their bodies."
          note={avail === false ? 'Not available in this installation' : undefined} onClick={() => { if (avail === false) setSub('step'); else openStepImport(); }} />
        <Card icon="table-plus" title="New hardpoint workbook" testid="card-wb-new"
          text="An Excel workbook for your car's layout: a picture of every hardpoint, where to measure it, and live checks."
          onClick={() => void import('../workbook').then((m) => m.wb.set({ newOpen: true }))} />
        <Card icon="table-import" title="Import hardpoint workbook" testid="card-wb-import"
          text="A filled hardpoint workbook (or the team's old sheet): checked point by point, then saved as a project."
          onClick={() => void import('../workbook').then((m) => m.wbApi.open())} />
        <Card icon="forms" title="New car, step by step" testid="card-guided"
          text="Type the hardpoints in one at a time, in your own CAD frame, with a drawing of each point. Skip what is not designed yet; stop and go on later."
          onClick={() => void import('../guided').then((m) => m.guidedApi.open())} />
      </div>
      {err && <div class="err" role="alert" data-testid="start-error">{err}</div>}
      <RecoveryCards disabled={booting || !!busy} />
      {booting && <div class="sboot" role="status" data-testid="start-booting"><span class="spin" aria-hidden="true" />Starting the engine. The buttons wake up in a moment.</div>}
      {busy && busy !== 'open' && <div class="muted" role="status">{busy === 'tour' ? 'Opening the example for the tour…' : 'Opening and solving the design pose…'}</div>}

      <div class="scols">
        <section class="spanel" aria-labelledby="recent-h" data-testid="recent-projects">
          <div class="phead" id="recent-h"><span class="hl"><Icon name="history" size={15} />Recent projects</span></div>
          {existsErr && <div class="err small pad">{existsErr}</div>}
          {rows.length ? <ul class="rlist">{rows.map((r) => {
            const gone = exists ? exists[r.path] === false : false;
            return <li class={gone ? 'gone' : ''}>
              <button class="ropen" data-testid="recent-project" title={r.path} disabled={!!busy || booting} aria-describedby={gone ? `gone-${encodeURIComponent(r.path)}` : undefined}
                onClick={() => openRecent(r)}>
                <span class="rname">{r.name}</span>
                <span class="rpath">{r.front && r.rear ? `${r.front} and ${r.rear}` : r.path}</span>
              </button>
              <span class="rmeta">{gone ? <span class="rgone" id={`gone-${encodeURIComponent(r.path)}`} data-testid="recent-missing"><Icon name="alert-triangle" size={14} class="sev-warning" />File not found</span> : when(r.time)}</span>
              <button class="iconbtn" aria-label={`Remove ${r.name} from the list`} title="Remove from the list" data-testid="recent-remove"
                onClick={() => recentProjects.remove(r.path)}><Icon name="x" size={14} /></button>
            </li>;
          })}</ul>
            : <div class="muted pad" data-testid="recent-empty">Projects you open or create are listed here, newest first.</div>}
        </section>

        <section class="spanel examples" aria-labelledby="ex-h" data-testid="examples">
          <div class="phead" id="ex-h">Examples to explore</div>
          <div class="pad muted small">Ready-made cars to try the app on. Your car does not need to resemble them:
            any double wishbone or other supported linkage opens from its own hardpoint files.</div>
          {exErr && <div class="err small pad" role="alert" data-testid="examples-error">{exErr}</div>}
          <div class="exlist">{Object.entries(ex).map(([k, v]) =>
            <button class="btn" disabled={!!busy || booting} data-testid={`example-${k}`} onClick={() => act(k, () => openCar({ example: k }))}>{v.name}</button>)}
            {!exErr && !Object.keys(ex).length && <span class="muted small">No examples found.</span>}</div>
        </section>
      </div>

      <section class="sdo" aria-label="What you can do">
        <div class="sdo-h">What you can do</div>
        <div class="sdo-items">
          <div><Icon name="arrows-vertical" size={18} /><span><b>Kinematics</b> Move each corner through bump, roll and steer; camber, toe, roll centre and motion ratio update live.</span></div>
          <div><Icon name="list-check" size={18} /><span><b>Checks</b> Check the setup against Formula Student, club race or road limits, with the reason and a remedy for each finding.</span></div>
          <div><Icon name="route" size={18} /><span><b>Simulation</b> Run skidpad, acceleration, autocross and track events with the car, and compare the runs.</span></div>
        </div>
      </section>
    </div>
    {sub === 'new' && <NewCarDialog onClose={() => setSub(null)} />}
    {sub === 'step' && <StepDialog onClose={() => setSub(null)} onHardpoints={() => setSub('new')} />}
  </div>;
}
