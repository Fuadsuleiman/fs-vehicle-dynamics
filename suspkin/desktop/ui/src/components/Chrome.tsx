import { useEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { kin } from '../kin';
import { lab } from '../lab/lab';
import { editLabel, persist, store, useStore, fmt, type State } from '../store';
import { NAV_HELP, NAV_LABELS, type NavPreset } from '../viewport/nav';
import { viewApi } from './ViewportPanel';
import { SimRibbon } from './SimRibbon';
import { visuals } from '../visuals';
import { runTour } from './Tour';
import { palette } from './Palette';
import { confirmDiscard, files, openPath, save, saveAs, useFiles } from '../files';
import { openStepImport } from './StepImport';

function RB(p: { icon: string; label: string; onClick?: () => void; pressed?: boolean; disabled?: boolean; cls?: string; title?: string; testid?: string }) {
  return <button class="rb" aria-pressed={p.pressed} onClick={p.onClick} disabled={p.disabled}
    title={p.title} data-testid={p.testid}>
    <Icon name={p.icon} size={24} stroke={1.5} class={p.cls} />
    <span>{p.label}</span>
  </button>;
}

function Group(p: { cap: string; children: any }) {
  return <div class="rgroup" role="group" aria-label={p.cap}><div class="items">{p.children}</div><div class="cap">{p.cap}</div></div>;
}

export function TitleBar() {
  const model = useStore((s) => s.model);
  const undo = useStore((s) => s.undo.length);
  const redo = useStore((s) => s.redo.length);
  // what the next step would undo or redo, for the tooltips
  const undoWhat = useStore((s) => editLabel(s.undo[s.undo.length - 1]));
  const redoWhat = useStore((s) => editLabel(s.redo[s.redo.length - 1]));
  const dirty = useFiles((f) => f.dirty.any);
  const update = useStore((s) => s.update);
  return <div class="titlebar">
    <svg width="16" height="16" viewBox="0 0 16 16" aria-hidden="true"><rect x="1" y="1" width="14" height="14" rx="2" fill="var(--icon)" /><path d="M4 11.5L8 4.5L12 11.5" fill="none" stroke="var(--surface)" stroke-width="1.5" /><circle cx="8" cy="4.5" r="1.6" fill="#E07B00" /></svg>
    <div class="qa">
      <button class="iconbtn" aria-label="Open a car" title="Open a car" onClick={() => store.set({ openDialog: true })}><Icon name="folder-open" size={15} /></button>
      <button class="iconbtn" aria-label="Save (Ctrl+S)" title="Save (Ctrl+S)" disabled={!model} onClick={() => void save()} data-testid="qa-save"><Icon name="device-floppy" size={15} /></button>
      <button class="iconbtn" aria-label="Undo (Ctrl+Z)" title={undo ? `Undo ${undoWhat} (Ctrl+Z)` : 'Undo (Ctrl+Z)'} disabled={!undo} onClick={() => kin.undo()} data-testid="undo"><Icon name="arrow-back-up" size={15} /></button>
      <button class="iconbtn" aria-label="Redo (Ctrl+Y)" title={redo ? `Redo ${redoWhat} (Ctrl+Y)` : 'Redo (Ctrl+Y)'} disabled={!redo} onClick={() => kin.redo()} data-testid="redo"><Icon name="arrow-forward-up" size={15} /></button>
    </div>
    <span class="title" data-testid="window-title" title={dirty ? 'Unsaved changes' : ''}>{model ? `${model.name}${dirty ? '*' : ''} - suspkin` : 'suspkin'}</span>
    <span class="right"><button class="findbtn" title="Find a number, a panel or a command (Ctrl+K)" data-testid="find-anything" onClick={() => palette.open()}>
      <Icon name="search" size={14} /><span>Find anything</span><kbd>Ctrl K</kbd></button>
      {update?.checked && update.newer && <button class="updbtn" data-testid="update-note" title={`suspkin ${update.latest} is released. You have ${update.current}.`}
        onClick={() => store.set({ aboutDialog: true })}><Icon name="download" size={14} /><span>Version {update.latest}</span></button>}
      <button class="iconbtn" aria-label="Guided tour (F1)" title="Guided tour (F1)" data-testid="help-tour" onClick={runTour}><Icon name="help-circle" size={15} /></button></span>
  </div>;
}

const TABS: { id: State['tab']; label: string }[] = [{ id: 'kinematics', label: 'Kinematics' }, { id: 'checks', label: 'Checks' }, { id: 'lab', label: 'Setup lab' }, { id: 'laptime', label: 'Lap time' }, { id: 'simulation', label: 'Simulation' }, { id: 'view', label: 'View' }];

/** ``covered``: the start screen is over the ribbon (the tab strip stays usable; a tab closes the start screen). */
export function Ribbon(p: { covered?: boolean } = {}) {
  const s = useStore((x) => x);
  const has = !!s.model;
  const counts = s.report?.counts;
  const passed = s.report ? s.report.passed : null;     // from the engine: evaluated minus errors minus warnings
  const setTheme = (t: State['theme']) => { store.set({ theme: t }); persist('theme', t); };
  return <>
    <div class="tabs" role="tablist" aria-label="Ribbon">
      <button role="tab" class="file" aria-selected={false} aria-haspopup="menu" data-testid="file-menu" onClick={() => files.set({ menu: !files.get().menu })}>File</button>
      {TABS.map((t) => <button role="tab" aria-selected={(s.tab === t.id)} onClick={() => store.set({ tab: t.id, start: false })} data-testid={`tab-${t.id}`}>{t.label}</button>)}
    </div>
    <div class="ribbon" inert={p.covered} aria-hidden={p.covered || undefined}>
      {s.tab === 'kinematics' && <>
        <Group cap="Model">
          <RB icon="folder-open" label="Open car" onClick={() => store.set({ openDialog: true })} />
          <RB icon="file-import" label="Import STEP" testid="rb-import-step" disabled={s.cadAvailable === false}
            title={s.cadAvailable === false ? 'STEP import needs OpenCascade (the suspkin[cad] extra)' : 'Import a car from a STEP assembly: the hardpoints are found in its geometry'}
            onClick={() => openStepImport()} />
          <RB icon="list-check" label="Check setup" disabled={!has} onClick={() => { store.set({ tab: 'checks' }); void kin.check(); }} />
          <RB icon="box-multiple" label={s.cadLoading ? 'Loading CAD' : 'CAD parts'} disabled={!has || s.cadLoading} pressed={!!s.cad && s.showCad}
            title={s.cad ? 'Show or hide the CAD parts' : 'Load the CAD parts of a STEP file'} testid="cad-parts"
            onClick={() => { if (s.cad) store.set({ showCad: !s.showCad }); else store.set({ openDialog: true }); }} />
        </Group>
        <Group cap="Motion">
          <RB icon="arrows-vertical" label="Bump" cls="motion" pressed={s.motion === 'bump'} disabled={!has} onClick={() => { if (s.roll) kin.setRoll(0, false); store.set({ motion: 'bump' }); }} testid="motion-bump" />
          <RB icon="rotate-clockwise" label="Roll" cls="motion" pressed={s.motion === 'roll'} disabled={!has} onClick={() => store.set({ motion: 'roll' })} testid="motion-roll" />
          <RB icon="steering-wheel" label="Steer" cls="motion" pressed={s.motion === 'steer'} disabled={!has || !s.model?.axles.front.has_rack} onClick={() => store.set({ motion: 'steer' })} testid="motion-steer" />
          <RB icon={s.playing ? 'player-pause' : 'player-play'} label={s.playing ? 'Stop' : 'Play'} cls="run" disabled={!has} onClick={() => kin.play()} />
        </Group>
        <Group cap="View">
          <RB icon="maximize" label="Fit" disabled={!has} onClick={() => viewApi.view('fit')} title="Fit (F)" />
          <RB icon="cube" label="Isometric" disabled={!has} onClick={() => viewApi.view('iso')} />
          <RB icon="perspective" label={s.ortho ? 'Orthographic' : 'Perspective'} pressed={s.ortho} onClick={() => { store.set({ ortho: !s.ortho }); persist('ortho', !s.ortho); }} testid="projection" />
        </Group>
        <Group cap="Setup">
          <RB icon="tool" label="Alignment" pressed={s.bottom === 'alignment'} disabled={!has} testid="rb-alignment" onClick={() => store.set({ bottom: 'alignment' })}
            title="Camber, toe, caster and ride height per corner, and the shims and rod turns that set them" />
          <RB icon="forms" label="Car data" disabled={!has} testid="rb-cardata" onClick={() => store.set({ carData: {} })}
            title="Spring rates, damper stroke, bump stops, mass, CG, brake bias and the brake and drive layout" />
          <RB icon="clipboard-list" label="Setup sheet" disabled={!has} testid="rb-setupsheet" onClick={() => store.set({ setupSheetDialog: true })}
            title="A garage setup sheet of a named setup (PDF and xlsx)" />
        </Group>
        <Group cap="Analysis">
          <RB icon="layout-columns" label="2D views" pressed={s.views2d} disabled={!has} testid="rb-2d" onClick={() => { store.set({ views2d: !s.views2d }); persist('views2d', !s.views2d); }} />
          <RB icon="ruler-2" label="Clearance" pressed={s.bottom === 'clearance'} disabled={!has} testid="rb-clearance" onClick={() => store.set({ bottom: 'clearance' })} />
          <RB icon="weight" label="Forces" pressed={s.colourBy === 'force'} disabled={!has} testid="rb-forces" onClick={() => { store.set({ bottom: 'forces' }); visuals.setColourBy(s.colourBy === 'force' ? 'family' : 'force'); }} />
          <RB icon="ruler-measure" label="Measure" pressed={!!s.measureMode} disabled={!has} testid="rb-measure" onClick={() => { store.set({ bottom: 'measure' }); visuals.setMeasureMode(s.measureMode ? null : 'p2p'); }} />
          <RB icon="scissors" label="Section" pressed={s.section.on} disabled={!has} testid="rb-section" onClick={() => visuals.setSection(!s.section.on)} />
        </Group>
        <Group cap="Results">
          <RB icon="chart-line" label="Curves" pressed={s.bottom === 'curves'} onClick={() => store.set({ bottom: 'curves' })} />
          <RB icon="list-check" label={`Findings${counts ? ` (${counts.critical + counts.warning})` : ''}`} pressed={s.bottom === 'checks'} onClick={() => store.set({ bottom: 'checks' })} />
        </Group>
      </>}
      {s.tab === 'checks' && <>
        <Group cap="Run"><RB icon="refresh" label={s.checking ? 'Running' : 'Run checks'} cls="run" disabled={!has || s.checking} onClick={() => kin.check()} testid="run-checks" /></Group>
        <Group cap="Limits">
          <div class="rcol"><label>Limits
            <select value={s.preset} data-testid="preset" onChange={(e) => { const v = (e.target as HTMLSelectElement).value as State['preset']; store.set({ preset: v, report: null }); persist('preset', v); }}>
              <option value="fs">Formula Student</option><option value="club_race">Club race</option><option value="road">Road</option>
            </select></label></div>
        </Group>
        <Group cap="Show">
          <RB icon="circle-x" label={counts ? `${counts.critical} errors` : 'Errors'} cls="sev-critical" pressed={s.sevFilter.critical} onClick={() => store.set({ sevFilter: { ...s.sevFilter, critical: !s.sevFilter.critical } })} />
          <RB icon="alert-triangle" label={counts ? `${counts.warning} warnings` : 'Warnings'} cls="sev-warning" pressed={s.sevFilter.warning} onClick={() => store.set({ sevFilter: { ...s.sevFilter, warning: !s.sevFilter.warning } })} />
          <RB icon="circle-check" label={passed !== null ? `${passed} passed` : 'Passed'} cls="sev-ok" disabled testid="passed" />
        </Group>
      </>}
      {s.tab === 'lab' && <>
        <Group cap="Setups">
          <RB icon="refresh" label="Reload car" disabled={!has} onClick={() => void lab.load()} title="Take the car and its Simulation setup again as the baseline" />
          <RB icon="switch-horizontal" label="Copy A to B" disabled={!has} onClick={() => lab.copy('a', 'b')} />
          <RB icon="forms" label="Car data" disabled={!has} onClick={() => store.set({ carData: {} })} />
        </Group>
        <Group cap="Go on">
          <RB icon="route" label="Simulation" disabled={!has} onClick={() => store.set({ tab: 'simulation' })} title="Run a setup on a track or a rig" />
          <RB icon="calculator" label="Car numbers" disabled={!has} onClick={() => store.set({ tab: 'kinematics', bottom: 'numbers' })} />
        </Group>
      </>}
      {s.tab === 'laptime' && <>
        <Group cap="Go on">
          <RB icon="adjustments" label="Setup lab" disabled={!has} onClick={() => store.set({ tab: 'lab' })} title="Change the setup and see the car answer" />
          <RB icon="route" label="Simulation" disabled={!has} onClick={() => store.set({ tab: 'simulation' })} title="Drive the event with the driver model and replay it" />
          <RB icon="forms" label="Car data" disabled={!has} onClick={() => store.set({ carData: {} })} />
        </Group>
      </>}
      {s.tab === 'simulation' && <SimRibbon RB={RB} Group={Group} />}
      {s.tab === 'view' && <>
        <Group cap="Theme">
          <RB icon="sun" label="Light" pressed={s.theme === 'light'} onClick={() => setTheme('light')} testid="theme-light" />
          <RB icon="moon" label="Dark" pressed={s.theme === 'dark'} onClick={() => setTheme('dark')} testid="theme-dark" />
          <RB icon="device-desktop" label="Follow system" pressed={s.theme === 'system'} onClick={() => setTheme('system')} testid="theme-system" />
        </Group>
        <Group cap="Mouse">
          <div class="rcol"><label>Navigation
            <select value={s.nav} data-testid="nav-preset" onChange={(e) => { const v = (e.target as HTMLSelectElement).value as NavPreset; store.set({ nav: v }); persist('nav', v); }}>
              {(Object.keys(NAV_LABELS) as NavPreset[]).map((k) => <option value={k}>{NAV_LABELS[k]}</option>)}
            </select></label>
            <span class="muted" style={{ maxWidth: '300px', whiteSpace: 'normal', fontSize: '11.5px' }}>{NAV_HELP[s.nav]}</span></div>
        </Group>
        <Group cap="Views">
          <RB icon="maximize" label="Fit" onClick={() => viewApi.view('fit')} />
          <RB icon="cube" label="Isometric" onClick={() => viewApi.view('iso')} />
          <RB icon="perspective" label={s.ortho ? 'Orthographic' : 'Perspective'} pressed={s.ortho} onClick={() => { store.set({ ortho: !s.ortho }); persist('ortho', !s.ortho); }} />
          <RB icon="layout-columns" label="2D views" pressed={s.views2d} disabled={!has} onClick={() => { store.set({ views2d: !s.views2d }); persist('views2d', !s.views2d); }} />
          <RB icon="scissors" label="Section" pressed={s.section.on} disabled={!has} testid="view-section" onClick={() => visuals.setSection(!s.section.on)} />
        </Group>
        <Group cap="Export">
          <RB icon="video" label="Bump video" disabled={!has || (!!s.recording && s.recording !== 'bump')} pressed={s.recording === 'bump'} testid="rec-bump" onClick={() => visuals.record('bump')} />
          <RB icon="video" label="Roll video" disabled={!has || (!!s.recording && s.recording !== 'roll')} pressed={s.recording === 'roll'} testid="rec-roll" onClick={() => visuals.record('roll')} />
          <RB icon="video" label="Steer video" disabled={!has || !s.model?.axles.front.has_rack || (!!s.recording && s.recording !== 'steer')} pressed={s.recording === 'steer'} testid="rec-steer" onClick={() => visuals.record('steer')} />
          <RB icon={s.recording === 'animation' ? 'player-stop' : 'player-record'} label={s.recording === 'animation' ? 'Stop recording' : 'Record view'} disabled={!has || (!!s.recording && s.recording !== 'animation')} pressed={s.recording === 'animation'} testid="rec-anim" onClick={() => visuals.record('animation')} />
          <RB icon="camera" label="PNG at 2x" disabled={!has || !!s.recording} testid="snapshot" onClick={() => visuals.snapshot()} />
        </Group>
      </>}
    </div>
  </>;
}

export function StatusBar() {
  const msg = useStore((s) => s.message);
  const prog = useStore((s) => s.progress);
  const last = useStore((s) => s.lastSolve);
  const preset = useStore((s) => s.preset);
  const model = useStore((s) => s.model) as any;
  const res = last?.residual;
  return <div class="statusbar" data-testid="statusbar">
    <span class="msg">{prog ? `${prog.task} (${Math.round(prog.fraction * 100)} %)` : msg}{prog && <progress max="1" value={String(prog.fraction)} />}</span>
    <span class="it num" data-testid="residual" title={last ? `Last exact solve: ${last.corner}` : ''}>Residual {res === null || res === undefined ? '-' : res === 0 ? '0' : res.toExponential(1)} mm</span>
    <span class="it num" data-testid="cond">Condition {fmt(last?.cond ?? null, 1)}</span>
    <span class="it">ISO 8855</span>
    <span class="it">mm, N, deg</span>
    <span class="it" data-testid="preset-label">{model?.presets?.[preset]?.label ?? preset} limits</span>
  </div>;
}

export function OpenDialog() {
  const open = useStore((s) => s.openDialog);
  const ex = useStore((s) => s.examples);
  const has = useStore((s) => !!s.model);
  const start = useStore((s) => s.start);
  const closable = has || start;
  const [path, setPath] = useState('');
  const [front, setFront] = useState('');
  const [rear, setRear] = useState('');
  const [err, setErr] = useState('');
  const [step, setStep] = useState('');
  const [frame, setFrame] = useState('');
  const [busy, setBusy] = useState(false);
  if (!open) return null;
  const go = async (req: any) => {
    if (has && !(await confirmDiscard('Open another car'))) return;
    setBusy(true); setErr('');
    try { await kin.open(req); } catch (e: any) { setErr(e.message); } finally { setBusy(false); }
  };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget && closable) store.set({ openDialog: false }); }}>
    <div class="dialog" role="dialog" aria-label="Open a car" onKeyDown={(e) => { if (e.key === 'Escape' && closable) store.set({ openDialog: false }); }}>
      <div class="phead">Open a car{closable && <button class="iconbtn" aria-label="Close" onClick={() => store.set({ openDialog: false })}><Icon name="x" size={14} /></button>}</div>
      <div class="body">
        <div class="ex">{Object.entries(ex).map(([k, v]) => <button class="btn" disabled={busy} data-testid={`example-${k}`} onClick={() => go({ example: k })}>{v.name}</button>)}</div>
        <label>Project file<input class="field" value={path} placeholder="/path/to/project.yaml" onInput={(e) => setPath((e.target as HTMLInputElement).value)} /></label>
        <div class="row" style={{ padding: 0, border: 0 }}><button class="btn" disabled={busy || !path} onClick={() => go({ path })}>Open project</button></div>
        <label>Front hardpoints<input class="field" value={front} placeholder="front.yaml" onInput={(e) => setFront((e.target as HTMLInputElement).value)} /></label>
        <label>Rear hardpoints<input class="field" value={rear} placeholder="rear.yaml" onInput={(e) => setRear((e.target as HTMLInputElement).value)} /></label>
        <div class="row" style={{ padding: 0, border: 0 }}><button class="btn" disabled={busy || !front || !rear} onClick={() => go({ front, rear })}>Open pair</button></div>
        {has && <>
          <label>CAD parts (STEP)<input class="field" value={step} placeholder="/path/to/assembly.step" data-testid="cad-step" onInput={(e) => setStep((e.target as HTMLInputElement).value)} /></label>
          <label>STEP frame<select value={frame} onChange={(e) => setFrame((e.target as HTMLSelectElement).value)}>
            <option value="">ISO 8855 (x forward, y left, z up)</option><option value="Z_FORWARD_Y_UP">z forward, y up, x left</option>
            <option value="SAE">SAE (x forward, y right, z down)</option></select></label>
          <div class="row" style={{ padding: 0, border: 0 }}><button class="btn" disabled={busy || !step} data-testid="cad-load"
            onClick={() => { store.set({ openDialog: false }); void visuals.loadCad(step, frame || undefined); }}>Load CAD parts</button></div>
        </>}
        {busy && <div class="muted">Opening and solving the design pose…</div>}
        {err && <div class="err">{err}</div>}
      </div>
    </div>
  </div>;
}

/** The File menu: open, the hardpoint workbook (new, import), save, save as, compare, report, recent files. */
export function FileMenu() {
  const open = useFiles((f) => f.menu);
  const recent = useFiles((f) => f.recent) ?? [];
  const has = useStore((s) => !!s.model);
  const ref = useRef<HTMLDivElement>(null);
  useEffect(() => {
    if (!open) return;
    const back = document.activeElement as HTMLElement | null;
    ref.current?.querySelector<HTMLElement>('[role="menuitem"]:not(:disabled)')?.focus();
    return () => { if (back && document.contains(back) && !document.querySelector('[role="dialog"]')) back.focus(); };
  }, [open]);
  if (!open) return null;
  const close = () => files.set({ menu: false });
  // Escape closes; the arrow keys, Home and End move between the items
  const onKey = (e: KeyboardEvent) => {
    if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); close(); return; }
    const it = [...(ref.current?.querySelectorAll<HTMLElement>('[role="menuitem"]:not(:disabled)') ?? [])];
    const i = it.indexOf(document.activeElement as HTMLElement);
    const n = e.key === 'ArrowDown' ? (i + 1) % it.length : e.key === 'ArrowUp' ? (i - 1 + it.length) % it.length
      : e.key === 'Home' ? 0 : e.key === 'End' ? it.length - 1 : -1;
    if (n >= 0 && it.length) { e.preventDefault(); it[n].focus(); }
  };
  const item = (icon: string, label: string, keys: string, fn: () => void, testid: string, disabled = false) =>
    <button role="menuitem" class="mitem" disabled={disabled} data-testid={testid} onClick={() => { close(); fn(); }}>
      <Icon name={icon} size={16} /><span>{label}</span><span class="keys">{keys}</span></button>;
  return <div class="menuback" onClick={(e) => { if (e.target === e.currentTarget) close(); }}>
    <div class="filemenu" role="menu" aria-label="File" ref={ref} onKeyDown={onKey}>
      {item('home', 'Start screen', '', () => store.set({ start: true, openDialog: false }), 'fm-start')}
      {item('folder-open', 'Open car…', '', () => store.set({ openDialog: true }), 'fm-open')}
      {item('forms', 'New car, step by step…', '', () => void import('../guided').then((m) => m.guidedApi.open()), 'fm-guided')}
      {item('table-plus', 'New hardpoint workbook…', '', () => void import('../workbook').then((m) => m.wb.set({ newOpen: true })), 'fm-wb-new')}
      {item('table-import', 'Import hardpoint workbook…', '', () => void import('../workbook').then((m) => m.wbApi.open()), 'fm-wb-import')}
      {item('device-floppy', 'Save', 'Ctrl+S', () => void save(), 'fm-save', !has)}
      {item('device-floppy', 'Save as…', 'Ctrl+Shift+S', () => void saveAs(), 'fm-saveas', !has)}
      <div class="msep" />
      {item('git-compare', 'Compare with…', '', () => store.set({ compareDialog: true }), 'fm-compare', !has)}
      {item('report-analytics', 'Export report…', '', () => store.set({ reportDialog: true }), 'fm-report', !has)}
      <div class="msep" />
      <div class="mhead"><Icon name="history" size={14} />Recent files</div>
      {recent.length ? recent.map((r) => <button role="menuitem" class="mitem recent" title={r.path} data-testid="fm-recent"
        onClick={async () => { close(); if (r.kind === 'setup') { if (await confirmDiscard('Load another simulation setup')) { const m = await import('./../sim/simapi'); await m.simApi.loadSetup({ path: r.path }); } } else void openPath(r.path); }}>
        <span class="rname">{r.name}</span><span class="rpath">{r.path}</span></button>)
        : <div class="muted mempty">Nothing yet: files you open or save are listed here.</div>}
      <div class="msep" />
      <div class="mhead"><Icon name="help-circle" size={14} />Help</div>
      {item('compass', 'Guided tour', 'F1', runTour, 'fm-tour')}
      {item('keyboard', 'Keys', '', () => store.set({ keysDialog: true }), 'fm-keys')}
      {item('bug', 'Report a problem…', '', () => store.set({ problemDialog: true }), 'fm-problem')}
      {item('info-circle', 'About suspkin', '', () => store.set({ aboutDialog: true }), 'fm-about')}
    </div>
  </div>;
}

/** The path field the browser uses where the desktop app shows its native file dialog. */
export function PathDialog() {
  const d = useFiles((f) => f.pathDialog);
  const [v, setV] = useState('');
  const [shown, setShown] = useState<any>(null);
  if (!d) return null;
  if (shown !== d) { setShown(d); setV(d.value); }
  const done = (p: string | null) => { files.set({ pathDialog: null }); d.resolve(p); };
  return <div class="backdrop" onClick={(e) => { if (e.target === e.currentTarget) done(null); }}>
    <div class="dialog" role="dialog" aria-label={d.title}>
      <div class="phead">{d.title}<button class="iconbtn" aria-label="Close" onClick={() => done(null)}><Icon name="x" size={14} /></button></div>
      <div class="body">
        <label>{d.label}<input class="field" value={v} data-testid="path-field" autoFocus
          onInput={(e) => setV((e.target as HTMLInputElement).value)} onKeyDown={(e) => { if (e.key === 'Enter' && v) done(v); }} /></label>
        <div class="muted small">A full path on this computer. The bundled examples are never overwritten.</div>
      </div>
      <div class="row"><button class="btn" onClick={() => done(null)}>Cancel</button>
        <button class="btn primary" disabled={!v} data-testid="path-ok" onClick={() => done(v)}>{d.action}</button></div>
    </div>
  </div>;
}
