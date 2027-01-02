// "Find anything" (Ctrl+K): every place and command of the app in one list that filters as you type. The words a
// user thinks in ("roll stiffness", "turning circle", "buckling") lead to the panel that holds the number.
import { useEffect, useMemo, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { kin } from '../kin';
import { persist, store, useStore, type State } from '../store';
import { files, save, saveAs } from '../files';
import { sim, simApi } from '../sim/simapi';
import { runTour } from './Tour';

export const palette = { open: () => {}, close: () => {} };

type Cmd = { label: string; group: string; icon: string; words?: string; keys?: string; needsCar?: boolean; when?: () => boolean; run: () => void };

const go = (tab: State['tab'], more: Partial<State> = {}) => () => store.set({ tab, start: false, ...more });
const panel = (bottom: State['bottom'], more: Partial<State> = {}) => go('kinematics', { bottom, ...more });
const theme = (t: State['theme']) => () => { store.set({ theme: t }); persist('theme', t); };
const inSim = (fn: () => void) => () => { store.set({ tab: 'simulation', start: false }); fn(); };

/** Every command, in the order shown before anything is typed. */
export function commands(): Cmd[] {
  return [
    { label: 'Car numbers', group: 'Kinematics', icon: 'calculator', needsCar: true, run: panel('numbers'),
      words: 'roll stiffness ride rate wheel rate frequency roll gradient roll centre center anti dive squat lock turning circle radius wheelbase track motion ratio installation camber gain scrub trail caster kingpin every value' },
    { label: 'Steering', group: 'Kinematics', icon: 'steering-wheel', needsCar: true, run: panel('steering'),
      words: 'ackermann rack travel lock turning circle radius tie rod steering arm c factor toe steer angle inner outer wheel' },
    { label: 'What moves this', group: 'Kinematics', icon: 'target-arrow', needsCar: true, run: panel('moves'),
      words: 'sensitivity which hardpoint point changes move target roll centre camber gain bump steer anti dive hit a value' },
    { label: 'Curves', group: 'Kinematics', icon: 'chart-line', needsCar: true, run: panel('curves'), words: 'plots camber toe bump steer curve travel graph' },
    { label: 'Alignment', group: 'Kinematics', icon: 'adjustments', needsCar: true, run: panel('alignment'), words: 'camber toe caster shims setup sheet ride height corner weights' },
    { label: 'Forces in the links', group: 'Kinematics', icon: 'arrows-vertical', needsCar: true, run: panel('forces', { strengthView: false }), words: 'member loads wishbone pushrod tie rod tension compression load case' },
    { label: 'Safety factors', group: 'Kinematics', icon: 'weight', needsCar: true, run: panel('forces', { strengthView: true }), words: 'buckling yield strength tube wall diameter material euler johnson link stress' },
    { label: 'Clearance', group: 'Kinematics', icon: 'ruler-measure', needsCar: true, run: panel('clearance'), words: 'collision gap wheel rim upright interference' },
    { label: 'Ground clearance', group: 'Kinematics', icon: 'ruler-2', needsCar: true, run: panel('ground'), words: 'ride height floor rules 30 mm bottoming' },
    { label: 'Measurements', group: 'Kinematics', icon: 'ruler-measure', needsCar: true, run: panel('measure'), words: 'distance angle between points measure' },
    { label: 'Kinematics', group: 'Go to', icon: 'vector-triangle', run: go('kinematics'), words: '3d model hardpoints bump roll steer' },
    { label: 'Checks', group: 'Go to', icon: 'list-check', needsCar: true, run: go('checks'), words: 'findings rules warnings errors design review formula student' },
    { label: 'Setup lab', group: 'Go to', icon: 'flask', needsCar: true, run: go('lab'),
      words: 'compare setups side by side arb anti roll bar spring heave third spring balance understeer oversteer yaw moment diagram roll stiffness distribution lateral load transfer bar sizing' },
    { label: 'Lap time', group: 'Go to', icon: 'stopwatch', needsCar: true, run: go('laptime'), words: 'lap simulation ggv points endurance autocross acceleration skidpad event score sensitivity' },
    { label: 'Simulation', group: 'Go to', icon: 'car', needsCar: true, run: go('simulation'), words: 'transient dynamics replay wheel forces tyre load arrows 4 post rig damper' },
    { label: 'View', group: 'Go to', icon: 'eye', run: go('view'), words: 'theme mouse navigation cad show hide' },
    { label: 'Car data', group: 'Car', icon: 'forms', needsCar: true, run: () => store.set({ carData: {} }), words: 'mass weight cg centre of gravity springs tyres brakes rack edit values' },
    { label: 'Open a car', group: 'File', icon: 'folder-open', run: () => store.set({ openDialog: true }), words: 'load example file project' },
    { label: 'Start screen', group: 'File', icon: 'home', run: () => store.set({ start: true, openDialog: false }), words: 'home new import' },
    { label: 'Save', group: 'File', icon: 'device-floppy', keys: 'Ctrl+S', needsCar: true, run: () => void save() },
    { label: 'Save as', group: 'File', icon: 'device-floppy', keys: 'Ctrl+Shift+S', needsCar: true, run: () => void saveAs() },
    { label: 'Compare with another design', group: 'File', icon: 'git-compare', needsCar: true, run: () => store.set({ compareDialog: true }), words: 'diff two cars versions' },
    { label: 'Export report', group: 'File', icon: 'report-analytics', needsCar: true, run: () => store.set({ reportDialog: true }), words: 'pdf html document print' },
    { label: 'New hardpoint workbook', group: 'File', icon: 'table-plus', run: () => void import('../workbook').then((m) => m.wb.set({ newOpen: true })), words: 'excel spreadsheet template' },
    { label: 'Import hardpoint workbook', group: 'File', icon: 'table-import', run: () => void import('../workbook').then((m) => m.wbApi.open()), words: 'excel spreadsheet xlsx' },
    { label: 'Undo', group: 'Edit', icon: 'arrow-back-up', keys: 'Ctrl+Z', when: () => store.get().undo.length > 0, run: () => void kin.undo() },
    { label: 'Redo', group: 'Edit', icon: 'arrow-forward-up', keys: 'Ctrl+Y', when: () => store.get().redo.length > 0, run: () => void kin.redo() },
    { label: 'Run the simulation', group: 'Simulation', icon: 'player-play', needsCar: true, when: () => !sim.get().job, run: inSim(() => void simApi.run()), words: 'start drive' },
    { label: 'Skidpad', group: 'Simulation', icon: 'route', needsCar: true, run: inSim(() => void simApi.track({ kind: 'skidpad' })), words: 'track event figure of eight' },
    { label: 'Acceleration run', group: 'Simulation', icon: 'road', needsCar: true, run: inSim(() => void simApi.track({ kind: 'accel' })), words: 'track event 75 m straight' },
    { label: 'Wheel forces on the replay', group: 'Simulation', icon: 'target-arrow', keys: 'F', needsCar: true, run: inSim(() => sim.set({ forces: !sim.get().forces })), words: 'arrows tyre load grip friction ellipse circle show hide' },
    { label: 'Camera: whole track', group: 'Simulation', icon: 'map', keys: '1', needsCar: true, run: inSim(() => sim.set({ camera: 'track' })) },
    { label: 'Camera: follow the car', group: 'Simulation', icon: 'navigation', keys: '2', needsCar: true, run: inSim(() => sim.set({ camera: 'follow' })) },
    { label: 'Camera: chase', group: 'Simulation', icon: 'video', keys: '3', needsCar: true, run: inSim(() => sim.set({ camera: 'chase' })), words: 'behind onboard' },
    { label: 'Camera: from above', group: 'Simulation', icon: 'drone', keys: '4', needsCar: true, run: inSim(() => sim.set({ camera: 'top' })), words: 'top plan' },
    { label: 'Larger replay view', group: 'Simulation', icon: 'maximize', needsCar: true, run: inSim(() => sim.set({ bigView: !sim.get().bigView })), words: 'maximise maximize hide plots full' },
    { label: 'Light theme', group: 'Appearance', icon: 'sun', run: theme('light'), words: 'colour color bright' },
    { label: 'Dark theme', group: 'Appearance', icon: 'moon', run: theme('dark'), words: 'colour color night' },
    { label: 'Follow the system theme', group: 'Appearance', icon: 'device-desktop', run: theme('system'), words: 'colour color automatic' },
    { label: 'Trace a track from a picture', group: 'Simulation', icon: 'photo', run: () => store.set({ traceDialog: true }), words: 'course map image endurance sprint autocross centreline csv silverstone event handbook' },
    { label: 'New car, step by step', group: 'File', icon: 'forms', run: () => void import('../guided').then((m) => m.guidedApi.open()), words: 'guided entry hardpoints type coordinates one by one wizard interactive spreadsheet new car points' },
    { label: 'Guided tour', group: 'Help', icon: 'compass', keys: 'F1', run: runTour, words: 'help tutorial how to learn' },
    { label: 'Keys', group: 'Help', icon: 'keyboard', run: () => store.set({ keysDialog: true }), words: 'keyboard shortcuts hotkeys list' },
    { label: 'Report a problem', group: 'Help', icon: 'bug', run: () => store.set({ problemDialog: true }), words: 'bug error crash log file support send' },
    { label: 'About suspkin', group: 'Help', icon: 'info-circle', run: () => store.set({ aboutDialog: true }), words: 'version update newer release check log folder' },
  ];
}

/** The commands that match what was typed, best first. Every word typed must be found in the name or its words. */
export function search(all: Cmd[], q: string): Cmd[] {
  const words = q.toLowerCase().split(/\s+/).filter(Boolean);
  if (!words.length) return all;
  const scored: [number, number, Cmd][] = [];
  all.forEach((c, i) => {
    const name = c.label.toLowerCase(), rest = `${c.group} ${c.words ?? ''}`.toLowerCase();
    let score = 0;
    for (const w of words) {
      if (name.startsWith(w)) score += 4;
      else if (name.split(/[\s:]+/).some((x) => x.startsWith(w))) score += 3;
      else if (name.includes(w)) score += 2;
      else if (rest.split(/\s+/).some((x) => x.startsWith(w))) score += 1;
      else return;
    }
    scored.push([score, i, c]);
  });
  return scored.sort((a, b) => b[0] - a[0] || a[1] - b[1]).map((x) => x[2]);
}

export function Palette() {
  const [open, setOpen] = useState(false);
  const [q, setQ] = useState('');
  const [at, setAt] = useState(0);
  const has = useStore((s) => !!s.model);
  const input = useRef<HTMLInputElement>(null);
  const list = useRef<HTMLDivElement>(null);
  const back = useRef<HTMLElement | null>(null);
  useEffect(() => {
    palette.open = () => { back.current = document.activeElement as HTMLElement | null; files.set({ menu: false }); setQ(''); setAt(0); setOpen(true); };
    palette.close = () => setOpen(false);
    const onKey = (e: KeyboardEvent) => {
      if ((e.ctrlKey || e.metaKey) && !e.shiftKey && !e.altKey && e.key.toLowerCase() === 'k') { e.preventDefault(); palette.open(); }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);
  useEffect(() => { if (open) input.current?.focus(); else if (back.current && document.contains(back.current)) back.current.focus(); }, [open]);
  const all = useMemo(() => (open ? commands().filter((c) => (has || !c.needsCar) && (c.when?.() ?? true)) : []), [open, has]);
  const found = useMemo(() => search(all, q), [all, q]);
  const sel = Math.min(at, Math.max(0, found.length - 1));
  useEffect(() => { list.current?.querySelector('[aria-selected="true"]')?.scrollIntoView({ block: 'nearest' }); }, [sel, q]);
  if (!open) return null;
  const run = (c: Cmd | undefined) => { if (!c) return; back.current = null; setOpen(false); c.run(); };
  const onKey = (e: KeyboardEvent) => {
    if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); setOpen(false); }
    else if (e.key === 'ArrowDown') { e.preventDefault(); setAt(found.length ? (sel + 1) % found.length : 0); }
    else if (e.key === 'ArrowUp') { e.preventDefault(); setAt(found.length ? (sel - 1 + found.length) % found.length : 0); }
    else if (e.key === 'Home' && !q) { e.preventDefault(); setAt(0); }
    else if (e.key === 'End' && !q) { e.preventDefault(); setAt(found.length - 1); }
    else if (e.key === 'Enter') { e.preventDefault(); run(found[sel]); }
    else if (e.key === 'Tab') e.preventDefault();                  // the list is driven from the field
  };
  return <div class="backdrop palback" onMouseDown={(e) => { if (e.target === e.currentTarget) setOpen(false); }}>
    <div class="palette" role="dialog" aria-modal="true" aria-label="Find anything" data-testid="palette" onKeyDown={onKey}>
      <div class="pal-field">
        <Icon name="search" size={17} />
        <input ref={input} value={q} placeholder={has ? 'Find a number, a panel or a command' : 'Find a command'} aria-label="Find anything" role="combobox" aria-expanded="true"
          aria-controls="pal-list" aria-activedescendant={found.length ? `pal-${sel}` : undefined} autocomplete="off" spellcheck={false} data-testid="palette-input"
          onInput={(e) => { setQ((e.target as HTMLInputElement).value); setAt(0); }} />
        <kbd>Esc</kbd>
      </div>
      <div class="pal-list" id="pal-list" role="listbox" aria-label="Results" ref={list}>
        {found.map((c, i) => <div role="option" id={`pal-${i}`} aria-selected={i === sel} class="pal-item" data-testid="palette-item"
          onMouseMove={() => { if (i !== sel) setAt(i); }} onMouseDown={(e) => e.preventDefault()} onClick={() => run(c)}>
          <Icon name={c.icon} size={16} /><span class="pal-name">{c.label}</span>
          {c.keys && <kbd>{c.keys}</kbd>}<span class="pal-group">{c.group}</span></div>)}
        {!found.length && <div class="pal-empty" data-testid="palette-empty">Nothing matches "{q}". Try the name of a panel or of the value you are after, such as roll stiffness.</div>}
      </div>
      <div class="pal-foot"><span><kbd>↑</kbd><kbd>↓</kbd> to move</span><span><kbd>Enter</kbd> to go</span><span class="grow" />{!has && <span>Open a car to see its panels here</span>}</div>
    </div>
  </div>;
}
