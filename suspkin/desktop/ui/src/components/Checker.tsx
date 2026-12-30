import { Icon } from '../icons';
import { kin } from '../kin';
import { store, useStore, fmt, type Finding } from '../store';
import { activates, moveFocus } from '../a11y';

const CORNER_LONG: Record<string, string> = { FL: 'Front left', FR: 'Front right', RL: 'Rear left', RR: 'Rear right' };

function sevIcon(sev: string) {
  return sev === 'critical' ? <Icon name="circle-x" class="sev-critical" /> : sev === 'warning' ? <Icon name="alert-triangle" class="sev-warning" /> : <Icon name="info-circle" />;
}

function valueText(f: Finding) {
  if (typeof f.measured === 'string') return f.measured === 'TRAVEL_LIMIT' ? 'travel limit' : f.measured;
  if (f.measured === null || f.measured === undefined) return 'not run';
  return f.measured_text;
}

function sentence(t: string) { return t ? t[0].toUpperCase() + t.slice(1) : t; }

/** The findings table (shared by the checker workspace and the bottom panel). */
export function FindingsTable(p: { compact?: boolean; onPick: (f: Finding, i: number) => void }) {
  const report = useStore((s) => s.report);
  const idx = useStore((s) => s.findingIndex);
  const area = useStore((s) => s.areaFilter);
  const sev = useStore((s) => s.sevFilter);
  const checking = useStore((s) => s.checking);
  const model = useStore((s) => !!s.model);
  if (!report && p.compact) return <div class="empty">{checking ? 'Running the setup checker…' : 'Checks have not been run. Use Run checks.'}</div>;
  if (!report) return <div class="invite" data-testid="checks-empty">
    <span class={'invite-icon' + (checking ? ' busy' : '')}><Icon name={checking ? 'loader-2' : 'list-check'} size={26} stroke={1.5} /></span>
    <h2>{checking ? 'Running the setup checker' : 'Check this car against the limits'}</h2>
    <p>{checking ? 'Every check that applies to this car is being worked out.'
      : 'Checks have not been run. Each one compares a number of this car with the chosen limits and says why it matters and how to fix it.'}</p>
    {!checking && <button class="btn primary" data-testid="run-checks-invite" disabled={!model} onClick={() => void kin.check()}><Icon name="refresh" size={13} />Run checks</button>}
  </div>;
  const rows = report.findings.map((f, i) => ({ f, i })).filter(({ f }) =>
    (!area || f.area === area) && (f.severity !== 'critical' || sev.critical) && (f.severity !== 'warning' || sev.warning));
  return <div style={{ flex: 1, overflow: 'auto' }}>
    <table class="findings" data-testid={p.compact ? 'findings-compact' : 'findings'}>
      <thead><tr><th style={{ width: '22px' }} /><th>Description</th><th>Check</th><th>Corner</th><th style={{ textAlign: 'right' }}>Value</th><th>Limit</th>{!p.compact && <th>Pose</th>}</tr></thead>
      <tbody>{rows.map(({ f, i }) => <tr class={i === idx ? 'sel' : ''} onClick={() => p.onPick(f, i)} data-testid="finding-row" data-check={f.id} data-corner={f.where.corner ?? ''} data-pose={f.where.pose ?? ''}
        aria-selected={i === idx} {...activates(() => p.onPick(f, i), (e) => moveFocus(e, 'tbody', 'tr[data-testid=finding-row]'))}>
        <td>{sevIcon(f.severity)}</td>
        <td class="desc">{sentence(f.title)}</td>
        <td>{f.id}</td>
        <td>{f.where.corner}</td>
        <td class={'val num ' + (f.severity === 'critical' ? 'vcrit' : f.severity === 'warning' ? 'vwarn' : '')}>{valueText(f)}</td>
        <td>{f.threshold}</td>
        {!p.compact && <td class="muted">{f.where.pose}</td>}
      </tr>)}</tbody>
    </table>
  </div>;
}

function poseLabel(f: Finding) {
  const p = f.pose;
  if (p.roll) return `roll ${fmt(p.roll, 1)} deg`;
  return `bump ${fmt(p.bump, 0)} mm${p.rack ? `, rack ${fmt(p.rack, 0)} mm` : ''}`;
}

export function Checker() {
  const report = useStore((s) => s.report);
  const idx = useStore((s) => s.findingIndex);
  const area = useStore((s) => s.areaFilter);
  const model = useStore((s) => s.model);
  const f = report && idx >= 0 ? report.findings[idx] : null;
  const areas = new Map<string, { n: number; worst: string }>();
  for (const x of report?.findings ?? []) {
    const a = areas.get(x.area) ?? { n: 0, worst: 'info' };
    a.n++; if (x.severity === 'critical' || (x.severity === 'warning' && a.worst !== 'critical')) a.worst = x.severity;
    areas.set(x.area, a);
  }
  const sorted = [...areas.entries()].sort((a, b) => (a[1].worst === b[1].worst ? 0 : a[1].worst === 'critical' ? -1 : 1));
  const ok = report?.areas_passed ?? [];
  return <div class="work">
    <aside class="panel areas" aria-label="Areas">
      <div class="phead">Areas</div>
      <div style={{ padding: '3px 0' }}>
        <div class={'arow' + (!area ? ' sel' : '')} onClick={() => store.set({ areaFilter: null })} role="button" aria-pressed={!area} data-testid="area-all"
          {...activates(() => store.set({ areaFilter: null }), (e) => moveFocus(e, '.areas', '.arow[role=button]'))}><Icon name="folder" size={14} /><span>All areas</span><span class="n num">{report?.findings.length ?? ''}</span></div>
        {sorted.map(([a, v]) => <div class={'arow' + (area === a ? ' sel' : '')} style={{ paddingLeft: '28px' }} onClick={() => store.set({ areaFilter: a })}
          role="button" aria-pressed={area === a} data-testid="area-row" {...activates(() => store.set({ areaFilter: a }), (e) => moveFocus(e, '.areas', '.arow[role=button]'))}>
          {sevIcon(v.worst)}<span>{a}</span><span class="n num">{v.n}</span></div>)}
        {ok.map((a) => <div class="arow" style={{ paddingLeft: '28px' }}><Icon name="circle-check" class="sev-ok" size={14} /><span>{a}</span><span class="n num">0</span></div>)}
      </div>
      <div class="foot">{report ? `${report.evaluated.length} checks ran on ${report.subject}. ${Object.keys(report.skipped).length} did not apply to this car.` : model ? 'Run checks to check the setup against the chosen limits.' : ''}</div>
    </aside>
    <div class="center">
      <section class="panel" style={{ flex: 1, minHeight: 0 }} aria-label="Check results">
        <div class="phead">Check results</div>
        <FindingsTable onPick={(_f, i) => store.set({ findingIndex: i })} />
      </section>
      <section class="panel detail" aria-label="Finding detail">
        {f ? <>
          <div class="dhead">{sevIcon(f.severity)}<b>{CORNER_LONG[f.where.corner ?? ''] ? `${CORNER_LONG[f.where.corner!]}: ` : ''}{f.title}</b><span>{f.id}, {f.where.pose}</span></div>
          <div class="cols">
            <div>
              <h4>Measured</h4>
              {f.id === 'damper.stroke' && f.data.needed ? <DamperBar f={f} /> :
                <div class="num">{valueText(f)} against {f.threshold || 'the limit'}</div>}
              <div style={{ marginTop: '14px', display: 'flex', gap: '6px' }}>
                {f.where.corner && CORNER_LONG[f.where.corner] && <button class="btn" data-testid="show-in-3d" onClick={() => kin.showFinding(f)}>Show at {poseLabel(f)}</button>}
              </div>
              {f.reference && <div class="muted" style={{ marginTop: '10px' }}>Theory: {f.reference}</div>}
            </div>
            <div><h4>Why it matters</h4><div>{f.why || '-'}</div></div>
            <div><h4>Ways to fix it</h4><ol>{f.remedies.map((r) => <li>{sentence(r)}.</li>)}</ol></div>
          </div>
        </> : <div class="empty">Select a finding to see why it matters and how to fix it.</div>}
      </section>
    </div>
  </div>;
}

function DamperBar(p: { f: Finding }) {
  const need = p.f.data.needed as number, avail = p.f.data.available as number;
  const max = Math.max(need, avail) * 1.15;
  return <div>
    <div class="bar">
      <div class="used" style={{ width: `${(Math.min(need, avail) / max) * 100}%` }} />
      {need > avail && <div class="over" style={{ left: `${(avail / max) * 100}%`, width: `${((need - avail) / max) * 100}%` }} />}
      <span class="mark num" style={{ left: `${(avail / max) * 100}%` }}>Available {fmt(avail, 1)}</span>
    </div>
    <div class="num" style={{ display: 'flex', justifyContent: 'space-between' }}><span>0 mm</span><span class="vcrit">Needed {fmt(need, 2)}</span></div>
    {need > avail && <div class="muted num">Short by {fmt(need - avail, 2)} mm at {poseLabel(p.f)}</div>}
  </div>;
}

/** Bottom panel list in the kinematics workspace: a click shows the finding in 3D at its pose. */
export function ChecksBottom() {
  return <FindingsTable compact onPick={(f, i) => { store.set({ findingIndex: i }); void kin.showFinding(f); }} />;
}
