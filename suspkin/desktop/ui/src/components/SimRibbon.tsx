// Ribbon of the Simulation tab (the workspace is components/Simulation.tsx).
import { sim, simApi } from '../sim/simapi';
import { replayApi, useSim } from './Simulation';

export function SimRibbon(p: { RB: any; Group: any }) {
  const { RB, Group } = p;
  const job = useSim((s) => s.job);
  const replay = useSim((s) => s.replay);
  const playing = useSim((s) => s.playing);
  const chase = useSim((s) => s.chase);
  const cmp = useSim((s) => s.compareIds);
  const track = useSim((s) => s.track);
  const ev = (k: string) => () => { const spec: any = { kind: k }; void simApi.track(spec); };
  return <>
    <Group cap="Track">
      <RB icon="road" label="Accel" pressed={track.kind === 'accel'} onClick={ev('accel')} testid="sim-rb-accel" />
      <RB icon="route" label="Skidpad" pressed={track.kind === 'skidpad'} onClick={ev('skidpad')} testid="sim-rb-skidpad" />
      <RB icon="flag" label="Autocross" pressed={track.kind === 'points'} onClick={() => void simApi.track({ kind: 'points', xy: sim.get().drawing, width_m: 3 })} />
    </Group>
    <Group cap="Run">
      <RB icon="player-play" label={job ? 'Running' : 'Run'} cls="run" disabled={!!job} onClick={() => void simApi.run()} testid="sim-rb-run" />
      <RB icon="player-stop" label="Cancel" disabled={!job} onClick={() => void simApi.cancel()} />
    </Group>
    <Group cap="Replay">
      <RB icon={playing ? 'player-pause' : 'player-play'} label={playing ? 'Pause' : 'Play'} cls="run" disabled={!replay} onClick={() => replayApi.play()} />
      <RB icon="player-skip-back" label="Start" disabled={!replay} onClick={() => { sim.set({ playing: false }); replayApi.setT(replay?.t[0] ?? 0); }} />
      <RB icon="video" label="Chase" pressed={chase} onClick={() => sim.set({ chase: !chase })} testid="sim-rb-chase" />
    </Group>
    <Group cap="Compare">
      <RB icon="git-compare" label={cmp.length >= 2 ? `${cmp.length} runs` : 'Compare'} pressed={cmp.length >= 2} disabled={cmp.length < 2}
        onClick={() => void simApi.compare([])} title="Tick runs in the run list to compare; press to clear" />
    </Group>
  </>;
}
