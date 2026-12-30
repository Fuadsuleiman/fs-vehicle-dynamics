// Ribbon of the Simulation tab (the workspace is components/Simulation.tsx).
import { sim, simApi } from '../sim/simapi';
import { replayApi, useSim } from './Simulation';
import { RIG_DEFAULT } from './SimVehicle';

export function SimRibbon(p: { RB: any; Group: any }) {
  const { RB, Group } = p;
  const job = useSim((s) => s.job);
  const replay = useSim((s) => s.replay);
  const playing = useSim((s) => s.playing);
  const camera = useSim((s) => s.camera);
  const forces = useSim((s) => s.forces);
  const cmp = useSim((s) => s.compareIds);
  const track = useSim((s) => s.track);
  const ev = (k: string) => () => { const spec: any = { kind: k }; void simApi.track(spec); };
  return <>
    <Group cap="Track">
      <RB icon="road" label="Accel" pressed={track.kind === 'accel'} onClick={ev('accel')} testid="sim-rb-accel" />
      <RB icon="route" label="Skidpad" pressed={track.kind === 'skidpad'} onClick={ev('skidpad')} testid="sim-rb-skidpad" />
      <RB icon="flag" label="Autocross" pressed={track.kind === 'points'} onClick={() => void simApi.track({ kind: 'points', xy: sim.get().drawing, width_m: 3 })} />
      <RB icon="arrows-vertical" label="4-post rig" pressed={track.kind === 'rig4'} onClick={() => void simApi.track({ ...RIG_DEFAULT })} testid="sim-rb-rig4"
        title="The car on four moving posts: sine sweep, step or ISO road; frequency responses" />
    </Group>
    <Group cap="Run">
      <RB icon="player-play" label={job ? 'Running' : 'Run'} cls="run" disabled={!!job} onClick={() => void simApi.run()} testid="sim-rb-run" />
      <RB icon="player-stop" label="Cancel" disabled={!job} onClick={() => void simApi.cancel()} />
    </Group>
    <Group cap="Replay">
      <RB icon={playing ? 'player-pause' : 'player-play'} label={playing ? 'Pause' : 'Play'} cls="run" disabled={!replay} onClick={() => replayApi.play()} />
      <RB icon="player-skip-back" label="Start" disabled={!replay} onClick={() => { sim.set({ playing: false }); replayApi.setT(replay?.t[0] ?? 0); }} />
    </Group>
    <Group cap="Camera">
      <RB icon="map" label="Track" pressed={camera === 'track'} onClick={() => sim.set({ camera: 'track' })} testid="sim-rb-cam-track"
        title="The whole track from above at three-quarter view; drag to orbit" />
      <RB icon="navigation" label="Follow" pressed={camera === 'follow'} onClick={() => sim.set({ camera: 'follow' })} testid="sim-rb-cam-follow"
        title="Follow the car, north up" />
      <RB icon="video" label="Chase" pressed={camera === 'chase'} onClick={() => sim.set({ camera: 'chase' })} testid="sim-rb-cam-chase"
        title="Behind the car, turning with it after a short lag" />
      <RB icon="drone" label="Above" pressed={camera === 'top'} onClick={() => sim.set({ camera: 'top' })} testid="sim-rb-cam-top"
        title="Straight down on the car, nose up the screen: the view to read the wheel forces in" />
    </Group>
    <Group cap="Show">
      <RB icon="target-arrow" label="Forces" pressed={forces && !!replay?.forces} disabled={!replay?.forces} onClick={() => sim.set({ forces: !forces })} testid="sim-rb-forces"
        title="Arrows on each wheel while the car moves: its load, the force its tyre makes and the grip it has" />
    </Group>
    <Group cap="Compare">
      <RB icon="git-compare" label={cmp.length >= 2 ? `${cmp.length} runs` : 'Compare'} pressed={cmp.length >= 2} disabled={cmp.length < 2}
        onClick={() => void simApi.compare([])} title="Tick runs in the run list to compare; press to clear" />
    </Group>
  </>;
}
