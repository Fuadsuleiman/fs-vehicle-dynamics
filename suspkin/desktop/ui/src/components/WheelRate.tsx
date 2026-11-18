// The wheel rate readout: never an absurd number shown silently. Above WHEEL_RATE_MAX (model/guards.py) it carries a
// warning icon and a tooltip naming the spring rate as the likely cause (a spring rate typed in N/m or lbf/in).
import { Icon } from '../icons';
import { fmt } from '../store';

export const WHEEL_RATE_MAX = 1000;

export function wheelRateTip(v: number | null | undefined): string {
  return v != null && isFinite(v) && Math.abs(v) > WHEEL_RATE_MAX
    ? `Wheel rate above ${WHEEL_RATE_MAX} N/mm is not a car's: the spring rate (Car data) is probably in N/m or lbf/in, not N/mm.` : '';
}

export function WheelRate(p: { v: number; testid?: string }) {
  const tip = wheelRateTip(p.v);
  if (!tip) return <>{fmt(p.v, 2)}</>;
  return <span class="wr-warn" title={tip} data-testid={p.testid ?? 'ro-wr-warn'}><Icon name="alert-triangle" size={13} />{fmt(p.v, 2)}</span>;
}
