function out = ulm019_quartercar(p, road)
%ULM019_QUARTERCAR  Two-mass quarter-car ride model with the real (non-linear) damper
%   out = ulm019_quartercar(p, road)
%   p.ms, p.mu   sprung / unsprung mass of the corner [kg]
%   p.kw         wheel rate [N/m] (spring at the wheel, + any bar rate for one-sided inputs)
%   p.kt         tyre vertical stiffness [N/m]; the tyre can leave the road (no tension)
%   p.MR         motion ratio (damper / wheel)
%   p.D, p.clicks  damper table and low-speed clicks (see ulm019_damper_force)
%   p.xBump, p.xReb  wheel travel to the stops [m], xBump > 0 (bump), xReb < 0 (rebound)
%   road         from ulm019_road (t, zr, dt)
%   Fixed-step RK4, states measured from static equilibrium (+ up).
%
%   out.metrics: tyre-load variation (RMS, % of static), minimum tyre load (% of static),
%   time with the tyre off the ground [s], body acceleration RMS [m/s^2], travel used [mm],
%   damper velocity RMS [mm/s], and time of first stop contact.

g   = 9.81;
Fz0 = (p.ms + p.mu)*g;
if ~isfield(p,'kStop'), p.kStop = 1e6; end

% Damper curve for this setting, resampled on a uniform grid for a fast lookup
L.vmax = 0.25;  L.dv = 5e-4;
vg   = (-L.vmax:L.dv:L.vmax)';
L.Fu = ulm019_damper_force(p.D, p.clicks, vg);
L.sLo = (L.Fu(2) - L.Fu(1))/L.dv;   L.sHi = (L.Fu(end) - L.Fu(end-1))/L.dv;
L.N   = numel(vg);

n  = numel(road.t);  dt = road.dt;
X  = zeros(4,1);                                   % [zs vs zu vu]
Ft = zeros(n,1);  S = zeros(n,1);  As = zeros(n,1);  Vd = zeros(n,1);
[~, Ft(1)] = deriv(X, road.zr(1), p, Fz0, L);
for i = 1:n-1
    z0 = road.zr(i);  z1 = road.zr(i+1);  zm = (z0 + z1)/2;
    k1 = deriv(X,           z0, p, Fz0, L);
    k2 = deriv(X + dt/2*k1, zm, p, Fz0, L);
    k3 = deriv(X + dt/2*k2, zm, p, Fz0, L);
    k4 = deriv(X + dt*k3,   z1, p, Fz0, L);
    X  = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    [d, Ft(i+1)] = deriv(X, z1, p, Fz0, L);
    S(i+1)  = X(3) - X(1);
    As(i+1) = d(2);
    Vd(i+1) = p.MR*(X(4) - X(2));
end

skip = road.t >= 1;                                % ignore the first second (settling)
out.t = road.t;  out.Ft = Ft;  out.Fz0 = Fz0;  out.susp = S;  out.accBody = As;  out.vDamper = Vd;
m.LoadVarRMS_pct = 100*std(Ft(skip))/Fz0;
m.MinLoad_pct    = 100*min(Ft(skip))/Fz0;
m.Airborne_s     = sum(Ft(skip) <= 0)*dt;
m.BodyAccRMS     = sqrt(mean(As(skip).^2));
m.BumpUsed_mm    = 1e3*max(S(skip));
m.ReboundUsed_mm = 1e3*min(S(skip));
m.DamperVelRMS_mmps = 1e3*sqrt(mean(Vd(skip).^2));
hit = find(skip & (S > p.xBump | S < p.xReb), 1);
if isempty(hit), m.StopContact_s = NaN; else, m.StopContact_s = road.t(hit); end
out.metrics = m;
end

% ----------------------------------------------------------------------
function [dx, Ft] = deriv(X, zr, p, Fz0, L)
s   = X(3) - X(1);                                 % suspension compression at the wheel (+ bump)
sd  = X(4) - X(2);
Fs  = p.kw*s;                                      % spring at the wheel (+ lifts the body)
vEx = -p.MR*sd;                                    % damper extension velocity
Fd  = -p.MR*dampLookup(vEx, L);                    % damper at the wheel (+ lifts the body)
if s > p.xBump
    Fst = p.kStop*(s - p.xBump);
elseif s < p.xReb
    Fst = p.kStop*(s - p.xReb);
else
    Fst = 0;
end
Ft  = max(0, Fz0 + p.kt*(zr - X(3)));              % tyre: no tension
dx  = [X(2); (Fs + Fd + Fst)/p.ms; X(4); (-Fs - Fd - Fst + Ft - Fz0)/p.mu];
end

function F = dampLookup(v, L)
if v >= L.vmax
    F = L.Fu(end) + L.sHi*(v - L.vmax);
elseif v <= -L.vmax
    F = L.Fu(1) + L.sLo*(v + L.vmax);
else
    q = (v + L.vmax)/L.dv;  i = floor(q);  w = q - i;
    i = min(i, L.N - 2);
    F = (1 - w)*L.Fu(i+1) + w*L.Fu(i+2);
end
end
