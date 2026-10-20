function E = ulm019_evaluate_setup(P, T, sc, D, setup, opt)
%ULM019_EVALUATE_SETUP  Balance, cornering limit and ride for one spring / bar setup
%   E = ulm019_evaluate_setup(P, T, sc, D, setup, opt)
%   setup.springF, setup.springR   spring rates at the damper [N/mm]
%   setup.barF, setup.barR         anti-roll bar stiffness AT THE WHEELS [N*m/deg]
%   opt.roads   cell array of roads (ulm019_road)   opt.clicks  LS click settings to try
%   opt.ride    false to skip the ride simulations (fast balance-only evaluation)
%
%   Springs scale the K&C-measured wheel rates and roll stiffness linearly (same linkage).
%   Ride: quarter-car per axle at the best click setting, for a HEAVE input (bar inactive)
%   and a ONE-SIDED input (bar fully active); real roads lie between the two.

if nargin < 6, opt = struct(); end
if ~isfield(opt,'ride'), opt.ride = true; end

fF = setup.springF/P.springF0;   fR = setup.springR/P.springR0;
Q  = P;   Q.KsF = P.KsF*fF;   Q.KsR = P.KsR*fR;
kWF = P.kWF0*fF*1e3;   kWR = P.kWR0*fR*1e3;                  % N/m at the wheel

S = ulm019_roll_model(Q, setup.barF, setup.barR, 1);
L = ulm019_lateral_limit(Q, T, sc, setup.barF, setup.barR);
E.setup     = setup;
E.LLTDf     = S.LLTDf;
E.rollGrad  = S.rollGrad;
E.ayMax     = L.ayMax;
E.ayF       = L.ayF;   E.ayR = L.ayR;   E.margin = L.margin;   E.limitedBy = L.limitedBy;
E.atLimit   = L.atLimit;
E.rideHzF   = sqrt(1/(1/kWF + 1/P.kt)/P.msCF)/(2*pi);
E.rideHzR   = sqrt(1/(1/kWR + 1/P.kt)/P.msCR)/(2*pi);
if ~opt.ride, return; end

kbF = setup.barF*180/pi/P.tF^2;   kbR = setup.barR*180/pi/P.tR^2;   % one-sided bar rate, N/m
corner = struct('ms',{P.msCF, P.msCR}, 'mu',{P.muF, P.muR}, 'kw',{kWF, kWR}, 'kb',{kbF, kbR}, ...
                'MR',{P.MRF, P.MRR}, 'xB',{P.xBumpF, P.xBumpR}, 'xR',{P.xRebF, P.xRebR});
nR = numel(opt.roads);
for c = 1:2
    best = inf(nR, 2);  bestClk = zeros(nR, 2);  travel = zeros(nR, 2);  stop = false(nR, 2);
    for side = 1:2                                           % 1 = heave (bar off), 2 = one-sided (bar on)
        if side == 2 && corner(c).kb == 0
            best(:,2) = best(:,1);  bestClk(:,2) = bestClk(:,1);
            travel(:,2) = travel(:,1);  stop(:,2) = stop(:,1);  continue
        end
        p = struct('ms',corner(c).ms,'mu',corner(c).mu,'kt',P.kt,'MR',corner(c).MR,'D',D, ...
                   'xBump',corner(c).xB,'xReb',corner(c).xR,'kw',corner(c).kw + (side==2)*corner(c).kb);
        for k = opt.clicks
            p.clicks = k;
            for r = 1:nR
                m = ulm019_quartercar(p, opt.roads{r}).metrics;
                if m.LoadVarRMS_pct < best(r,side)
                    best(r,side) = m.LoadVarRMS_pct;  bestClk(r,side) = k;
                    travel(r,side) = max(m.BumpUsed_mm, -m.ReboundUsed_mm);
                    stop(r,side) = ~isnan(m.StopContact_s);
                end
            end
        end
    end
    E.ride(c).loadVar  = best;        % rows = roads, cols = [heave one-sided], % of static load
    E.ride(c).clicks   = bestClk;
    E.ride(c).travel   = travel;      % mm of wheel travel used (max of bump / rebound)
    E.ride(c).stopHit  = stop;        % true if the damper travel limit was reached
end
end
