function R = ulm019_lateral_limit(P, T, sc, KarbF, KarbR)
%ULM019_LATERAL_LIMIT  Steady-state cornering limit and limit balance from tyre data
%   R = ulm019_lateral_limit(P, T, sc, KarbF, KarbR)
%   P      car data (ulm019_vehicle_params): roll model fields + WF/WR static axle weights [N]
%   T, sc  Magic Formula 5.2 tyre (ulm019_read_tir) and scaling factors (struct)
%   KarbF, KarbR  bar stiffness at the wheels [N*m/deg] (scalars)
%
%   For each lateral acceleration the wheel loads come from the roll/load-transfer model and
%   the cambers from roll + K&C camber gain. Each axle's capacity is the maximum, over a common
%   slip angle, of outside + inside tyre force towards the turn centre. An axle reaches its limit
%   when its capacity equals the force it must provide (axle static weight x ay, steady state).
%
%   R.ayF, R.ayR  limit lateral acceleration of each axle [g]
%   R.ayMax       car limit = min(ayF, ayR) [g];  R.limitedBy = 'front' (understeer) or 'rear'
%   R.margin      ayR - ayF [g]: > 0 front-limited, < 0 rear-limited, 0 = neutral at the limit
%   R.atLimit     wheel loads, cambers, slip angle at the car limit

g   = 9.81;
S   = ulm019_roll_model(P, KarbF, KarbR, 1);            % per-g quantities
ayG = (0.30:0.0025:3.0)';
aG  = (0:0.1:12)*pi/180;                                % slip angle magnitude grid
hs  = helpedBranch(T, sc);

R = struct();
[R.ayF, R.atF] = axleLimit(P.WF, S.dWF, P.cam0F, S.camRollF, ayG, aG, T, sc, hs);
[R.ayR, R.atR] = axleLimit(P.WR, S.dWR, P.cam0R, S.camRollR, ayG, aG, T, sc, hs);
R.ayMax  = min(R.ayF, R.ayR);
R.margin = R.ayR - R.ayF;
if R.ayF <= R.ayR, R.limitedBy = 'front'; else, R.limitedBy = 'rear'; end
R.LLTDf  = S.LLTDf;   R.rollGrad = S.rollGrad;
% Conditions at the car limit
a = R.ayMax;
R.atLimit.ay = a;
R.atLimit.FzF = [P.WF/2 + S.dWF*a, max(P.WF/2 - S.dWF*a, 0)];   % [outside inside] N
R.atLimit.FzR = [P.WR/2 + S.dWR*a, max(P.WR/2 - S.dWR*a, 0)];
R.atLimit.camF = [P.cam0F + a*S.camRollF, P.cam0F - a*S.camRollF];
R.atLimit.camR = [P.cam0R + a*S.camRollR, P.cam0R - a*S.camRollR];
R.atLimit.roll = a*S.rollGrad;
R.atLimit.innerLiftF = P.WF/2 - S.dWF*a <= 0;
R.atLimit.innerLiftR = P.WR/2 - S.dWR*a <= 0;
end

% ----------------------------------------------------------------------
function [ayLim, at] = axleLimit(W, dW, cam0, camRoll, ayG, aG, T, sc, hs)
na = numel(ayG);  ns = numel(aG);
FzO = repmat(W/2 + dW*ayG, 1, ns);
FzI = repmat(max(W/2 - dW*ayG, 0), 1, ns);
camO = cam0 + ayG*camRoll;   camI = cam0 - ayG*camRoll;    % car convention, deg
leanO = repmat(-camO, 1, ns);                              % lean towards the force (+ helps)
leanI = repmat( camI, 1, ns);
A = repmat(aG, na, 1);
Ftot = towardCentre(T, sc, hs, FzO, leanO, A) + towardCentre(T, sc, hs, FzI, leanI, A);
[cap, iA] = max(Ftot, [], 2);
need = W*ayG;
ok = cap >= need;
k = find(~ok, 1);
if isempty(k)
    ayLim = ayG(end);  kk = na;
elseif k == 1
    ayLim = ayG(1);    kk = 1;
else
    r = (cap(k-1) - need(k-1))/((cap(k-1) - need(k-1)) - (cap(k) - need(k)));
    ayLim = ayG(k-1) + r*(ayG(k) - ayG(k-1));  kk = k;
end
at.slipDeg = aG(iA(kk))*180/pi;
at.cap = cap;  at.need = need;  at.ay = ayG;
end

function F = towardCentre(T, sc, hs, Fz, lean, a)
% Tyre force towards the turn centre for slip magnitude a [rad] and camber lean [deg].
% Always evaluated at a NEGATIVE file inclination (the measured range of the C16 data):
% a helpful lean uses the force branch that negative inclination helps, an unhelpful lean the other.
br = hs*ones(size(lean));  br(lean < 0) = -hs;
gFile = -abs(lean)*pi/180;
F = br.*ulm019_mf52_fy(T, Fz, br.*hs0(T).*a, gFile, sc);
F(Fz <= 0) = 0;
end

function s = hs0(T)
% slip-angle sign that gives POSITIVE Fy for this file (By has the sign of PKY1)
s = sign(T.PKY1);
end

function hs = helpedBranch(T, sc)
% Sign of the Fy branch whose peak grows at negative file inclination (lean towards that side)
a  = (0:0.1:12)*pi/180;   Fz = T.FNOMIN*ones(size(a));   g4 = -4*pi/180*ones(size(a));
Fp = max( ulm019_mf52_fy(T, Fz,  hs0(T)*a, g4, sc));
Fn = max(-ulm019_mf52_fy(T, Fz, -hs0(T)*a, g4, sc));
hs = sign(Fp - Fn);  if hs == 0, hs = 1; end
end
