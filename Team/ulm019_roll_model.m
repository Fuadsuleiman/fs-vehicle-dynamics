function S = ulm019_roll_model(P, KarbF, KarbR, ay)
%ULM019_ROLL_MODEL  Steady-state roll and lateral load transfer, rigid chassis on compliant tyres
%   S = ulm019_roll_model(P, KarbF, KarbR, ay)
%
%   P      struct of car data (see ulm019_vehicle_params): ms [kg] sprung mass, muF/muR [kg]
%          unsprung mass per corner, hs [m] sprung CG height, asL [-] sprung CG distance behind
%          the front axle / wheelbase, tF/tR [m] track (contact patch), rcF/rcR [m] roll-centre
%          heights, huF/huR [m] unsprung CG heights, KsF/KsR [N*m/deg] axle roll stiffness of
%          the SPRINGS ONLY (K&C rig), KtF/KtR [N*m/deg] axle roll stiffness of the TYRES,
%          camBodyF/R [deg camber vs body per deg of suspension roll], cam0F/R [deg] static camber
%   KarbF, KarbR  anti-roll bar stiffness [N*m/deg] AT THE WHEELS (axle roll stiffness it adds).
%                 Scalars or same-size arrays (e.g. from meshgrid).
%   ay     lateral acceleration [g] for the camber result
%
%   Load transfer per axle = elastic (through springs and bars) + geometric (through the roll
%   centres) + unsprung. ALL of it deflects that axle's tyres, and the chassis is rigid, so the
%   body roll angle is the same at both axles:
%       phi = MelF/KsuspF + dWF*tF/KtF = MelR/KsuspR + dWR*tR/KtR,   MelF + MelR = Mroll
%   which sets how the elastic roll moment splits between the axles.
%   (Version 2, 20 Oct 2026. Version 1 put only the elastic part through the tyres - the
%   textbook simplification - and gave 2.5-4 points less front load transfer and ~20 % less
%   roll than the full 3D multibody car; version 2 agrees with it to about 1.5 points.)
%
%   S: KF/KR axle roll stiffness incl. tyres (series), rollGrad [deg/g body vs ground],
%      rollGradSusp [deg/g, suspension only], LLTDf [% of total lateral load transfer on
%      the front axle], dWF/dWR [N per g, outside-minus-inside is 2x this], camOutF/R
%      [deg, outside wheel vs ground at ay].
%   All arithmetic is element-wise, so array inputs give array outputs.

g  = 9.81;
Ws = P.ms*g;
hra  = P.rcF + (P.rcR - P.rcF).*P.asL;              % roll-axis height under the sprung CG
Mroll = Ws.*(P.hs - hra);                           % roll moment per g [N*m/g]

KsuspF = P.KsF + KarbF;   KsuspR = P.KsR + KarbR;   % springs + bar (suspension)
KF = 1./(1./KsuspF + 1./P.KtF);                     % in series with the tyres
KR = 1./(1./KsuspR + 1./P.KtR);

% Geometric (through the roll centres) + unsprung load transfer, as moments [N*m per g]
geF = Ws.*(1 - P.asL).*P.rcF./P.tF;   geR = Ws.*P.asL.*P.rcR./P.tR;     % N per g per wheel
unF = 2*P.muF*g*P.huF./P.tF;          unR = 2*P.muR*g*P.huR./P.tR;
GF  = (geF + unF).*P.tF;              GR  = (geR + unR).*P.tR;

% Elastic roll moment split for equal body roll at both axles (rigid chassis)
cF = 1./KF;   cR = 1./KR;                           % = 1/Ksusp + 1/Kt
MelF = (Mroll.*cR + GR./P.KtR - GF./P.KtF)./(cF + cR);
MelR = Mroll - MelF;
elF = MelF./P.tF;   elR = MelR./P.tR;
S.dWF = elF + geF + unF;
S.dWR = elR + geR + unR;
S.LLTDf = 100*S.dWF./(S.dWF + S.dWR);

% Roll angles (deg per g)
S.KF = KF;  S.KR = KR;
phiSuspF = MelF./KsuspF;              phiSuspR = MelR./KsuspR;
phiTyreF = S.dWF.*P.tF./P.KtF;        phiTyreR = S.dWR.*P.tR./P.KtR;
S.rollGrad = phiSuspF + phiTyreF;                   % body vs ground (= rear value, rigid chassis)
S.rollGradSusp = (phiSuspF + phiSuspR)/2;

% Camber vs ground at ay (car convention: - = top towards the car centreline).
% Outside wheel: static + roll; inside wheel: static - roll (it rolls the other way relative to the car).
S.camRollF = phiTyreF + phiSuspF.*(1 + P.camBodyF);   % deg camber change per g
S.camRollR = phiTyreR + phiSuspR.*(1 + P.camBodyR);
S.camOutF = P.cam0F + ay.*S.camRollF;  S.camInF = P.cam0F - ay.*S.camRollF;
S.camOutR = P.cam0R + ay.*S.camRollR;  S.camInR = P.cam0R - ay.*S.camRollR;
S.phiSuspF = phiSuspF;  S.phiSuspR = phiSuspR;  S.phiTyreF = phiTyreF;  S.phiTyreR = phiTyreR;
S.rollAt  = ay.*S.rollGrad;                         % deg body roll at ay
end
