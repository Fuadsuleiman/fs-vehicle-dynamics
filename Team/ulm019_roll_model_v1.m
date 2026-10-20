function S = ulm019_roll_model_v1(P, KarbF, KarbR, ay)
%ULM019_ROLL_MODEL_V1  ARCHIVED (superseded 20 Oct 2026 by ulm019_roll_model v2). Steady-state roll and lateral load transfer (Milliken RCVD, ch. 18): only the elastic load transfer goes through the tyres.
%   S = ulm019_roll_model(P, KarbF, KarbR, ay)
%
%   P      struct of car data (see ulm019_roll_baseline.m for how it is filled):
%          ms [kg] sprung mass, muF/muR [kg] unsprung mass per corner,
%          hs [m] sprung CG height, asL [-] sprung CG distance behind front axle / wheelbase,
%          tF/tR [m] track (contact patch), rcF/rcR [m] roll-centre heights,
%          huF/huR [m] unsprung CG heights, KsF/KsR [N*m/deg] axle roll stiffness of the
%          SPRINGS ONLY (from the K&C rig), KtF/KtR [N*m/deg] axle roll stiffness of the TYRES,
%          camBodyF/R [deg camber vs body per deg of suspension roll], cam0F/R [deg] static camber
%   KarbF, KarbR  anti-roll bar stiffness [N*m/deg] AT THE WHEELS (axle roll stiffness it adds).
%                 Scalars or same-size arrays (e.g. from meshgrid).
%   ay     lateral acceleration [g] for the camber result
%
%   S: KF/KR axle roll stiffness incl. tyres, rollGrad [deg/g body vs ground],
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
Ktot = KF + KR;

% Lateral load transfer per g (N): elastic + geometric (through roll centres) + unsprung
elF = Mroll.*KF./Ktot./P.tF;   elR = Mroll.*KR./Ktot./P.tR;
geF = Ws.*(1 - P.asL).*P.rcF./P.tF;   geR = Ws.*P.asL.*P.rcR./P.tR;
unF = 2*P.muF*g*P.huF./P.tF;          unR = 2*P.muR*g*P.huR./P.tR;
S.dWF = elF + geF + unF;
S.dWR = elR + geR + unR;
S.LLTDf = 100*S.dWF./(S.dWF + S.dWR);

% Roll angles
S.KF = KF;  S.KR = KR;
S.rollGrad = Mroll./Ktot;                           % deg/g, body vs ground (springs + tyres)
phiSuspF = (Mroll.*KF./Ktot)./KsuspF;               % deg/g of suspension roll at each axle
phiSuspR = (Mroll.*KR./Ktot)./KsuspR;
S.rollGradSusp = (phiSuspF + phiSuspR)/2;
phiTyreF = S.dWF.*P.tF./P.KtF;                      % deg/g of axle roll on the tyres
phiTyreR = S.dWR.*P.tR./P.KtR;

% Camber vs ground at ay (car convention: - = top towards the car centreline).
% Outside wheel: static + roll; inside wheel: static - roll (it rolls the other way relative to the car).
S.camRollF = phiTyreF + phiSuspF.*(1 + P.camBodyF);   % deg camber change per g
S.camRollR = phiTyreR + phiSuspR.*(1 + P.camBodyR);
S.camOutF = P.cam0F + ay.*S.camRollF;  S.camInF = P.cam0F - ay.*S.camRollF;
S.camOutR = P.cam0R + ay.*S.camRollR;  S.camInR = P.cam0R - ay.*S.camRollR;
S.phiSuspF = phiSuspF;  S.phiSuspR = phiSuspR;  S.phiTyreF = phiTyreF;  S.phiTyreR = phiTyreR;
S.rollAt  = ay.*S.rollGrad;                         % deg body roll at ay
end
