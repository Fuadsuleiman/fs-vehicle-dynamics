function [P, Car, F, Rr, RF, RR] = ulm019_vehicle_params()
%ULM019_VEHICLE_PARAMS  Car data for the vehicle-level models, from the validated sources only
%   [P, Car, F, Rr, RF, RR] = ulm019_vehicle_params()
%   Sources: input sheet (ulm019_build_vehicle), quarter-car K&C results saved by
%   ulm019_knc_front / ulm019_knc_rear, and roll centres from ulm019_indep_kinematics.
%   P fields are used by ulm019_roll_model, ulm019_lateral_limit and ulm019_evaluate_setup.

root   = currentProject().RootFolder;
resDir = fullfile(root,'Team','Results','ULM019');
[~, Car] = ulm019_build_vehicle();
F  = readtable(fullfile(resDir,'knc_front_template_metrics.csv'),'TextType','string');
Rr = readtable(fullfile(resDir,'knc_rear_template_metrics.csv'), 'TextType','string');
vF = @(n) F.Values(F.Names==n);   vR = @(n) Rr.Values(Rr.Names==n);
RF = ulm019_indep_kinematics(Car,'F');
RR = ulm019_indep_kinematics(Car,'R');

g = 9.81;
% Roll / load transfer
P.ms   = Car.sprungMass_kg;
P.muF  = Car.unsprung_kg(1);           P.muR = Car.unsprung_kg(2);
P.hs   = Car.sprungCG_mm(3)/1e3;
P.asL  = -Car.sprungCG_mm(1)/Car.wheelbase_mm;
P.tF   = Car.trackCP_mm(1)/1e3;        P.tR  = Car.trackCP_mm(2)/1e3;
P.rcF  = RF.RCheight/1e3;              P.rcR = RR.RCheight/1e3;
P.huF  = Car.pts_mm.F01(3)/1e3;        P.huR = Car.pts_mm.R01(3)/1e3;
P.KsF  = 2*vF("Roll Stiffness");       P.KsR = 2*vR("Roll Stiffness");      % springs only, axle
P.KtF  = 2*Car.tyreK_Npmm*1e3*(P.tF/2)^2*pi/180;                            % tyres, axle
P.KtR  = 2*Car.tyreK_Npmm*1e3*(P.tR/2)^2*pi/180;
P.camBodyF = vF("Roll Camber")/4;      P.camBodyR = vR("Roll Camber")/4;     % per deg of roll
P.cam0F = Car.staticCamber(1);         P.cam0R = Car.staticCamber(2);
% Static axle weights (corner weights, symmetric) for the cornering limit
P.WF = sum(Car.cornerWeights(1:2))*g;  P.WR = sum(Car.cornerWeights(3:4))*g;
% Ride (quarter car) and the springs these numbers were measured with
P.springF0 = Car.springK_Npmm(1);      P.springR0 = Car.springK_Npmm(2);    % N/mm at the damper
P.kWF0 = vF("Suspension Rate");        P.kWR0 = vR("Suspension Rate");      % N/mm at the wheel
P.MRF  = abs(vF("Spring Ratio"));      P.MRR  = abs(vR("Spring Ratio"));
P.msCF = Car.cornerSprung_kg(1);       P.msCR = Car.cornerSprung_kg(2);     % sprung mass per corner
P.kt   = Car.tyreK_Npmm*1e3;                                                % N/m
P.xBumpF = Car.damperTravelF_mm(1)/P.MRF/1e3;  P.xRebF = -Car.damperTravelF_mm(2)/P.MRF/1e3;
P.xBumpR = Car.damperTravelR_mm(1)/P.MRR/1e3;  P.xRebR = -Car.damperTravelR_mm(2)/P.MRR/1e3;
P.frontWeight = 100*P.WF/(P.WF + P.WR);
end
