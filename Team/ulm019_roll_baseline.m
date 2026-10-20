%% ulm019_roll_baseline.m
% Anti-roll bar study, part 1: where today's ULM019 stands (no bar), what a bar would change,
% and the "softer springs + bar" alternative. Steady-state roll and lateral load transfer
% (ulm019_roll_model) fed with the VALIDATED quarter-car K&C results and the independent
% roll-centre heights.
%
% Needs: Team/Results/ULM019/knc_front_template_metrics.csv and knc_rear_template_metrics.csv
% (run ulm019_knc_front.m and ulm019_knc_rear.m first).
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_roll_baseline.m'))

%% Settings you may change
ayTarget    = 1.5;                       % g, lateral acceleration for the camber/roll numbers
cgDeltas_mm = [-25 0 25];                % CG height sensitivity (the 250 mm CG is an estimate)
rideTargets = [3.0 3.2; 2.8 3.0; 3.3 3.5];   % [front rear] Hz for the softer-spring options
barRange    = 0:25:600;                  % N*m/deg at the wheels

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');

%% 1. Inputs: sheet, validated K&C results, independent roll centres
[~, Car] = ulm019_build_vehicle();
F  = readtable(fullfile(resDir,'knc_front_template_metrics.csv'),'TextType','string');
Rr = readtable(fullfile(resDir,'knc_rear_template_metrics.csv'), 'TextType','string');
vF = @(n) F.Values(F.Names==n);   vR = @(n) Rr.Values(Rr.Names==n);
RF = ulm019_indep_kinematics(Car,'F');
RR = ulm019_indep_kinematics(Car,'R');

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
frontWeight = 100*sum(Car.cornerWeights(1:2))/sum(Car.cornerWeights);

%% 2. Today's car (no anti-roll bar)
B0 = ulm019_roll_model(P, 0, 0, ayTarget);
fprintf('\n=== ULM019 today: no anti-roll bar ===\n');
fprintf('Roll centres: front %.1f mm, rear %.1f mm | sprung CG %.0f mm | roll-moment arm %.0f mm\n', ...
    RF.RCheight, RR.RCheight, P.hs*1e3, 1e3*(P.hs - (P.rcF + (P.rcR-P.rcF)*P.asL)));
fprintf('Roll stiffness incl. tyres: front %.0f, rear %.0f N*m/deg (springs only %.0f / %.0f)\n', B0.KF, B0.KR, P.KsF, P.KsR);
fprintf('Roll gradient: %.2f deg/g body vs ground (%.2f deg/g in the suspension)\n', B0.rollGrad, B0.rollGradSusp);
fprintf('Lateral load transfer on the front axle: %.1f%% (static front weight %.1f%%)\n', B0.LLTDf, frontWeight);
fprintf('At %.1f g: body roll %.2f deg | outside-tyre camber front %.2f deg, rear %.2f deg\n', ...
    ayTarget, B0.rollAt, B0.camOutF, B0.camOutR);

%% 3. CG height sensitivity (estimate +/- 25 mm)
fprintf('\nCG height sensitivity (total CG %.0f mm estimated):\n', Car.CG_mm(3));
for d = cgDeltas_mm
    Q = P;  Q.hs = P.hs + d/1e3*Car.mass_kg/P.ms;          % shift total CG by d
    S = ulm019_roll_model(Q, 0, 0, ayTarget);
    fprintf('  CG %+3d mm: roll %.2f deg/g, front load transfer %.1f%%\n', d, S.rollGrad, S.LLTDf);
end

%% 4. What a bar would do on today's car (front-only and rear-only sweeps)
Sf = ulm019_roll_model(P, barRange, 0, ayTarget);
Sr = ulm019_roll_model(P, 0, barRange, ayTarget);
figure('Name','ULM019 - effect of an anti-roll bar on today''s car');
subplot(1,3,1);
plot(barRange, Sf.LLTDf, 'LineWidth',1.5); hold on; plot(barRange, Sr.LLTDf, 'LineWidth',1.5);
yline(frontWeight,'--','Static front weight'); yline(frontWeight+5,':','Front weight + 5% (rule of thumb)');
grid on; xlabel('Bar stiffness at wheels (N*m/deg)'); ylabel('Front share of lateral load transfer (%)');
legend('Front bar','Rear bar','Location','best'); title('Balance');
subplot(1,3,2);
plot(barRange, Sf.rollGrad, 'LineWidth',1.5); hold on; plot(barRange, Sr.rollGrad, 'LineWidth',1.5);
grid on; xlabel('Bar stiffness at wheels (N*m/deg)'); ylabel('Roll gradient (deg/g)'); title('Roll');
subplot(1,3,3);
plot(barRange, Sf.camOutF, 'LineWidth',1.5); hold on; plot(barRange, Sr.camOutR, 'LineWidth',1.5);
grid on; xlabel('Bar stiffness at wheels (N*m/deg)'); ylabel(sprintf('Outside-tyre camber at %.1f g (deg)', ayTarget));
legend('Front tyre, front bar','Rear tyre, rear bar','Location','best'); title('Camber');
fprintf('\nPer 100 N*m/deg of bar: front bar moves front load transfer %+.1f%%, rear bar %+.1f%%; roll %.3f deg/g\n', ...
    interp1(barRange,Sf.LLTDf,100)-B0.LLTDf, interp1(barRange,Sr.LLTDf,100)-B0.LLTDf, interp1(barRange,Sf.rollGrad,100)-B0.rollGrad);

[KA, KB] = meshgrid(barRange, barRange);
M = ulm019_roll_model(P, KA, KB, ayTarget);
figure('Name','ULM019 - front and rear bar combinations');
subplot(1,2,1); [c,h] = contour(KA, KB, M.LLTDf, 30:2:60, 'ShowText','on'); grid on;
xlabel('Front bar (N*m/deg)'); ylabel('Rear bar (N*m/deg)'); title('Front share of load transfer (%)');
lv = floor(min(M.rollGrad(:))*50)/50 : 0.02 : ceil(max(M.rollGrad(:))*50)/50;   % levels from the data
subplot(1,2,2); [c,h] = contour(KA, KB, M.rollGrad, lv, 'ShowText','on'); grid on;
xlabel('Front bar (N*m/deg)'); ylabel('Rear bar (N*m/deg)'); title('Roll gradient (deg/g)');

%% 5. The alternative: softer springs + bars that restore today's roll and balance
MRF = abs(vF("Spring Ratio"));  MRR = abs(vR("Spring Ratio"));
yF  = Car.pts_mm.F01(2)/1e3;     yR  = Car.pts_mm.R01(2)/1e3;
kt  = Car.tyreK_Npmm;  mF = Car.cornerSprung_kg(1);  mR = Car.cornerSprung_kg(2);
nO  = size(rideTargets,1);
Opt = table('Size',[nO+1 12], 'VariableTypes',repmat("double",1,12), 'VariableNames', ...
    {'RideF_Hz','RideR_Hz','SpringF_Npmm','SpringF_lbin','SpringR_Npmm','SpringR_lbin', ...
     'NoBar_Roll_degpg','NoBar_FrontLT_pct','BarF_Nmdeg','BarR_Nmdeg','WithBars_Roll_degpg','WithBars_FrontLT_pct'});
fToday = @(kW,m) sqrt(1/(1/kW+1/kt)*1e3/m)/(2*pi);
Opt(1,:) = {fToday(vF("Suspension Rate"),mF), fToday(vR("Suspension Rate"),mR), Car.springK_Npmm(1), Car.springK_Npmm(1)*5.7101, ...
            Car.springK_Npmm(2), Car.springK_Npmm(2)*5.7101, B0.rollGrad, B0.LLTDf, 0, 0, B0.rollGrad, B0.LLTDf};
for i = 1:nO
    fF = rideTargets(i,1);  fR = rideTargets(i,2);
    kWF = 1/(1/((2*pi*fF)^2*mF/1e3) - 1/kt);              % wheel rate for the target ride frequency
    kWR = 1/(1/((2*pi*fR)^2*mR/1e3) - 1/kt);
    Q = P;  Q.KsF = 2*kWF*1e3*yF^2*pi/180;  Q.KsR = 2*kWR*1e3*yR^2*pi/180;
    S0 = ulm019_roll_model(Q, 0, 0, ayTarget);
    x  = abs(fminsearch(@(x) matchErr(x, Q, B0, ayTarget), [300 100]));
    S1 = ulm019_roll_model(Q, x(1), x(2), ayTarget);
    Opt(i+1,:) = {fF, fR, kWF/MRF^2, kWF/MRF^2*5.7101, kWR/MRR^2, kWR/MRR^2*5.7101, ...
                  S0.rollGrad, S0.LLTDf, x(1), x(2), S1.rollGrad, S1.LLTDf};
end
fprintf('\n=== Softer springs: what they do alone, and the bars that restore today''s roll + balance ===\n');
fprintf('(row 1 = today''s car; springs are at the damper; bars are axle roll stiffness at the wheels)\n');
Opt{:,:} = round(Opt{:,:},2);
disp(Opt)

%% 6. Save
Base = table(RF.RCheight, RR.RCheight, B0.KF, B0.KR, B0.rollGrad, B0.LLTDf, frontWeight, B0.camOutF, B0.camOutR, ayTarget, ...
    'VariableNames', {'RCfront_mm','RCrear_mm','KrollF_Nmdeg','KrollR_Nmdeg','RollGrad_degpg', ...
                      'FrontLT_pct','FrontWeight_pct','CamOutF_deg','CamOutR_deg','ay_g'});
writetable(Base, fullfile(resDir,'roll_baseline_today.csv'));
writetable(Opt,  fullfile(resDir,'roll_softer_springs_options.csv'));
fprintf('Saved roll_baseline_today.csv and roll_softer_springs_options.csv to %s\n', resDir);
fprintf(['\nLimits of this step: steady state only; static roll centres; CG height estimated.\n' ...
         'Roll model v2 (rigid chassis) matches the 3D multibody car to ~1.5 points of front load\n' ...
         'transfer; the 3D car rolls ~20 %% more. Grip effects: ulm019_arb_decision.m.\n\n']);

function e = matchErr(x, Q, B0, ay)
% Error between a bar pair's roll/balance and today's car (normalised)
S = ulm019_roll_model(Q, abs(x(1)), abs(x(2)), ay);
e = ((S.rollGrad - B0.rollGrad)/B0.rollGrad)^2 + ((S.LLTDf - B0.LLTDf)/10)^2;
end
