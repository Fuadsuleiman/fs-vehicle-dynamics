%% ulm019_knc_rear.m
% ULM019 rear corner in the template's quarter-car K&C rig - today's car (no anti-roll bar).
% The rig tests the SuspA1 corner, so the rear-left geometry, alignment and spring are placed
% there (rearIntoRig below). The rear toe link becomes the rig's tie rod with the rack held,
% which is a fixed toe link (the rig's short steer phase only feeds the KPI/caster estimate).
% Every key Simscape number is cross-checked against ulm019_indep_kinematics,
% a separate pure-geometry solver working straight from the hardpoints.
%
% Run with the project open:
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_knc_rear.m'))

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');
if ~isfolder(resDir), mkdir(resDir); end

%% 1. Rig, then ULM019 data (the rig's PostLoadFcn loads template data, which is replaced here)
mdl = 'testrig_quarter_car_pullrod';
open_system(mdl);
[Vehicle, Car] = ulm019_build_vehicle();
Vehicle = rearIntoRig(Vehicle, Car);
Maneuver = sm_car_maneuverdata_knc(0.035,-0.035,0.01,0.95,0.03,500,1200,1200,1200,1200,-0.3);  % +/-35 mm: inside the +/-40 mm damper endstops
sm_car_config_variants(mdl);

%% 2. Simulate the K&C manoeuvre
fprintf('\nULM019 rear corner - quarter-car K&C (no anti-roll bar)...\n');
in  = Simulink.SimulationInput(mdl);
in  = setVariable(in,'Vehicle',Vehicle);
in  = setVariable(in,'Maneuver',Maneuver);
t0  = tic;
out = sim(in,'ShowProgress','off');
if ~isempty(out.ErrorMessage)
    error('Simulation failed:\n%s', out.ErrorMessage);
end
fprintf('Simulation finished in %.0f s.\n', toc(t0));
[T, toeCurve, camCurve] = sm_car_knc_plot1toecamber(out.logsout_sm_car_testrig_quarter_car,1,true,true,false);
val = @(n) T.Values(T.Names==n);

%% 3. Independent geometry solver
R = ulm019_indep_kinematics(Car,'R');

%% 4. Cross-check table
Metric = ["Static camber (input)";"Static toe (input)";"KPI";"Caster";"Scrub radius";"Caster trail"; ...
          "Bump camber";"Bump steer";"Motion ratio (damper/wheel)"];
Unit   = ["deg";"deg";"deg";"deg";"mm";"mm";"deg/m";"deg/m";"-"];
Simscape = [val("Camber"); val("Toe"); val("KPI"); val("Caster"); val("Scrub Radius"); ...
            val("Caster Trail"); val("Bump Camber"); val("Bump Steer"); abs(val("Spring Ratio"))];
Independent = [Car.staticCamber(2); Car.staticToe(2); R.KPI; R.Caster; R.ScrubWC; R.Trail; ...
               R.BumpCamber; R.BumpSteer; R.MotionRatio];
Tol      = [0.02; 0.02; 0.1; 0.1; 1.0; 1.0; 0.03; 0.03; 0.02];     % abs for rows 1-6, relative for 7-9
isRel    = [false;false;false;false;false;false;true;true;true];
Diff     = Simscape - Independent;
ok       = false(size(Diff));
ok(~isRel) = abs(Diff(~isRel)) <= Tol(~isRel);                       % absolute tolerance
ok(isRel)  = abs(Diff(isRel))  <= Tol(isRel).*abs(Independent(isRel)); % relative tolerance
Verdict  = repmat("AGREE",size(ok));  Verdict(~ok) = "CHECK";
Cmp = table(Metric, Unit, round(Simscape,4), round(Independent,4), round(Diff,4), Verdict, ...
    'VariableNames', {'Metric','Unit','Simscape','Independent','Difference','Verdict'});
fprintf('\n=== Cross-check: Simscape K&C vs independent hardpoint solver (rear) ===\n');
disp(Cmp)
fprintf(['Note: static toe/camber are the sheet values applied by the template. The CAD hub-motor axis gives\n' ...
         '      camber %.2f deg and toe %.2f deg. KPI/caster/trail for a rear corner are geometric axis values.\n'], ...
         R.StaticCamber, R.StaticToe);

%% 5. Rear axle: rates, ride frequency, roll stiffness from springs only
SR   = abs(val("Spring Ratio"));
kW0  = Car.springK_Npmm(2)*SR^2;                       % spring x MR^2 at design position
kW   = val("Suspension Rate");                         % measured over +/-20 mm (includes MR progression)
kR   = 1/(1/kW + 1/Car.tyreK_Npmm);                    % ride rate (spring + tyre in series)
mC   = Car.cornerSprung_kg(2);                         % sprung mass on one rear corner
fR   = sqrt(kR*1e3/mC)/(2*pi);
yW   = Car.pts_mm.R01(2)/1e3;
KrS  = 2*val("Roll Stiffness");                        % template gives one corner -> x2 for the axle
KrT  = 2*val("Roll Stiffness Total");
KrH  = 2*kW*1e3*yW^2*pi/180;                           % hand check, springs only
camRollBody   = val("Roll Camber")/4;                  % camber vs body per deg of roll (+/-2 deg test)
camRollGround = 1 + camRollBody;                       % outside wheel, camber vs ground per deg of roll
bump = Car.damperTravelR_mm(1)/SR;  reb = Car.damperTravelR_mm(2)/SR;
fprintf('\n=== Rear axle, springs only (no anti-roll bar) ===\n');
fprintf('Wheel rate %.1f N/mm measured (spring %.2f N/mm x MR^2 at design = %.1f)\n', kW, Car.springK_Npmm(2), kW0);
fprintf('Ride rate with %.0f N/mm tyre: %.1f N/mm | sprung corner mass %.1f kg -> ride frequency %.2f Hz\n', ...
        Car.tyreK_Npmm, kR, mC, fR);
fprintf('Roll stiffness, rear axle: springs %.0f N*m/deg (hand check %.0f) | incl. tyres %.0f N*m/deg\n', KrS, KrH, KrT);
fprintf('Camber in roll, outside rear wheel: %+.2f deg vs ground per deg of roll (geometry recovers %.0f%%)\n', ...
        camRollGround, -100*camRollBody);
fprintf('Wheel travel from damper limits (sheet estimates): bump %.1f mm, rebound %.1f mm, total %.1f mm\n', bump, reb, bump+reb);
fprintf('  FS Rules 2026 T2.5.1 (driver seated): usable travel >= 50 mm -> %s (margin %.1f mm); jounce >= 25 mm -> %s\n', ...
        string(ifelse(bump+reb >= 50,"OK","FAIL")), bump+reb-50, string(ifelse(bump >= 25,"OK","FAIL")));

%% 6. Overlay: Simscape vs independent camber/toe change in heave
z0  = 0;                                               % template curves are already relative to design height
dzS = (camCurve.pzTire - z0)*1e3;
[zs, iu] = unique(dzS);
camS = camCurve.qCam(iu);
toeZ = (toeCurve.pzTire - z0)*1e3;  [zt, it] = unique(toeZ);  toeS = toeCurve.qToe(it);
camS0 = interp1(zs, camS, 0);  toeS0 = interp1(zt, toeS, 0);
figure('Name','ULM019 rear - Simscape vs independent');
subplot(1,2,1);
plot(camS - camS0, zs, 'LineWidth', 1.5); hold on
plot(R.curve_cam - R.StaticCamber, R.curve_dz, 'o', 'MarkerSize', 6, 'LineWidth', 1.2);
grid on; xlabel('\Delta camber (deg)'); ylabel('Wheel travel (mm, + bump)'); title('Rear camber change');
legend('Simscape K&C','Independent solver','Location','best'); ylim([-25 25]);
subplot(1,2,2);
plot(toeS - toeS0, zt, 'LineWidth', 1.5); hold on
plot(R.curve_toe - R.StaticToe, R.curve_dz, 'o', 'MarkerSize', 6, 'LineWidth', 1.2);
grid on; xlabel('\Delta toe (deg, + toe-in)'); ylabel('Wheel travel (mm, + bump)'); title('Rear bump steer');
ylim([-25 25]);
fprintf('\nSimscape static values read off its curves at design height: camber %.3f, toe %.3f deg\n', camS0, toeS0);

%% 7. Save
writetable(T,   fullfile(resDir,'knc_rear_template_metrics.csv'));
writetable(Cmp, fullfile(resDir,'knc_rear_crosscheck.csv'));
fprintf('\nSaved to %s\n', resDir);

%% 8. Both axles together: where today's car stands (springs only, no anti-roll bar)
fFile = fullfile(resDir,'knc_front_template_metrics.csv');
if isfile(fFile)
    F  = readtable(fFile,'TextType','string');  vf = @(n) F.Values(F.Names==n);
    KfS = 2*vf("Roll Stiffness");  KfT = 2*vf("Roll Stiffness Total");
    fprintf('\n=== Both axles (no anti-roll bar) ===\n');
    fprintf('Roll stiffness  front %.0f | rear %.0f N*m/deg (springs)   -> front share %.1f%%\n', KfS, KrS, 100*KfS/(KfS+KrS));
    fprintf('                front %.0f | rear %.0f N*m/deg (incl. tyres) -> front share %.1f%%\n', KfT, KrT, 100*KfT/(KfT+KrT));
    fprintf('Static front weight %.1f%%\n', 100*(Car.cornerWeights(1)+Car.cornerWeights(2))/sum(Car.cornerWeights));
end

if all(ok)
    fprintf('\nREAR CORNER: ALL CHECKS AGREE.\n\n');
else
    fprintf('\nREAR CORNER: %d check(s) need a look - copy everything above to Claude.\n\n', nnz(~ok));
end

function y = ifelse(c,a,b)
    if c, y = a; else, y = b; end
end

function V = rearIntoRig(V, Car)
% Place the rear-left corner (geometry, alignment, spring) in the rig's SuspA1 slot.
P = @(id) Car.pts_mm.(id)/1e3;                       % mm -> m, rear-axle local
L = V.Chassis.SuspA1.Linkage;
L.LowerWishbone.sInboardF.Value = P('R04');
L.LowerWishbone.sInboardR.Value = P('R05');
L.LowerWishbone.sOutboard.Value = P('R06');
L.UpperWishbone.sInboardF.Value = P('R07');
L.UpperWishbone.sInboardR.Value = P('R08');
L.UpperWishbone.sOutboard.Value = P('R09');
L.TrackRod.sInboard.Value       = P('R10');          % toe link, chassis end
L.TrackRod.sOutboard.Value      = P('R11');          % toe link, upright end
L.Upright.sWheelCentre.Value    = P('R01');
L.Upright.sCG.Value             = P('R01') - [0 0.03 0];
L.Upright.aCamber.Value         = Car.staticCamber(2);
L.Upright.aToe.Value            = Car.staticToe(2);
L.Pullrod.sUpperArm.Value       = P('R12');
L.Pullrod.sBellcrank.Value      = P('R13');
L.Bellcrank.sPivot.Value        = P('R14');
L.Bellcrank.sAntiRollBar.Value  = (P('R16') + P('R13'))/2;
L.Shock.sBottom.Value           = P('R16');
L.Shock.sTop.Value              = P('R17');
V.Chassis.SuspA1.Linkage = L;
St = V.Chassis.SuspA1.Steer;                         % rack centre in line with the toe-link chassis end
rk = P('R10');  rk(2) = 0;
d  = rk - St.Rack.sMount.Value;
St.Rack.sMount.Value   = rk;
St.Pinion.sMount.Value = St.Pinion.sMount.Value + d;
St.Wheel.sMount.Value  = St.Wheel.sMount.Value  + d;
V.Chassis.SuspA1.Steer = St;
V.Chassis.TireA1.tirFile.Value       = V.Chassis.TireA2.tirFile.Value;   % rear tyre radius
V.Chassis.Spring.Axle1.K.Value        = V.Chassis.Spring.Axle2.K.Value;
V.Chassis.Spring.Axle1.xPreload.Value = V.Chassis.Spring.Axle2.xPreload.Value;
end
