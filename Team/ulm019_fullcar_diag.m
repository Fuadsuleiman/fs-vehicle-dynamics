%% ulm019_fullcar_diag.m
% Full-car step 2b, diagnostic: the tyres reported ~797 kg instead of 380 kg.
% Runs 3 s at a steady 1 m/s for
%   A. ULM019 as built (no mass correction)
%   B. the template car exactly as shipped (its own parts add up to ~417 kg)
% and shows the four tyre loads, heave and pitch over time. Case B tells us whether the
% load signal and the settling method are right; the traces tell us if the car is still
% bouncing or really carrying extra weight.
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_diag.m'))

root    = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
calFile = fullfile(root,'Team','Results','ULM019','fullcar_mass_calibration.csv');
if isfile(calFile), delete(calFile); end          % remove the wrong correction from the last run
mdl = 'sm_car';
g   = 9.81;
names = ["A. ULM019 as built"; "B. Template car as shipped"];
S = cell(2,1);  mNom = zeros(2,1);

for c = 1:2
    if c == 1
        [~, Car] = ulm019_fullcar_prepare(mdl, 'Skidpad', struct('barF',0,'barR',0), ...
                                          struct('torqueVectoring',false,'useMassCal',false));
        mNom(c) = Car.mass_kg;
    else
        evalin('base','Vehicle_data_dwpullrod;');
        sm_car_config_vehicle(mdl, true);
        sm_car_config_maneuver(mdl, 'Skidpad');
        mNom(c) = templateMass(evalin('base','Vehicle'));
    end
    Maneuver = evalin('base','Maneuver');
    Maneuver.Trajectory.vx.Value(:) = Maneuver.Trajectory.vx.Value(1);   % hold 1 m/s
    assignin('base','Maneuver',Maneuver);
    set_param(mdl,'StopTime','3');
    fprintf('\nCase %s: simulating 3 s...\n', names(c));
    out  = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    S{c} = grab(out);
    plotCase(S{c}, names(c));
end

%% Summary
Nominal_kg = round(mNom,1);
Start_kg   = cellfun(@(s) round(sum(s.FzT(1,:))/g,1), S);
End_kg     = cellfun(@(s) round(sum(mean(s.FzT(s.t >= s.t(end)-0.5,:),1))/g,1), S);
Min_kg     = cellfun(@(s) round(min(sum(s.FzT(s.t >= s.t(end)-1,:),2))/g,1), S);
Max_kg     = cellfun(@(s) round(max(sum(s.FzT(s.t >= s.t(end)-1,:),2))/g,1), S);
Front_pct  = cellfun(@(s) round(100*sum(mean(s.FzT(s.t >= s.t(end)-0.5,1:2),1))/ ...
                                sum(mean(s.FzT(s.t >= s.t(end)-0.5,:),1)),1), S);
Heave_mm   = cellfun(@(s) round(1e3*(s.z(end) - s.z(1)),1), S);
disp(table(names, Nominal_kg, Start_kg, End_kg, Min_kg, Max_kg, Front_pct, Heave_mm))
fprintf(['Start = tyre loads at t = 0, End = mean of the last 0.5 s, Min/Max = range over the last 1 s.\n' ...
         'World.z at t = 0: A %.3f m, B %.3f m.  Signed loads (end, N): A [%s], B [%s]\n'], ...
         S{1}.z(1), S{2}.z(1), num2str(round(S{1}.FzSigned)), num2str(round(S{2}.FzSigned)));
fprintf('Copy this output and the two figures back to Claude.\n\n');
close_system(mdl, 0);

% ======================================================================
function m = templateMass(V)
% Sum of every mass in the template's Vehicle structure (as shipped)
m = V.Chassis.Body.m.Value;
for A = ["SuspA1" "SuspA2"]
    L = V.Chassis.(A).Linkage;
    parts = {L.LowerWishbone.m, L.UpperWishbone.m, L.Upright.m, L.Upright.mAxle, L.TrackRod.m, ...
             L.Shock.mPiston, L.Shock.mCylinder, L.Pullrod.m, L.Bellcrank.m};
    m = m + 2*sum(cellfun(@(p) p.Value, parts)) + 1.5*V.Chassis.(A).AntiRollBar.m.Value;
end
St = V.Chassis.SuspA1.Steer;
m = m + St.Rack.m.Value + St.Wheel.m.Value + St.Shaft_Upper.m.Value + St.Shaft_Lower.m.Value + St.Pinion.m.Value;
for A = ["TireA1" "TireA2"]
    p = simscape.multibody.tirread(eval(V.Chassis.(A).tirFile.Value));
    m = m + 2*p.INERTIA.MASS;
end
end

function S = grab(out)
vb  = out.logsout_sm_car.get('VehBus').Values;
whl = ["WhlL1" "WhlR1" "WhlL2" "WhlR2"];
S.t = vb.Chassis.WhlL1.Fz.Time;
S.FzT = zeros(numel(S.t), 4);  S.FzSigned = zeros(1,4);
for k = 1:4
    d = squeeze(vb.Chassis.(whl(k)).Fz.Data);
    S.FzT(:,k) = abs(d);
    S.FzSigned(k) = mean(d(S.t >= S.t(end) - 0.5));
end
S.tw = vb.World.z.Time;
S.z  = squeeze(vb.World.z.Data);
S.p  = rad2deg(squeeze(vb.World.aPitch.Data));
S.camT = vb.Chassis.SuspA2.WhlL.aCamber.Time;
S.cam  = squeeze(vb.Chassis.SuspA2.WhlL.aCamber.Data);
end

function plotCase(S, name)
figure('Name', "Full-car diagnostic - " + name);
subplot(4,1,1); plot(S.t, S.FzT); grid on; ylabel('Tyre load (N)'); legend('FL','FR','RL','RR'); title(name);
subplot(4,1,2); plot(S.t, sum(S.FzT,2)/9.81); grid on; ylabel('Total (kg)');
subplot(4,1,3); plot(S.tw, 1e3*(S.z - S.z(1)), S.tw, 100*(S.p - S.p(1))); grid on;
legend('heave (mm)','pitch (deg x100)'); ylabel('Body');
subplot(4,1,4); plot(S.camT, S.cam); grid on; ylabel('RL camber (deg)'); xlabel('Time (s)');
end
