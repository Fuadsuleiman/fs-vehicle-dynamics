%% ulm019_fullcar_steady.m
% Full-car step 2c: steady cornering in the 3D car, compared with the steady-state roll model.
%
% Each anti-roll bar setting drives the skidpad's right-hand circle at a constant speed
% (1.0 g on the 9.125 m centre line); the second lap is measured: lateral acceleration,
% body roll, front share of the lateral load transfer and steering-wheel angle. The same
% quantities come from ulm019_roll_model (the model behind the ARB decision table).
% Agreement means two things:
%   1. the bars in the 3D car give the stiffness we asked for at the wheels, and
%   2. the full multibody car confirms the steady-state model the decision was based on.
% Springs, dampers, tyres, geometry and mass are identical in every run; torque vectoring off.
% Takes about 5 minutes per setting. Speed builds from 6 m/s to the target over the first lap.
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_steady.m'))

%% Settings
setups = { % name            front bar   rear bar   (N*m/deg at the wheels)
    'No bar (today)'          0          0
    'Front bar 1150'          1150       0
    'Front bar 1850'          1850       0 };
ayTarget = 1.0;                 % g, well below the ~1.7 g limit (tyres near-linear, steady)
Rc       = 9.125;               % skidpad centre-line radius, m
window   = [108 164];           % m along the course: one full lap, the second on the right-hand circle
straight = [35 48];             % m along the course: entry straight, for the static reference values

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');
mdl    = 'sm_car';
g      = 9.81;
vTarget = sqrt(ayTarget*g*Rc);
nS = size(setups,1);
P  = ulm019_vehicle_params();

Mc = cell(nS,1);
for i = 1:nS
    setup = struct('barF',setups{i,2},'barR',setups{i,3});
    [~, Car, B] = ulm019_fullcar_prepare(mdl, 'Skidpad', setup, struct('torqueVectoring',false));
    Maneuver = evalin('base','Maneuver');
    dTr = Maneuver.Trajectory.xTrajectory.Value;  % distance along the course of each point
    vx  = Maneuver.Trajectory.vx.Value;           % template: 1 m/s start, 6 m/s on the circle
    lap1 = dTr >= 50;                             % enter at the template's 6 m/s, then build
    vx(lap1) = interp1([50 95], [vx(find(lap1,1)) vTarget], min(dTr(lap1), 95));    % speed over lap 1
    Maneuver.Trajectory.vx.Value = vx;
    Maneuver.xMax.Value = window(2) + 3;          % stop after the second right-hand lap
    assignin('base','Maneuver',Maneuver);
    set_param(mdl,'StopTime','45');
    fprintf('\n%s (bar k = %.1f / %.1f N*m/deg at the bar): simulating at %.2f m/s...\n', ...
            setups{i,1}, B.bar(1).k_bar_Nmdeg, B.bar(2).k_bar_Nmdeg, vTarget);
    t0  = tic;
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    fprintf('Done in %.0f s of computer time.\n', toc(t0));
    Mc{i} = steadyWindow(out, window, straight);
    if Mc{i}.ok
        fprintf('Measured over %.0f-%.0f m: %.3f g, roll %.2f deg, front load transfer %.1f %%\n', ...
                window(1), window(2), Mc{i}.ay, Mc{i}.roll, Mc{i}.lltd);
    else
        fprintf(2, '%s\n', Mc{i}.msg);
        try
            sm_car_plot3maneuver(Maneuver, out.logsout_sm_car);   % template's path / speed plots
        catch
        end
        fprintf(2, 'Stopping here (the other settings would fail the same way). Send Claude the output and figures.\n');
        for j = i+1:nS, Mc{j} = Mc{i}; end
        break
    end
end
M = [Mc{:}];
close_system(mdl, 0);

%% Compare with the steady-state model
Setup   = string(setups(:,1));
BarF    = cell2mat(setups(:,2));  BarR = cell2mat(setups(:,3));
ay      = [M.ay]';
S = struct('rollGrad',NaN(nS,1),'LLTDf',NaN(nS,1),'dWF',NaN(nS,1),'dWR',NaN(nS,1));
for i = 1:nS                                       % model at the lateral acceleration each run reached
    Si = ulm019_roll_model(P, BarF(i), BarR(i), ay(i));
    S.rollGrad(i) = Si.rollGrad;  S.LLTDf(i) = Si.LLTDf;  S.dWF(i) = Si.dWF;  S.dWR(i) = Si.dWR;
end
Roll3D  = [M.roll]'./ay;                  RollModel = S.rollGrad(:);
LLTD3D  = [M.lltd]';                      LLTDModel = S.LLTDf(:);
dWF3D   = [M.dWF]'./ay;                   dWFModel  = S.dWF(:);
dWR3D   = [M.dWR]'./ay;                   dWRModel  = S.dWR(:);
Steer   = [M.steer]';
T = table(Setup, BarF, BarR, round(ay,3), round(Roll3D,3), round(RollModel,3), ...
          round(LLTD3D,1), round(LLTDModel,1), round(dWF3D), round(dWFModel), ...
          round(dWR3D), round(dWRModel), round(Steer,1), ...
    'VariableNames', {'Setup','BarF','BarR','LatAcc_g','Roll3D_degpg','RollModel_degpg', ...
    'FrontLT3D_pct','FrontLTModel_pct','dWF3D_Npg','dWFModel_Npg','dWR3D_Npg','dWRModel_Npg', ...
    'SteerWheel_deg'});
fprintf('\n=== Steady cornering at %.1f g: 3D multibody car vs steady-state model ===\n', ayTarget);
disp(T)

% What the bars changed (relative to no bar) - the check that the bars work as specified
dLLTD3D = LLTD3D - LLTD3D(1);   dLLTDModel = LLTDModel - LLTDModel(1);
dRoll3D = Roll3D - Roll3D(1);   dRollModel = RollModel - RollModel(1);
for i = 2:nS
    fprintf('%s: front load transfer %+.1f points (model %+.1f), roll %+.3f deg/g (model %+.3f)\n', ...
            Setup(i), dLLTD3D(i), dLLTDModel(i), dRoll3D(i), dRollModel(i));
end
writetable(T, fullfile(resDir,'fullcar_steady_vs_model.csv'));

%% Figure
barGrid = 0:50:2000;
Sg = ulm019_roll_model(P, barGrid, 0*barGrid, ayTarget);
figure('Name','ULM019 - steady cornering: 3D car vs model');
subplot(1,2,1);
plot(barGrid, Sg.LLTDf, 'LineWidth', 1.5); hold on
plot(BarF, LLTD3D, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.85 0.33 0.1]); grid on
xlabel('Front bar at the wheels (N*m/deg)'); ylabel('Front share of lateral load transfer (%)');
legend('Steady-state model','3D multibody car','Location','southeast');
title(sprintf('Balance at %.1f g', ayTarget));
subplot(1,2,2);
plot(barGrid, Sg.rollGrad, 'LineWidth', 1.5); hold on
plot(BarF, Roll3D, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.85 0.33 0.1]); grid on
xlabel('Front bar at the wheels (N*m/deg)'); ylabel('Roll gradient (deg/g)');
legend('Steady-state model','3D multibody car','Location','northeast');
title('Body roll');
exportgraphics(gcf, fullfile(resDir,'fullcar_steady_vs_model.png'));
fprintf('\nSaved fullcar_steady_vs_model.csv and .png to %s\n\n', resDir);

% ======================================================================
function m = steadyWindow(out, window, straight)
% Averages over the part of the run between window(1) and window(2) metres along the course;
% roll and load differences are taken relative to the entry straight (removes any static offset)
logs = out.logsout_sm_car;
vb = logs.get('VehBus').Values;   db = logs.get('DrvBus').Values;
t  = vb.World.vx.Time;
t  = unique(t);
d  = resample1(db.Reference.dist, t);
sel = d >= window(1) & d <= window(2);
st  = d >= straight(1) & d <= straight(2);
m = struct('ok',true,'msg',"",'v',NaN,'ay',NaN,'roll',NaN,'dWF',NaN,'dWR',NaN,'lltd',NaN,'steer',NaN);
if nnz(sel) < 10
    vEnd = hypot(vb.World.vx.Data(end), vb.World.vy.Data(end));
    m.ok  = false;
    m.msg = sprintf(['Run ended at t = %.1f s, %.0f m along the course, speed %.1f m/s - before the ' ...
                     'measuring lap (%.0f-%.0f m). See the path figure.'], t(end), max(d), vEnd, window(1), window(2));
    return
end
sq  = @(ts) resample1(ts, t);
v   = hypot(sq(vb.World.vx), sq(vb.World.vy));
r   = sq(vb.World.nYaw);
Fz  = [sq(vb.Chassis.WhlL1.Fz) sq(vb.Chassis.WhlR1.Fz) sq(vb.Chassis.WhlL2.Fz) sq(vb.Chassis.WhlR2.Fz)];
Fz0 = mean(abs(Fz(st,:)), 1);                % static loads on the straight
ax0 = [mean(Fz0(1:2)) mean(Fz0(1:2)) mean(Fz0(3:4)) mean(Fz0(3:4))];
Fz  = abs(Fz(sel,:)) - Fz0 + ax0;            % static left/right difference removed
m.v     = mean(v(sel));
m.ay    = abs(mean(v(sel).*r(sel)))/9.81;
rl  = sq(vb.World.aRoll);
m.roll  = abs(rad2deg(mean(rl(sel)) - mean(rl(st))));
m.dWF   = abs(mean(Fz(:,1) - Fz(:,2)))/2;     % outside minus inside, per wheel
m.dWR   = abs(mean(Fz(:,3) - Fz(:,4)))/2;
m.lltd  = 100*m.dWF/(m.dWF + m.dWR);
try
    sw = resample1(db.aSteerWheel, t);
    m.steer = abs(rad2deg(mean(sw(sel)) - mean(sw(st))));
catch
    m.steer = NaN;                                % steering signal not in this template version
end
end

function y = resample1(ts, t)
% Logged signal on the time base t (variable-step logs can repeat time points)
[tu, iu] = unique(ts.Time);
d = squeeze(ts.Data);
y = interp1(tu, d(iu), t, 'linear', 'extrap');
end
