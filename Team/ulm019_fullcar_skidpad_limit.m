%% ulm019_fullcar_skidpad_limit.m
% Full-car step 2d, test 1: skidpad limit for anti-roll bar setups.
%
% Round 1 (front-bar setups) showed the 3D car is front-limited: tyre aligning moments and the
% steering angle make the front axle do ~49% of the cornering work at the skidpad, not the 45.3%
% front weight. Round 2 tests the rear bar alone. The driver now gets the true path heading
% (the template's skidpad heading lags the tangent by 15 deg, so the car ran ~1.4 m wide) and a
% firmer line-holding gain, so it drives the real 9.125 m line.
%
% Each setup drives the skidpad's left circle (9.125 m centre line) in the 3D car: one lap at
% 6 m/s, then four laps with the target speed rising so the lateral acceleration needed goes
% from 0.4 g to 2.0 g (under 0.1 g/s, close to steady state all the way). The driver model
% follows the line and the speed; past the grip limit the car can no longer hold the radius and
% runs wide. Torque vectoring off; springs, dampers, tyres, geometry and mass are identical in
% every run - only the bars change.
%
% For each setup:
%   - peak lateral g, and the lateral g at which the car is 0.75 m off the line
%   - which axle saturates first at the peak (front minus rear slip angle, + = understeer)
%   - understeer curve: steering-wheel angle against lateral g, and its gradient (0.5-1.0 g)
%   - body slip, roll, front share of the lateral load transfer
% Also the front axle's share of the cornering force (body frame) at 1 g and at the peak.
% The old fast model (front share = front weight) is printed alongside for comparison.
%
% The raw signals of every run are saved first (skidpad_limit_raw.mat); the analysis runs from
% that file. Set rerun = false to re-analyse without simulating again.
% Saves skidpad_limit_raw.mat, skidpad_limit_summary.csv and skidpad_limit.png.
% About 2-3 minutes per setup.
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_skidpad_limit.m'))

%% Settings
rerun  = true;              % true: simulate again; false: analyse the saved runs (no simulation)
tag    = 'round2';          % file names: skidpad_limit_<tag>_raw.mat, ..._summary.csv, .png
setups = { % name                     front bar  rear bar  (N*m/deg at the wheels)
    'Today (no bars)'                 0          0
    'Front 400 (old pick)'            400        0
    'Rear 300'                        0          300
    'Rear 600'                        0          600
    'Rear 1000'                       0          1000
    'Rear 1500'                       0          1500 };
stanleyGain = 3;            % driver's line-holding gain (template 1: runs ~v*tan(front slip) wide)
Rc       = 9.125;           % skidpad centre-line radius, m
ayRamp   = [0.4 2.0];       % g at the start and end of the ramp
nRamp    = 4;               % laps of ramp, after one lap at 6 m/s
lineTol  = 0.75;            % m: 'holding the line' (lane 3 m wide, car about 1.4 m)
fitRange = [0.5 1.0];       % g: linear range for the gradients

root    = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir  = fullfile(root,'Team','Results','ULM019');
rawFile = fullfile(resDir,['skidpad_limit_' tag '_raw.mat']);
mdl     = 'sm_car';
g       = 9.81;
nS      = size(setups,1);

%% 1. Simulate (or load the saved runs)
if rerun || ~isfile(rawFile)
    Raw = cell(nS,1);
    for i = 1:nS
        setup = struct('barF',setups{i,2},'barR',setups{i,3});
        [~, Car, B] = ulm019_fullcar_prepare(mdl, 'Skidpad', setup, struct('torqueVectoring',false));
        [Maneuver, dRamp] = limitTrajectory(evalin('base','Maneuver'), Rc, ayRamp, nRamp, g);
        assignin('base','Maneuver',Maneuver);
        Driver = evalin('base','Driver');
        Driver.Lateral.Stanley.NForward.Value = stanleyGain;
        assignin('base','Driver',Driver);
        if i == 1
            try, fprintf('Driver: %s lateral control, line-holding gain %g\n', Driver.Lateral.class.Value, stanleyGain); catch, end
        end
        set_param(mdl,'StopTime','60');            % ends at the end of the last lap (xMax)
        fprintf('\n[%d/%d] %s: limit run on the %.3f m circle...\n', i, nS, setups{i,1}, Rc);
        t0 = tic;
        try
            out = sim(mdl,'ReturnWorkspaceOutputs','on');
            Raw{i} = grabRaw(out);
            fprintf('Done in %.0f s of computer time (%.0f m along the course).\n', toc(t0), max(Raw{i}.d));
        catch err
            Raw{i} = struct('failed', err.message);
            fprintf(2, '  Run failed: %s\n', err.message);
        end
        Raw{i}.name = setups{i,1};  Raw{i}.barF = setups{i,2};  Raw{i}.barR = setups{i,3};
        Raw{i}.dRamp = dRamp;  Raw{i}.xCG = Car.CG_mm(1)/1e3;  Raw{i}.B = B;
        Raw{i}.L = Car.wheelbase_mm/1e3;  Raw{i}.track = Car.trackCP_mm/1e3;
    end
    close_system(mdl, 0);                          % never save the template model
    save(rawFile, 'Raw', 'setups', 'Rc', 'ayRamp', 'nRamp', 'lineTol', 'stanleyGain', '-v7');
    fprintf('\nRaw signals saved to %s\n', rawFile);
else
    S0 = load(rawFile);  Raw = S0.Raw;  setups = S0.setups;  nS = numel(Raw);
    fprintf('\nRe-analysing the saved runs in %s\n', rawFile);
end

%% 2. Analyse
Run = cell(nS,1);
for i = 1:nS
    if isfield(Raw{i}, 'failed')
        Run{i} = struct('ok', false, 'msg', "simulation failed: " + Raw{i}.failed);
    else
        Run{i} = ulm019_skidpad_limit_analyse(Raw{i}, Rc, lineTol, fitRange, g);
    end
    r = Run{i};
    if r.ok
        fprintf('%-22s peak %.3f g (%s), 0.75 m off the line at %.3f g; front share %.1f %% at the peak\n', ...
                setups{i,1}, r.ayPeak, r.limitedBy, r.ayLine, r.shareFPeak);
    else
        fprintf(2, '%-24s %s\n', setups{i,1}, r.msg);
    end
end

%% 3. Fast model for the same setups
root = currentProject().RootFolder;                % (the template clears 'root' during a run)
P  = ulm019_vehicle_params();
T  = ulm019_read_tir(fullfile(root,'Team','Tyres','C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir'));
sc = ulm019_tyre_scaling();
Mod = struct('ayMax',cell(nS,1),'limitedBy',[],'rollGrad',[],'LLTD',[]);
for i = 1:nS
    Li = ulm019_lateral_limit(P, T, sc, setups{i,2}, setups{i,3});
    Si = ulm019_roll_model(P, setups{i,2}, setups{i,3}, 1);
    Mod(i).ayMax = Li.ayMax;  Mod(i).limitedBy = Li.limitedBy;
    Mod(i).rollGrad = Si.rollGrad;  Mod(i).LLTD = Si.LLTDf;
end

%% 4. Summary table
ok = cellfun(@(r) r.ok, Run);
f  = @(name) cellfun(@(r) getf(r, name), Run);
Setup = string(setups(:,1));
PeakG_3D        = round(f('ayPeak'), 3);
OffLineG_3D     = round(f('ayLine'), 3);
MaxG_oldModel   = round([Mod.ayMax]', 3);
LimitedBy_3D    = string(cellfun(@(r) getstr(r,'limitedBy'), Run, 'UniformOutput', false));
LimitedBy_oldModel = string({Mod.limitedBy}');
FrontShare1g_pct   = round(f('shareF1g'), 1);
FrontSharePeak_pct = round(f('shareFPeak'), 1);
SkidpadTime_s   = round(2*pi*Rc./sqrt(f('ayLine')*g*Rc), 2);
SteerGrad_degpg = round(f('steerGrad'), 1);
USgrad_degpg    = round(f('usGrad'), 2);
Roll3D_degpg    = round(f('rollGrad'), 3);
RollModel_degpg = round([Mod.rollGrad]', 3);
LLTD3D_1g       = round(f('lltd1g'), 1);
LLTDModel       = round([Mod.LLTD]', 1);
BodySlipPeak_deg = round(f('betaPeak'), 2);
S = table(Setup, PeakG_3D, OffLineG_3D, LimitedBy_3D, FrontShare1g_pct, FrontSharePeak_pct, ...
          MaxG_oldModel, LimitedBy_oldModel, SkidpadTime_s, SteerGrad_degpg, USgrad_degpg, ...
          Roll3D_degpg, RollModel_degpg, LLTD3D_1g, LLTDModel, BodySlipPeak_deg);
fprintf('\n=== Skidpad limit, 3D car (torque vectoring off) vs fast model ===\n');
disp(S)
fprintf(['PeakG = highest lateral g reached (the car may already be running wide). OffLineG = lateral g\n' ...
         'when the car is %.2f m off the line; SkidpadTime = one lap of the %.3f m circle at that g.\n' ...
         'SteerGrad = steering-wheel deg per g, USgrad = front minus rear slip angle per g (understeer\n' ...
         'gradient), both fitted %.1f-%.1f g. FrontShare = front axle share of the cornering force\n' ...
         '(weight split: 45.3 %%). Old model: steady state, front share = weight split, no aligning\n' ...
         'moments or steering-angle effects, no drive force.\n\n'], ...
         lineTol, Rc, fitRange);
writetable(S, fullfile(resDir,['skidpad_limit_' tag '_summary.csv']));

%% 5. Figure: everything against lateral g, one colour per setup
if any(ok)
    figure('Name','ULM019 - skidpad limit', 'Position', [80 80 1300 720]);
    cols = lines(nS);
    ttl = {'Steering-wheel angle (deg)', 'Front minus rear slip angle (deg)  (+ = understeer)', ...
           'Body slip, nose into the turn (deg)', 'Body roll (deg)', 'Front share of load transfer (%)', ...
           'Distance off the line (m)  (+ = wide)'};
    fld = {'steer','dAlpha','beta','roll','lltd','eRel'};
    for p = 1:6
        subplot(2,3,p); hold on; grid on
        for i = find(ok)'
            r = Run{i};  k = r.kPlot;
            plot(r.ay(k), r.(fld{p})(k), 'Color', cols(i,:), 'LineWidth', 1.3);
        end
        for i = find(ok)'
            r = Run{i};
            plot(r.ayPeak, r.(fld{p})(r.kPeak), 'd', 'MarkerSize', 7, 'MarkerFaceColor', cols(i,:), ...
                 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
            if ~isnan(r.ayLine)
                plot(r.ayLine, r.(fld{p})(r.kLine), 'o', 'MarkerSize', 7, 'MarkerFaceColor', 'w', ...
                     'MarkerEdgeColor', cols(i,:), 'LineWidth', 1.5, 'HandleVisibility', 'off');
            end
        end
        xlim([0.3 2.0]);  xlabel('Lateral acceleration (g)');  title(ttl{p});
        if p == 5, ylim([35 70]); end
        if p == 6, yline([-lineTol lineTol], '--', 'HandleVisibility', 'off'); end
    end
    subplot(2,3,1); legend(Setup(ok), 'Location', 'northwest');
    sgtitle('ULM019 skidpad limit, 3D car (diamond = peak g, circle = 0.75 m off the line)');
    exportgraphics(gcf, fullfile(resDir,['skidpad_limit_' tag '.png']));
end
fprintf('Saved skidpad_limit_%s_raw.mat, _summary.csv and .png to %s\n\n', tag, resDir);

% ======================================================================
function [M, dRamp] = limitTrajectory(M, Rc, ayRamp, nRamp, g)
% Template entry + its two left laps, extended to 1 + nRamp laps of the same circle
% (centre (0, Rc)), 15 deg between points like the template. Speed: template entry,
% 6 m/s for lap 1, then lateral g rising linearly with distance from ayRamp(1) to ayRamp(2).
% Ends with a 50 m exit straight like the template: the driver searches for its place on
% the path within 10 points either side of the last one, wrapping from the first point to
% the last, so the last points must lie far from the entry straight.
Tr = M.Trajectory;
d  = Tr.xTrajectory.Value(:)';  x = Tr.x.Value(:)';  y = Tr.y.Value(:)';
yw = Tr.aYaw.Value(:)';         v = Tr.vx.Value(:)';
chord = 2*Rc*sind(7.5);
k  = find(d <= 50 + 48*chord + 1e-3);              % entry + two laps (up to theta = 720 deg)
d = d(k);  x = x(k);  y = y(k);  yw = yw(k);  v = v(k);
th  = (720 + (15:15:360*(nRamp - 1)))*pi/180;      % the extra laps
xn  = Rc*sin(th);  yn = Rc - Rc*cos(th);
x = [x xn];  y = [y yn];  yw = [yw th];
% True path heading on the circle: the template's skidpad heading lags the tangent by 15 deg,
% which makes the driver hold a steady ~1.4 m offset to the outside
c = d > 50;                                        % circle points (entry straight ends at d = 50)
yw(c) = unwrap(atan2(x(c), Rc - y(c)));
d = [d d(end) + cumsum(hypot(diff([x(numel(k)) xn]), diff([y(numel(k)) yn])))];
dRamp = 50 + 24*chord;                             % end of lap 1
dEnd  = d(end);                                    % end of the last lap, back at (0, 0)
v(numel(k)+1:numel(d)) = 0;
on = d > 50;
v(on & d <= dRamp) = 6;
r  = d > dRamp;
ay = ayRamp(1) + diff(ayRamp)*(d(r) - dRamp)/(dEnd - dRamp);
v(r) = sqrt(ay*g*Rc);
% Exit straight (x = 1 ... 50 m along y = 0), heading back to straight ahead
nx  = 50;  thE = th(end);
x  = [x 1:nx];  y = [y zeros(1,nx)];
yw = [yw thE*ones(1, nx)];
v  = [v linspace(v(end), 1, nx)];
d  = [d dEnd + (1:nx)];
Tr.xTrajectory.Value = d;  Tr.x.Value = x;  Tr.y.Value = y;  Tr.aYaw.Value = yw;
Tr.vx.Value = v;  Tr.z.Value = zeros(size(d));
M.Trajectory = Tr;
M.xMax.Value = dEnd;                               % stop at the end of the last lap
end

function R = grabRaw(out)
% The signals the analysis needs, on a 50 Hz grid. Yaw is unwrapped BEFORE resampling
% (resampling across a +/-180 deg wrap would create a false glitch).
logs = out.logsout_sm_car;
vb = logs.get('VehBus').Values;   db = logs.get('DrvBus').Values;
tr = vb.World.vx.Time;
R.t = (tr(1):0.02:tr(end))';
rs = @(ts) resampleTs(ts, R.t);
R.d  = rs(db.Reference.dist);
R.x  = rs(vb.World.x);   R.y  = rs(vb.World.y);
R.vx = rs(vb.World.vx);  R.vy = rs(vb.World.vy);
[tu, iu] = unique(vb.World.aYaw.Time);
yw = squeeze(vb.World.aYaw.Data);  yw = unwrap(yw(iu));
R.yaw  = interp1(tu, yw, R.t, 'linear', 'extrap');
R.nYaw = rs(vb.World.nYaw);
R.roll = rs(vb.World.aRoll);
try
    R.steer = rs(db.aSteerWheel);
catch
    R.steer = NaN(size(R.t));                      % steering signal not in this template version
end
whl = ["WhlL1" "WhlR1" "WhlL2" "WhlR2"];
for w = 1:4
    W = vb.Chassis.(whl(w));
    R.Fz(:,w) = rs(W.Fz);  R.Fy(:,w) = rs(W.Fy);  R.Fx(:,w) = rs(W.Fx);  R.aSlip(:,w) = rs(W.aSlip);
end
end

function y = resampleTs(ts, t)
[tu, iu] = unique(ts.Time);
d = squeeze(ts.Data);
if size(d,1) ~= numel(ts.Time), d = d.'; end
y = interp1(tu, d(iu,:), t, 'linear', 'extrap');
end

function v = getf(r, name)
if r.ok && isfield(r, name), v = r.(name); else, v = NaN; end
end

function s = getstr(r, name)
if r.ok && isfield(r, name), s = r.(name); else, s = 'no result'; end
end
