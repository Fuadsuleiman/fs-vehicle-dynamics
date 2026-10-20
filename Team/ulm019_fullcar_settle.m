%% ulm019_fullcar_settle.m
% Full-car step 2b: ULM019 at rest in the full 3D vehicle model (sm_car).
%
% The car starts at its design position on the skidpad entry straight and rolls at a steady
% 1 m/s for 3 s (the template's tyre events always start rolling; a tyre model at exactly
% zero speed is numerically unreliable). If the model is right nothing moves: the four tyre
% loads add up to the sheet's 380 kg with the sheet's corner weights, and the body stays at
% design ride height. The template contains a few parts this project does not set itself;
% pass 1 measures their mass, saves it to fullcar_mass_calibration.csv and takes it off the
% body; pass 2 confirms. Today's car: no anti-roll bar, torque vectoring off.
% If the tyres lose the ground, the script runs two diagnostic cases and stops.
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_settle.m'))

root    = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir  = fullfile(root,'Team','Results','ULM019');
calFile = fullfile(resDir,'fullcar_mass_calibration.csv');
mdl     = 'sm_car';
setup   = struct('barF',0,'barR',0);
opt     = struct('torqueVectoring',false,'explorer',false);
g       = 9.81;
if isfile(calFile), delete(calFile); end          % always start from the parts list alone

KF = readtable(fullfile(resDir,'knc_front_template_metrics.csv'),'TextType','string');
KR = readtable(fullfile(resDir,'knc_rear_template_metrics.csv'), 'TextType','string');
bumpCam = [KF.Values(KF.Names=="Bump Camber") KR.Values(KR.Names=="Bump Camber")];   % deg/m

for pass = 1:2
    %% Build, configure: skidpad entry straight, constant 1 m/s
    [Vehicle, Car, B] = ulm019_fullcar_prepare(mdl, 'Skidpad', setup, opt);
    holdSpeed(mdl, 3);
    if pass == 1
        fprintf('\n=== ULM019 in the full vehicle model ===\n');
        disp(B.inventory)
        fprintf('Body inertia (estimate) [Ixx Iyy Izz] = [%g %g %g] kg*m^2\n', B.J);
        fprintf('Spring preload for design ride height: front %.0f N, rear %.0f N (at the spring)\n', B.springPreload_N);
        fprintf('Linear dampers (TTX25, %d/%d clicks, +/-0.1 m/s): front %.0f, rear %.0f N*s/m\n', ...
                B.clicks, B.damper_Nspm);
        fprintf('Anti-roll bar layout: 1 N*m/deg of bar torsion = %.0f (front) / %.0f (rear) N*m/deg at the wheels\n', ...
                B.bar(1).gain, B.bar(2).gain);
    end

    %% Simulate
    fprintf('\nPass %d: simulating 3 s rolling at 1 m/s...\n', pass);
    t0  = tic;
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    fprintf('Done in %.0f s of computer time.\n', toc(t0));
    S = measure(out, 0.5);

    %% Tyres must carry the car - otherwise diagnose and stop
    if sum(S.Fz) < 0.5*Car.mass_kg*g
        fprintf(2, '\nThe tyres are not carrying the car (total %.0f N of %.0f N).\n', sum(S.Fz), Car.mass_kg*g);
        plotTrace(S, 'ULM019 (C16 tyre)');
        fprintf('Diagnostics: same car on the template tyre, then the template car itself (2 s each)...\n');
        [~] = ulm019_fullcar_prepare(mdl, 'Skidpad', setup, setfield(opt,'tirName','fsae190_50R10.tir')); %#ok<SFLD>
        holdSpeed(mdl, 2);
        SA = measure(sim(mdl,'ReturnWorkspaceOutputs','on'), 0.3);
        evalin('base','Vehicle_data_dwpullrod;');
        sm_car_config_vehicle(mdl, true);  sm_car_config_maneuver(mdl, 'Skidpad');  holdSpeed(mdl, 2);
        ST = measure(sim(mdl,'ReturnWorkspaceOutputs','on'), 0.3);
        plotTrace(SA, 'ULM019 (template tyre)');  plotTrace(ST, 'Template car');
        Case = ["ULM019, C16 tyre"; "ULM019, template tyre"; "Template car"];
        LoadAtEnd_N = round([sum(S.Fz); sum(SA.Fz); sum(ST.Fz)]);
        ContactLost_s = [S.tLost; SA.tLost; ST.tLost];
        disp(table(Case, LoadAtEnd_N, ContactLost_s))
        fprintf('Copy this output and the three figures back to Claude.\n\n');
        close_system(mdl, 0);
        return
    end

    %% Corner loads (corrected for any small longitudinal acceleration)
    L    = Car.wheelbase_mm/1e3;
    dFax = Car.mass_kg*S.ax*Car.CG_mm(3)/1e3/L;     % load moved to the rear by acceleration, per axle
    Fz   = S.Fz + [1 1 -1 -1]*dFax/2;
    mMeas  = sum(Fz)/g;
    frMeas = 100*sum(Fz(1:2))/sum(Fz);
    xMeas  = -L*sum(Fz(3:4))/sum(Fz);               % CG, from the front axle

    Corner = ["FL";"FR";"RL";"RR";"Total";"Front share (%)"];
    Sheet  = [Car.cornerWeights(:); Car.mass_kg; 100*sum(Car.cornerWeights(1:2))/Car.mass_kg];
    Model  = [Fz(:)/g; mMeas; frMeas];
    fprintf('\nStatic corner loads, pass %d (speed %.2f m/s, accel. %+.3f m/s^2 corrected)\n', pass, S.v, S.ax);
    disp(table(Corner, round(Sheet,1), round(Model,1), round(Model - Sheet,1), ...
               'VariableNames', {'Corner','Sheet_kg','Model_kg','Difference'}))
    kt   = Car.tyreK_Npmm*1e3;
    dTyr = 1e3*((0.235 - Car.tyreRadius_m) - [mean(Fz(1:2)) mean(Fz(3:4))]/kt);   % + = wheel centre rises
    fprintf('Settling from the design position: heave %+.1f mm, pitch %+.3f deg, roll %+.3f deg\n', ...
            S.dz, S.dPitch, S.dRoll);
    fprintf('Expected from tyre squash alone: front %+.1f mm, rear %+.1f mm  (pitch %.3f deg)\n', ...
            dTyr, rad2deg(abs(dTyr(1) - dTyr(2))/1e3/L));
    % Ride height from the suspension itself: camber change / bump-camber gradient (K&C)
    travel = 1e3*(S.cam - S.cam0)./bumpCam([1 1 2 2]);                % mm of wheel travel, per corner
    fprintf('Camber FL FR RL RR: %+.3f %+.3f %+.3f %+.3f deg (start %+.3f %+.3f %+.3f %+.3f)\n', S.cam, S.cam0);
    fprintf('Suspension travel from design (from camber): FL %+.1f  FR %+.1f  RL %+.1f  RR %+.1f mm\n', travel);
    fprintf('Wheel centres moved: FL %+.1f  FR %+.1f  RL %+.1f  RR %+.1f mm (world z)\n', S.dWC);

    %% Pass 1: what the template carries on top of our parts list -> take it off the body
    mH  = mMeas - Car.mass_kg;
    mxH = mMeas*xMeas - Car.mass_kg*Car.CG_mm(1)/1e3;
    if pass == 1
        if abs(mH) < 0.3 && abs(frMeas - Sheet(end)) < 0.1
            fprintf('Mass already matches the sheet - no correction needed.\n');
            break
        end
        if abs(mH) > 30
            fprintf(2, ['\nThe 3D car is %+.0f kg off the sheet - far more than small template parts.\n' ...
                        'Not correcting. Run ulm019_fullcar_diag.m and send Claude the output.\n\n'], mH);
            close_system(mdl, 0);
            return
        end
        fprintf('Template parts not in our list: %+.1f kg -> taken off the body, rerunning.\n', mH);
        writetable(table(string(datetime('now')), mH, mxH, 'VariableNames', ...
            {'Date','hiddenMass_kg','hiddenMassMoment_kgm'}), calFile);
    end
end

%% Verdict
plotTrace(S, 'ULM019 settle check');
exportgraphics(gcf, fullfile(resDir,'fullcar_settle.png'));
settlePass = abs(mMeas - Car.mass_kg) < 0.5 && abs(frMeas - Sheet(end)) < 0.2 && ...
             max(abs(travel)) < 2 && abs(S.dRoll) < 0.05;
if settlePass
    fprintf('\nPASS: the 3D car weighs %.1f kg (%.1f %% front) and stays at design ride height.\n\n', mMeas, frMeas);
else
    fprintf('\nCHECK: copy this whole output back to Claude.\n\n');
end
close_system(mdl, 0);                              % never save the template model

% ======================================================================
function holdSpeed(mdl, tStop)
% Skidpad event, but hold the entry-straight speed (1 m/s) for the whole run
Maneuver = evalin('base','Maneuver');
Maneuver.Trajectory.vx.Value(:) = Maneuver.Trajectory.vx.Value(1);
assignin('base','Maneuver',Maneuver);
set_param(mdl,'StopTime',num2str(tStop));
end

function S = measure(out, tAvg)
% Loads, motion and camber from a run; averages over the last tAvg seconds
vb  = out.logsout_sm_car.get('VehBus').Values;
whl = ["WhlL1" "WhlR1" "WhlL2" "WhlR2"];
S.t = vb.Chassis.WhlL1.Fz.Time;
S.FzT = zeros(numel(S.t), 4);
for k = 1:4
    S.FzT(:,k) = abs(squeeze(vb.Chassis.(whl(k)).Fz.Data));
end
sel = S.t >= S.t(end) - tAvg;
S.Fz = mean(S.FzT(sel,:), 1);
lost = find(sum(S.FzT,2) < 100, 1);
S.tLost = NaN;  if ~isempty(lost), S.tLost = S.t(lost); end
sig = @(ts) squeeze(ts.Data);
z = sig(vb.World.z);  p = sig(vb.World.aPitch);  r = sig(vb.World.aRoll);
tw = vb.World.z.Time;  selw = tw >= tw(end) - tAvg;
S.zT = z;  S.pT = p;  S.tw = tw;
S.dz     = 1e3*(mean(z(selw)) - z(1));
S.dPitch = rad2deg(mean(p(selw)) - p(1));
S.dRoll  = rad2deg(mean(r(selw)) - r(1));
vx = sig(vb.World.vx);  vy = sig(vb.World.vy);  v = hypot(vx, vy);
S.v  = mean(v(selw));
S.ax = (mean(v(tw >= tw(end) - 0.1)) - mean(v(tw >= tw(end) - tAvg & tw <= tw(end) - tAvg + 0.1)))/(tAvg - 0.1);
lm = @(ts) lastMean(ts, tAvg);
camSig = {vb.Chassis.SuspA1.WhlL.aCamber, vb.Chassis.SuspA1.WhlR.aCamber, ...
          vb.Chassis.SuspA2.WhlL.aCamber, vb.Chassis.SuspA2.WhlR.aCamber};
S.cam  = cellfun(lm, camSig);
S.cam0 = cellfun(@(ts) ts.Data(1), camSig);
S.camT = camSig;
S.dWC = zeros(1,4);  S.wcT = cell(1,4);
for k = 1:4
    xyz = vb.Chassis.(whl(k)).xyz;  zk = xyz.Data(:,3);
    S.dWC(k) = 1e3*(mean(zk(xyz.Time >= xyz.Time(end) - tAvg)) - zk(1));
    S.wcT{k} = [xyz.Time, 1e3*(zk - zk(1))];
end
end

function v = lastMean(ts, tAvg)
t = ts.Time;  d = squeeze(ts.Data);
v = mean(d(t >= t(end) - tAvg));
end

function plotTrace(S, name)
figure('Name', ['Settle diagnostic - ' name]);
subplot(4,1,1); plot(S.t, S.FzT); grid on; ylabel('Tyre load (N)'); legend('FL','FR','RL','RR'); title(name);
subplot(4,1,2); plot(S.tw, 1e3*(S.zT - S.zT(1)), 'k', 'LineWidth', 1.5); hold on
if isfield(S,'wcT'), for k = 1:4, plot(S.wcT{k}(:,1), S.wcT{k}(:,2)); end, end
grid on; ylabel('Height change (mm)'); legend('body ref.','WC FL','WC FR','WC RL','WC RR');
subplot(4,1,3); plot(S.tw, rad2deg(S.pT - S.pT(1))); grid on; ylabel('Pitch (deg)');
subplot(4,1,4);
if isfield(S,'camT'), for k = 1:4, ts = S.camT{k}; plot(ts.Time, squeeze(ts.Data) - ts.Data(1)); hold on; end, end
grid on; ylabel('Camber change (deg)'); xlabel('Time (s)'); legend('FL','FR','RL','RR');
end
