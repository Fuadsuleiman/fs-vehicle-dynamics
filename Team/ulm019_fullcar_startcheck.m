%% ulm019_fullcar_startcheck.m
% Full-car step 2d, test 0: start the 3D car on the road, not above it.
%
% The template places the car about 0.11 m above the road. For the first 0.15 s the tyres
% carry nothing, then the car lands (about 4 kN per tyre) and bounces for about a second
% (see fullcar_settle.png). Steady results are unaffected, but it would spoil the videos and
% a Hockenheim lap that starts at 23 m/s.
%   Pass 1  the old start: measures where the body settles (height and pitch) and saves it
%           to fullcar_start_offset.csv. From then on ulm019_fullcar_prepare starts every
%           run (every event, every bar or spring setting) at that height.
%   Pass 2  confirms: the tyres carry the car from the first instant and nothing drops.
%   Pass 3  only if pass 2 still needs a small correction.
% Today's car (no bars), skidpad entry straight at a steady 1 m/s, 3 s per pass.
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_startcheck.m'))

root    = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir  = fullfile(root,'Team','Results','ULM019');
offFile = fullfile(resDir,'fullcar_start_offset.csv');
mdl     = 'sm_car';
g       = 9.81;
setup   = struct('barF',0,'barR',0);
if isfile(offFile), delete(offFile); end          % pass 1 = the template's own start

R = {};  off = [0 0];  ok = false;
for pass = 1:3
    [~, Car, B] = ulm019_fullcar_prepare(mdl, 'Skidpad', setup, struct('torqueVectoring',false));
    Maneuver = evalin('base','Maneuver');
    Maneuver.Trajectory.vx.Value(:) = Maneuver.Trajectory.vx.Value(1);   % hold 1 m/s
    assignin('base','Maneuver',Maneuver);
    set_param(mdl,'StopTime','3');
    fprintf('\nPass %d (start offset %+.1f mm, %+.3f deg): 3 s rolling at 1 m/s...\n', ...
            pass, 1e3*B.startOffset(1), rad2deg(B.startOffset(2)));
    t0 = tic;
    S  = grab(sim(mdl,'ReturnWorkspaceOutputs','on'), Car.mass_kg*g);
    R{end+1} = S; %#ok<SAGROW>
    fprintf('  Done in %.0f s. Tyres carry %.0f %% of the weight at the start, at least %.0f %% throughout.\n', ...
            toc(t0), S.loadFirst, S.loadMin);
    fprintf('  Body moves %.1f mm in the first second; settles %+.1f mm, %+.3f deg from its start.\n', ...
            S.zSpan, 1e3*S.dz, rad2deg(S.dp));
    fprintf('  Slow creep from 1.5 s to the end: body %+.1f mm, wheel centres %+.1f mm.\n', S.creep, S.creepWC);

    if pass > 1
        ok = abs(S.loadFirst - 100) < 10 && S.loadMin > 80 && S.zSpan < 5 && ...
             abs(S.dz) < 0.005 && abs(rad2deg(S.dp)) < 0.05;
        if ok || pass == 3, break, end
    end
    % Offset = where the body settled, measured from the template's start (pass 1). After
    % pass 2 the sign check tells whether Init uses the same sign convention as the logs.
    zSet = S.z0 + S.dz - R{1}.z0;   pSet = S.p0 + S.dp - R{1}.p0;
    if pass == 1
        off = [zSet pSet];
    else
        sz = sign((S.z0 - R{1}.z0)*off(1));  sp = sign((S.p0 - R{1}.p0)*off(2));
        if sz == 0, sz = 1; end
        if sp == 0, sp = 1; end
        off = [sz*zSet sp*pSet];
    end
    writetable(table(string(datetime('now')), off(1), off(2), ...
        'VariableNames', {'Date','dz_m','dPitch_rad'}), offFile);
end
close_system(mdl, 0);                              % never save the template model

%% Summary and figure
Pass = (1:numel(R))';
StartLoad_pct = cellfun(@(s) round(s.loadFirst), R)';
MinLoad_pct   = cellfun(@(s) round(s.loadMin), R)';
Move1s_mm     = cellfun(@(s) round(s.zSpan,1), R)';
Settle_mm     = cellfun(@(s) round(1e3*s.dz,1), R)';
Pitch_deg     = cellfun(@(s) round(rad2deg(s.dp),3), R)';
Creep_mm      = cellfun(@(s) round(s.creep,1), R)';
disp(table(Pass, StartLoad_pct, MinLoad_pct, Move1s_mm, Settle_mm, Pitch_deg, Creep_mm))

figure('Name','ULM019 - start check');
cols = lines(numel(R));  leg = "Pass " + string(Pass) + ["  (template start)"; repmat("  (settled start)", numel(R)-1, 1)];
subplot(3,1,1); hold on
for k = 1:numel(R), plot(R{k}.t, R{k}.load, 'Color', cols(k,:), 'LineWidth', 1.2); end
grid on; ylabel('Tyre load (% of weight)'); legend(leg, 'Location','northeast'); ylim([0 400]);
title('Start check: the car should carry its weight from t = 0 and not move');
subplot(3,1,2); hold on
for k = 1:numel(R), plot(R{k}.tw, 1e3*(R{k}.z - R{1}.z0), 'Color', cols(k,:), 'LineWidth', 1.2); end
grid on; ylabel('Body height (mm)');
subplot(3,1,3); hold on
for k = 1:numel(R), plot(R{k}.tw, rad2deg(R{k}.p - R{1}.p0), 'Color', cols(k,:), 'LineWidth', 1.2); end
grid on; ylabel('Pitch (deg)'); xlabel('Time (s)');
exportgraphics(gcf, fullfile(resDir,'fullcar_startcheck.png'));

if ok
    fprintf(['\nPASS: the car now starts on the road (offset %+.1f mm, %+.3f deg, saved to\n' ...
             'fullcar_start_offset.csv). Every later run starts there.\n\n'], 1e3*off(1), rad2deg(off(2)));
else
    fprintf(2, '\nCHECK: copy this output and the figure back to Claude.\n\n');
end

% ======================================================================
function S = grab(out, W)
% Total tyre load, body height and pitch over time, plus the numbers for the check
vb  = out.logsout_sm_car.get('VehBus').Values;
whl = ["WhlL1" "WhlR1" "WhlL2" "WhlR2"];
t = vb.Chassis.WhlL1.Fz.Time;  F = zeros(numel(t),1);  wcz = 0;
for k = 1:4
    F = F + abs(squeeze(vb.Chassis.(whl(k)).Fz.Data));
    xyz = vb.Chassis.(whl(k)).xyz;
    wcz = wcz + interp1(unique(xyz.Time), uniqueRows(xyz), vb.World.z.Time, 'linear', 'extrap')/4;
end
S.t = t;  S.load = 100*F/W;
S.loadFirst = mean(S.load(t <= t(1) + 0.02));
S.loadMin   = min(S.load);
tw = vb.World.z.Time;  z = squeeze(vb.World.z.Data);  p = squeeze(vb.World.aPitch.Data);
S.tw = tw;  S.z = z;  S.p = p;  S.z0 = z(1);  S.p0 = p(1);
last = tw >= tw(end) - 0.5;   mid = tw >= 1.5 & tw <= 2.0;
S.dz = mean(z(last)) - z(1);   S.dp = mean(p(last)) - p(1);
S.zSpan   = 1e3*(max(z(tw <= tw(1) + 1)) - min(z(tw <= tw(1) + 1)));
S.creep   = 1e3*(mean(z(last)) - mean(z(mid)));
S.creepWC = 1e3*(mean(wcz(last)) - mean(wcz(mid)));
end

function zc = uniqueRows(xyz)
% z column of a logged position, one row per unique time stamp
[~, iu] = unique(xyz.Time);
zc = xyz.Data(iu,3);
end
