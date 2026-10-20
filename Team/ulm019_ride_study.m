%% ulm019_ride_study.m
% Anti-roll bar study, part 2: do softer front springs (made possible by a front bar) keep
% the front tyre better loaded? Quarter-car ride model with the real Öhlins TTX25 C12/R12
% curves, swept over every low-speed click setting so each option is compared at its BEST damping.
%
% Needs: Team/Dampers/ULM019_TTX25_damper_data.xlsx, Team/Results/ULM019/knc_front_template_metrics.csv
%        and roll_softer_springs_options.csv (from ulm019_roll_baseline.m)
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_ride_study.m'))

%% Settings you may change
speed     = 15;                          % m/s (about 54 km/h, typical FS average speed)
fOption   = 3.3;                         % Hz, front ride frequency of the softer-spring option
clicksSet = [0 2 4 6 10 15 25];          % LS clicks from fully closed (HS 4.3 turns)
roadLen   = 80;                          % m of random road per run
dt        = 2.5e-4;                      % s

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');

%% 1. Front corner data
[~, Car] = ulm019_build_vehicle();
F   = readtable(fullfile(resDir,'knc_front_template_metrics.csv'),'TextType','string');
vF  = @(n) F.Values(F.Names==n);
Opt = readtable(fullfile(resDir,'roll_softer_springs_options.csv'));
iO  = find(abs(Opt.RideF_Hz - fOption) < 1e-6, 1);
if isempty(iO), error('No %.1f Hz option in roll_softer_springs_options.csv - rerun ulm019_roll_baseline.m', fOption); end
barF = Opt.BarF_Nmdeg(iO);                                  % N*m/deg at the wheels
D    = ulm019_damper_table();

ms = Car.cornerSprung_kg(1);   mu = Car.unsprung_kg(1);   kt = Car.tyreK_Npmm*1e3;
MR = abs(vF("Spring Ratio"));  tF = Car.trackCP_mm(1)/1e3;
base = struct('ms',ms,'mu',mu,'kt',kt,'MR',MR,'D',D, ...
              'xBump', Car.damperTravelF_mm(1)/MR/1e3, 'xReb', -Car.damperTravelF_mm(2)/MR/1e3);
kwToday = vF("Suspension Rate")*1e3;                        % N/m, measured in the K&C rig
kwOpt   = 1/(1/((2*pi*fOption)^2*ms) - 1/kt);              % N/m for the target ride frequency
kBar    = barF*180/pi/tF^2;                                 % bar rate felt by ONE wheel (one-sided input)
cfg = struct('name', {sprintf('Today (%.2f Hz)', sqrt(1/(1/kwToday+1/kt)/ms)/(2*pi)), ...
                      sprintf('%.1f Hz springs', fOption), ...
                      sprintf('%.1f Hz + %.0f N*m/deg front bar, one-sided', fOption, barF)}, ...
             'kw',   {kwToday, kwOpt, kwOpt + kBar});
fprintf('\nFront wheel rates: today %.1f, option %.1f, option + bar on one wheel %.1f N/mm\n', ...
        kwToday/1e3, kwOpt/1e3, (kwOpt+kBar)/1e3);

%% 2. Roads
roads = {ulm019_road('iso8608', speed, dt, struct('class','A','length',roadLen,'seed',1)), ...
         ulm019_road('iso8608', speed, dt, struct('class','B','length',roadLen,'seed',2)), ...
         ulm019_road('bump',    speed, dt, struct('height',0.015,'bumpLength',0.3))};

%% 3. Sweep: configuration x clicks x road
nC = numel(cfg);  nK = numel(clicksSet);  nR = numel(roads);
LV = zeros(nC,nK,nR);  ACC = LV;  MINL = LV;  AIR = LV;  TRV = LV;
fprintf('Running %d simulations...\n', nC*nK*nR);
for c = 1:nC
    for k = 1:nK
        p = base;  p.kw = cfg(c).kw;  p.clicks = clicksSet(k);
        for r = 1:nR
            m = ulm019_quartercar(p, roads{r}).metrics;
            LV(c,k,r) = m.LoadVarRMS_pct;  ACC(c,k,r) = m.BodyAccRMS;  MINL(c,k,r) = m.MinLoad_pct;
            AIR(c,k,r) = m.Airborne_s;     TRV(c,k,r) = max(m.BumpUsed_mm, -m.ReboundUsed_mm);
        end
    end
end

%% 4. Results
[bestLV, kBest] = min(LV(:,:,1), [], 2);                    % best clicks on the smooth (class A) road
fprintf('\n=== Front tyre-load variation (RMS, %% of static load), each option at its best clicks ===\n');
fprintf('%-46s %8s %10s %10s %12s %12s\n', 'Configuration', 'Clicks', 'Road A', 'Road B', 'Body acc A', 'Travel A');
for c = 1:nC
    fprintf('%-46s %8d %9.2f%% %9.2f%% %9.2f m/s2 %9.1f mm\n', cfg(c).name, clicksSet(kBest(c)), ...
            LV(c,kBest(c),1), LV(c,kBest(c),2), ACC(c,kBest(c),1), TRV(c,kBest(c),1));
end
fprintf('\nSofter springs vs today (best vs best, road A): tyre-load variation %+.1f%%, body acceleration %+.1f%%\n', ...
        100*(bestLV(2)/bestLV(1)-1), 100*(ACC(2,kBest(2),1)/ACC(1,kBest(1),1)-1));
fprintf('With the bar on a one-sided input: %+.1f%% (left/right road inputs are partly correlated,\n', 100*(bestLV(3)/bestLV(1)-1));
fprintf('  so the real effect lies between the two rows)\n');
k4 = find(clicksSet==4, 1);
if ~isempty(k4)
    fprintf('Damping alone: today''s springs at 4 clicks give %.2f%%, at %d clicks %.2f%% (%+.1f%%)\n', ...
            LV(1,k4,1), clicksSet(kBest(1)), bestLV(1), 100*(bestLV(1)/LV(1,k4,1)-1));
end

figure('Name','ULM019 front - ride: tyre-load variation vs damper clicks');
subplot(1,2,1);
for c = 1:nC, plot(clicksSet, LV(c,:,1), '-o', 'LineWidth', 1.5); hold on; end
grid on; xlabel('LS clicks from fully closed (0 = stiffest)'); ylabel('Tyre-load variation RMS (% static)');
title(sprintf('Smooth asphalt (ISO 8608 A), %d m/s', speed)); legend({cfg.name}, 'Location','best');
subplot(1,2,2);
for c = 1:nC, plot(clicksSet, ACC(c,:,1), '-o', 'LineWidth', 1.5); hold on; end
grid on; xlabel('LS clicks from fully closed (0 = stiffest)'); ylabel('Body acceleration RMS (m/s^2)');
title('Body motion (same road)');

figure('Name','ULM019 front - 15 mm bump at best clicks');
for c = 1:nC
    p = base;  p.kw = cfg(c).kw;  p.clicks = clicksSet(kBest(c));
    o = ulm019_quartercar(p, roads{3});
    plot(o.t - 2, 100*o.Ft/o.Fz0, 'LineWidth', 1.5); hold on
end
grid on; xlim([-0.05 0.4]); xlabel('Time after the bump starts (s)'); ylabel('Tyre load (% of static)');
title(roads{3}.name); legend({cfg.name}, 'Location','best');

%% 5. Save
names = repmat(string({cfg.name})', 1, nK)';  clk = repmat(clicksSet', 1, nC);
Res = table(names(:), clk(:), reshape(permute(LV(:,:,1),[2 1]),[],1), reshape(permute(LV(:,:,2),[2 1]),[],1), ...
            reshape(permute(ACC(:,:,1),[2 1]),[],1), reshape(permute(MINL(:,:,3),[2 1]),[],1), ...
            reshape(permute(AIR(:,:,3),[2 1]),[],1), ...
            'VariableNames', {'Config','LSclicks','LoadVarA_pct','LoadVarB_pct','BodyAccA_mps2','BumpMinLoad_pct','BumpAirborne_s'});
writetable(Res, fullfile(resDir,'ride_front_click_sweep.csv'));
fprintf('\nSaved ride_front_click_sweep.csv to %s\n', resDir);
fprintf(['Limits: quarter-car (no pitch/heave coupling), linear tyre, damper = generic C12/R12 dyno data\n' ...
         '(not your dampers), click settings swept because the car''s real settings are not known yet.\n\n']);
