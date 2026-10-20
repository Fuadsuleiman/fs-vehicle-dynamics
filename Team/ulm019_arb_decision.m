%% ulm019_arb_decision.m
% Anti-roll bar study, part 3 (decision): do we need a bar on ULM019, and what does it buy?
% Uses the Continental C16 205/470 R13 tyre (MF 5.2, 80 kPa) with Continental's exemplary
% scaling to FS track grip, the validated K&C results and the TTX25 damper curves.
%
% For each candidate setup:  cornering limit (max lateral g, which axle saturates first),
% balance (front share of lateral load transfer), roll, ride frequency and tyre-load variation.
% Bar sizes marked 'best' are chosen to maximise the cornering limit.
%
% Needs: Team/Tyres/C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir, Team/Dampers/...xlsx,
%        K&C results from ulm019_knc_front.m and ulm019_knc_rear.m
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_arb_decision.m'))

%% Settings you may change
tirFile = 'C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir';
sc = struct('LMUY',0.77,'LEY',0.55,'LCY',0.98,'LGAY',0.8);   % Continental: operating temperature
lbin = 5.7101;                                               % lb/in per N/mm
cands = { % name                               front lb/in  rear lb/in  front bar   rear bar
    'Today (no bar)'                            350          350        0           0
    'Softer rear springs (no bar)'              350          225        0           0
    'Softest rear springs (no bar)'             350          200        0           0
    'Today springs + front bar'                 350          350        'best'      0
    'Softer springs + front bar'                300          250        'best'      0
    'Soft springs + front bar'                  250          250        'best'      0 };
barGrid = 0:50:2000;                                         % N*m/deg at the wheels
clicks  = [4 6 10 15 25];
speed   = 15;                                                % m/s for the ride roads

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');

%% 1. Inputs
[P, Car] = ulm019_vehicle_params();
T = ulm019_read_tir(fullfile(root,'Team','Tyres',tirFile));
D = ulm019_damper_table();
opt.roads  = {ulm019_road('iso8608', speed, 2.5e-4, struct('class','A','length',80,'seed',1)), ...
              ulm019_road('iso8608', speed, 2.5e-4, struct('class','B','length',80,'seed',2))};
opt.clicks = clicks;
fprintf('\nTyre: %s (FNOMIN %.0f N, vertical stiffness %.1f N/mm)\n', tirFile, T.FNOMIN, T.VERTICAL_STIFFNESS/1e3);
if abs(T.VERTICAL_STIFFNESS/1e3 - Car.tyreK_Npmm) > 1
    warning('Input sheet tyre stiffness (%.1f N/mm) differs from the tyre file (%.1f N/mm) - update the sheet.', ...
            Car.tyreK_Npmm, T.VERTICAL_STIFFNESS/1e3);
end

%% 2. Bar sweeps (balance + cornering limit only, fast)
nC = size(cands,1);
sweep = repmat(struct('ay',[],'margin',[],'LLTD',[],'barUS',NaN), nC, 1);
for i = 1:nC
    if ischar(cands{i,4})
        su = struct('springF',cands{i,2}/lbin,'springR',cands{i,3}/lbin,'barF',0,'barR',0);
        ay = zeros(size(barGrid));  mg = ay;  ll = ay;
        for k = 1:numel(barGrid)
            su.barF = barGrid(k);
            e = ulm019_evaluate_setup(P, T, sc, D, su, struct('ride',false));
            ay(k) = e.ayMax;  mg(k) = e.margin;  ll(k) = e.LLTDf;
        end
        [~, kb] = max(ay);
        cands{i,4} = barGrid(kb);
        kUS = find(mg >= 0.02, 1);                                % +0.02 g understeer margin
        if ~isempty(kUS), sweep(i).barUS = barGrid(kUS); end
        sweep(i).ay = ay;  sweep(i).margin = mg;  sweep(i).LLTD = ll;
    end
end

%% 3. Full evaluation of every candidate (includes the ride simulations)
fprintf('Evaluating %d setups (ride simulations take a minute or two)...\n', nC);
E = cell(nC,1);
for i = 1:nC
    su = struct('springF',cands{i,2}/lbin,'springR',cands{i,3}/lbin,'barF',cands{i,4},'barR',cands{i,5});
    E{i} = ulm019_evaluate_setup(P, T, sc, D, su, opt);
end
E0 = E{1};

%% 4. Decision table
Name = string(cands(:,1));
SpringF = cell2mat(cands(:,2));  SpringR = cell2mat(cands(:,3));
BarF = cellfun(@(e) e.setup.barF, E);   BarR = cellfun(@(e) e.setup.barR, E);
AyMax = cellfun(@(e) e.ayMax, E);       Gain = 100*(AyMax/E0.ayMax - 1);
Margin = cellfun(@(e) e.margin, E);     Limit = string(cellfun(@(e) e.limitedBy, E, 'UniformOutput', false));
LLTD = cellfun(@(e) e.LLTDf, E);        Roll = cellfun(@(e) e.rollGrad, E);
HzF = cellfun(@(e) e.rideHzF, E);       HzR = cellfun(@(e) e.rideHzR, E);
tlv = @(e,c,r,s) e.ride(c).loadVar(r,s);
F_B_heave = cellfun(@(e) tlv(e,1,2,1), E);   F_B_side = cellfun(@(e) tlv(e,1,2,2), E);
R_B_heave = cellfun(@(e) tlv(e,2,2,1), E);   R_B_side = cellfun(@(e) tlv(e,2,2,2), E);
ClkF = cellfun(@(e) e.ride(1).clicks(2,1), E);   ClkR = cellfun(@(e) e.ride(2).clicks(2,1), E);
StopHit = cellfun(@(e) any([e.ride(1).stopHit(:); e.ride(2).stopHit(:)]), E);
Tab = table(Name, SpringF, SpringR, round(BarF), round(BarR), round(AyMax,3), round(Gain,1), Limit, round(Margin,3), ...
    round(LLTD,1), round(Roll,2), round(HzF,2), round(HzR,2), round(F_B_heave,1), round(F_B_side,1), ...
    round(R_B_heave,1), round(R_B_side,1), ClkF, ClkR, StopHit, ...
    'VariableNames', {'Setup','SpringF_lbin','SpringR_lbin','BarF_Nmdeg','BarR_Nmdeg','MaxLatG','Gain_pct', ...
    'LimitedBy','Margin_g','FrontLT_pct','Roll_degpg','RideF_Hz','RideR_Hz','FrontTLV_heave_pct', ...
    'FrontTLV_oneSided_pct','RearTLV_heave_pct','RearTLV_oneSided_pct','BestClicksF','BestClicksR','StopHit'});
fprintf('\n=== ULM019 anti-roll bar decision table (C16 tyre, Continental track scaling) ===\n');
fprintf('Bars are N*m/deg AT THE WHEELS. TLV = tyre-load variation RMS on rough asphalt (ISO 8608 B), %% of static load.\n');
fprintf('Margin = rear limit minus front limit: < 0 the REAR saturates first (limit oversteer).\n\n');
disp(Tab)
for i = 1:nC
    if ~isnan(sweep(i).barUS)
        fprintf('%s: best bar %d; for a stable +0.02 g understeer margin use about %d N*m/deg.\n', ...
                Name(i), BarF(i), sweep(i).barUS);
    end
end

%% 5. Robustness of the conclusion (balance + limit only)
fprintf('\n=== Robustness: is today''s car still rear-limited, and how much do the options gain? ===\n');
cases = {'Baseline', P, sc};
Q = P;  Q.hs = P.hs + 0.025*Car.mass_kg/P.ms;  cases(end+1,:) = {'CG +25 mm', Q, sc};
Q = P;  Q.hs = P.hs - 0.025*Car.mass_kg/P.ms;  cases(end+1,:) = {'CG -25 mm', Q, sc};
s2 = sc;  s2.LMUY = 0.70;  cases(end+1,:) = {'Grip scale 0.70', P, s2};
s2 = sc;  s2.LMUY = 0.85;  cases(end+1,:) = {'Grip scale 0.85', P, s2};
for c = 1:size(cases,1)
    a = zeros(1,nC);  lim = strings(1,nC);
    for i = 1:nC
        e = ulm019_evaluate_setup(cases{c,2}, T, cases{c,3}, D, E{i}.setup, struct('ride',false));
        a(i) = e.ayMax;  lim(i) = e.limitedBy;
    end
    fprintf('%-16s today %.3f g (%s-limited) | gains: %s\n', cases{c,1}, a(1), lim(1), ...
            strjoin(compose('%+.1f%%', 100*(a(2:end)/a(1)-1)), '  '));
end
fprintf('(gains in the same order as the table, rows 2-%d)\n', nC);

%% 6. Figures
figure('Name','ULM019 - cornering limit vs front bar');
leg = {};
for i = 1:nC
    if ~isempty(sweep(i).ay)
        plot(barGrid, sweep(i).ay, 'LineWidth', 1.5); hold on
        leg{end+1} = sprintf('%d / %d lb/in', SpringF(i), SpringR(i)); %#ok<SAGROW>
    end
end
yline(E0.ayMax, '--', 'Today'); grid on
xlabel('Front bar stiffness at the wheels (N*m/deg)'); ylabel('Steady-state cornering limit (g)');
title('Max lateral acceleration (C16 tyre, track-scaled)'); legend(leg, 'Location','best');

figure('Name','ULM019 - cornering limit vs balance');
for i = 1:nC
    if ~isempty(sweep(i).ay)
        plot(sweep(i).LLTD, sweep(i).ay, 'LineWidth', 1.5); hold on
    end
end
plot(LLTD, AyMax, 'ko', 'MarkerFaceColor','k');
xline(P.frontWeight, ':', 'Static front weight'); grid on
xlabel('Front share of lateral load transfer (%)'); ylabel('Cornering limit (g)');
title('Every setup peaks at the same balance'); legend([leg {'Candidates'}], 'Location','best');

figure('Name','ULM019 - ride: tyre-load variation per setup');
bar(categorical(Name, Name), [F_B_heave F_B_side R_B_heave R_B_side]); grid on
ylabel('Tyre-load variation RMS on ISO 8608 B (% static)');
legend('Front, heave','Front, one-sided','Rear, heave','Rear, one-sided','Location','best');
title('Ride: lower is better (bar active only on one-sided inputs)');

%% 7. Save
writetable(Tab, fullfile(resDir,'arb_decision_table.csv'));
fprintf('\nSaved arb_decision_table.csv to %s\n', resDir);
fprintf(['Limits: steady-state cornering (no combined slip, no transient, no aero); tyre model only for\n' ...
         'pure lateral slip at 80 kPa; absolute g depends on the grip scaling - compare setups, and\n' ...
         'calibrate the level with a measured skidpad time. Corner weights and CG are estimates.\n\n']);
if any(cellfun(@(e) max([e.atLimit.FzF e.atLimit.FzR]) > 1600, E))
    fprintf('Note: the most loaded tyre exceeds the tyre model''s 1600 N validity limit at the cornering limit.\n\n');
end
