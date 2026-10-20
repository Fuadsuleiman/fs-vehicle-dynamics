%% step0_smoke_test.m
% Step 0 smoke test for the Formula Student Simscape template.
%   1. Runs the template's quarter-car K&C test on the stock double-wishbone data
%   2. Computes all K&C metrics with the template's own post-processing
%   3. Hand-checks the ride-frequency fix (commit 63e98f7e)
%   4. First run: saves a baseline of every metric.
%      Later runs: compares against that baseline. Use it after a MATLAB
%      update or after editing template code, NOT after changing hardpoints
%      (new hardpoints are supposed to change the numbers).
%
% Run with the SSVT_FSAE project open:
%   run(fullfile(currentProject().RootFolder,'Team','step0_smoke_test.m'))
%
% After a deliberate fix to template code, refresh the baseline with:
%   refreshBaseline = true; run(fullfile(currentProject().RootFolder,'Team','step0_smoke_test.m'))

%% 0. Project open?
try
    proj = currentProject;
catch
    error('Open the project first: openProject("%s")', ...
        fullfile(getenv('USERPROFILE'),'FS','FS-VehicleDynamics','SSVT_FSAE.prj'));
end
baseDir = fullfile(proj.RootFolder,'Team','Baselines');
if ~isfolder(baseDir), mkdir(baseDir); end
rel = "R" + version('-release');
smokePass = true;
if ~exist('refreshBaseline','var'), refreshBaseline = false; end

%% 1. Open the quarter-car rig and load the stock data (same as the model's PostLoadFcn)
mdl = 'testrig_quarter_car_doublewishbone';
open_system(mdl);
Vehicle_data_dwishbone;
Maneuver = sm_car_maneuverdata_knc(0.19,-0.21,0.01,1.3,0.1,500,1200,1200,1200,1200,-0.3);
sm_car_config_variants(mdl);

%% 2. Simulate the full K&C manoeuvre
fprintf('\nRunning quarter-car K&C test on %s (%s). This takes a few minutes...\n', mdl, rel);
in  = Simulink.SimulationInput(mdl);
in  = setVariable(in,'Vehicle',Vehicle);
in  = setVariable(in,'Maneuver',Maneuver);
t0  = tic;
out = sim(in,'ShowProgress','on');
if ~isempty(out.ErrorMessage)
    error('Simulation failed:\n%s', out.ErrorMessage);
end
fprintf('Simulation finished in %.0f s of wall-clock time.\n', toc(t0));

%% 3. All K&C metrics, using the template's own post-processing (also plots toe and camber curves)
logsout = out.logsout_sm_car_testrig_quarter_car;
T = sm_car_knc_plot1toecamber(logsout,1,true,true,false);
fprintf('\n%d K&C metrics computed:\n', height(T));
disp(T(:,{'Names','Values','Units'}))

%% 4. Hand-check the ride-frequency fix
[~,~,vehMass] = sm_car_get_vehicle_params(Vehicle);
rr    = T.Values(T.Names=="Ride Rate");        % N/mm
fTmpl = T.Values(T.Names=="Ride Frequency");   % Hz, from the template after the fix
fHand = sqrt(rr*1e3/(vehMass/4))/(2*pi);       % Hz, independent hand calculation
rfOK  = abs(fTmpl - fHand) <= 1e-9*max(1,fHand);
fprintf('\nRide frequency: template %.3f Hz | hand calc %.3f Hz | ride rate %.2f N/mm | mass/4 %.1f kg -> %s\n', ...
    fTmpl, fHand, rr, vehMass/4, string(ifelse(rfOK,"OK","MISMATCH")));
smokePass = smokePass && rfOK;

%% 5. Save the baseline on the first run, compare on later runs
[~,gitHash] = system(sprintf('git -C "%s" describe --always --dirty', proj.RootFolder)); % "-dirty" = uncommitted changes
gitHash  = strtrim(gitHash);
baseFile = fullfile(baseDir, "knc_baseline_dwishbone_" + rel + ".csv");
Tsave    = T(:,{'Names','Values','Units'});

if ~isfile(baseFile) || refreshBaseline
    writetable(Tsave, baseFile);
    fid = fopen(replace(baseFile,".csv","_info.txt"),'w');
    fprintf(fid,'release=%s\ncommit=%s\ndate=%s\nmodel=%s\nmetrics=%d\n', ...
        rel, gitHash, string(datetime('now')), mdl, height(Tsave));
    fclose(fid);
    fprintf('\nBaseline saved: %s\n', baseFile);
    refreshBaseline = false;
else
    B = readtable(baseFile,'TextType','string');
    [tf,loc] = ismember(Tsave.Names, B.Names);
    v  = Tsave.Values(tf);
    v0 = B.Values(loc(tf));
    relErr  = abs(v - v0) ./ max(abs(v0), 1e-9);
    bothNaN = isnan(v) & isnan(v0);
    bad     = ~bothNaN & ~(relErr <= 1e-6);
    names   = Tsave.Names(tf);
    if any(bad) || any(~tf)
        smokePass = false;
        fprintf('\nDIFFERENT from baseline (%s):\n', baseFile);
        disp(table(names(bad), v0(bad), v(bad), 'VariableNames', {'Metric','Baseline','Now'}))
        if any(~tf), disp('New metrics not in the baseline:'); disp(Tsave.Names(~tf)); end
    else
        fprintf('\nAll %d metrics match the baseline (relative tolerance 1e-6).\n', nnz(tf));
    end
end

%% Result
if smokePass
    fprintf('\nSMOKE TEST PASSED on %s, commit %s.\n\n', rel, gitHash);
else
    fprintf('\nSMOKE TEST FAILED - copy everything above to Claude.\n\n');
end

function y = ifelse(c,a,b)
    if c, y = a; else, y = b; end
end
