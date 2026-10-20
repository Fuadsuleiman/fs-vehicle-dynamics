% step0_check_matlab.m
% Step 0, check 1: is this machine on the team release with every toolbox we need?
% Run it from the MATLAB Command Window:  step0_check_matlab

requiredRelease = "R2026b";   % team release (fallback: R2026a if the template smoke test fails)

required = [ ...
    "MATLAB"
    "Simulink"
    "Simscape"
    "Simscape Multibody"
    "Simscape Driveline"
    "Simscape Electrical"
    "Simscape Battery"
    "Simscape Fluids"
    "Vehicle Dynamics Blockset"
    "Simulink Design Optimization"
    "Simulink Control Design"
    "Control System Toolbox"
    "Signal Processing Toolbox"
    "Optimization Toolbox"
    "Global Optimization Toolbox"
    "Parallel Computing Toolbox"
    "Model-Based Calibration Toolbox"
    "Statistics and Machine Learning Toolbox"
    "Deep Learning Toolbox"
    "Curve Fitting Toolbox"
    "Vehicle Network Toolbox"];

% --- Release ---
thisRelease = "R" + version('-release');
fprintf('\nMATLAB release on this machine: %s (team release: %s)\n', thisRelease, requiredRelease);
if thisRelease == requiredRelease
    fprintf('  OK  release matches\n');
else
    fprintf('  !!  release differs - install %s so everyone gets identical results\n', requiredRelease);
end

% --- Toolboxes ---
v = ver;
installed = string({v.Name});
fprintf('\nToolboxes:\n');
missing = strings(0);
for k = 1:numel(required)
    if any(installed == required(k))
        fprintf('  OK  %s\n', required(k));
    else
        fprintf('  --  %s   (MISSING)\n', required(k));
        missing(end+1) = required(k); %#ok<AGROW>
    end
end

% --- Extended Tire Features add-on (needed later for Tire Manager) ---
fprintf('\nAdd-ons:\n');
try
    addons = matlab.addons.installedAddons;
    hasTire = any(contains(string(addons.Name), "Extended Tire Features"));
catch
    hasTire = false;
end
if hasTire
    fprintf('  OK  Extended Tire Features for Vehicle Dynamics Blockset\n');
else
    fprintf('  --  Extended Tire Features for Vehicle Dynamics Blockset   (MISSING - get it from Add-On Explorer)\n');
end

% --- Summary ---
fprintf('\n');
if isempty(missing) && hasTire && thisRelease == requiredRelease
    fprintf('All set: this machine passes Step 0, check 1.\n\n');
else
    fprintf('Not ready yet: %d toolbox(es) missing', numel(missing));
    if ~hasTire, fprintf(', tyre add-on missing'); end
    if thisRelease ~= requiredRelease, fprintf(', wrong release'); end
    fprintf('.\nCopy this output back to Claude.\n\n');
end
