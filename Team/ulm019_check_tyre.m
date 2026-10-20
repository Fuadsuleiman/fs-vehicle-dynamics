%% ulm019_check_tyre.m
% Full-car step 2a: make the Simscape tyre file for ULM019 and prove it is the same tyre.
%
% Simscape's tyre block ("Magic Formula Tire Force and Torque") needs Magic Formula 6.2;
% the Continental C16 file is MF 5.2. This script
%   1. converts it (ulm019_make_c16_mf62) with Continental's track scaling built in,
%   2. checks that Simscape reads the new file,
%   3. compares the lateral force of the new file with the original over the whole
%      operating range (loads 230-1600 N, slip +/-14 deg, camber +/-4 deg).
%
% Output: Team/Tyres/ULM019_C16_MF62_track.tir (kept out of Git: derived from
% Continental's confidential data - never put it, or its coefficients, in a document).
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_check_tyre.m'))

root    = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
tyreDir = fullfile(root,'Team','Tyres');
c16  = fullfile(tyreDir,'C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir');
base = fullfile(root,'Libraries','Vehicle','Tire','Data_TIR','fsae190_50R10.tir');
out  = fullfile(tyreDir,'ULM019_C16_MF62_track.tir');
sc   = struct('LMUY',0.77,'LEY',0.55,'LCY',0.98,'LGAY',0.8, ...      % same as the ARB decision
              'LMUX',0.72,'LXAL',1.36,'LYKA',1.30,'LS',1.5);          % Continental, operating temp.

%% 1. Convert
info = ulm019_make_c16_mf62(c16, base, out, sc);
fprintf('\nWrote %s\n', out);
fprintf('Camber stiffness fitted from the 5.2 camber shift: PKY6 = %.3f, PKY7 = %.3f\n', info.PKY6, info.PKY7);

%% 2. Simscape reads it
p = simscape.multibody.tirread(out);
fprintf('Simscape tirread: OK  (FITTYP %g, TYRESIDE %s, FNOMIN %g N, unloaded radius %.3f m)\n', ...
        p.MODEL.FITTYP, string(p.MODEL.TYRESIDE), p.VERTICAL.FNOMIN, p.DIMENSION.UNLOADED_RADIUS);

%% 3. Same lateral force as the original file?
C = ulm019_read_tir(c16);   N = ulm019_read_tir(out);
[Fz, al, ga] = ndgrid([230 400 600 800 1000 1200 1400 1600], linspace(-0.25,0.25,101), deg2rad([-4 -2 -1 0 1 2 4]));
F52 = ulm019_mf52_fy(C, Fz, al, ga, sc);        % original, with the track scaling
F62 = ulm019_mf61_fy(N, Fz, al, ga);            % new file, as the Simscape block evaluates it
e = abs(F62 - F52)./max(abs(F52),[],2);  err = 100*max(e(:));
[~, i8] = min(abs(Fz(:,1,1) - 800));
pk52 = max(F52(i8,:,2));   pk62 = max(F62(i8,:,2));
fprintf('Largest lateral-force difference: %.2f %% of peak (pass if < 1 %%)\n', err);
fprintf('Peak at 800 N, -2 deg camber: original %.0f N, new %.0f N\n', pk52, pk62);
tyrePass = err < 1;
if tyrePass
    fprintf('PASS: the MF 6.2 file is the same tyre.\n\n');
else
    fprintf('CHECK: difference above 1 %% - copy this output back to Claude.\n\n');
end

%% 4. Figure (internal only - Continental confidential)
figure('Name','ULM019 tyre: C16 MF 5.2 vs converted MF 6.2');
cols = lines(3);  loads = [400 800 1400];  h = gobjects(0);
for k = 1:3
    i = find(Fz(:,1,1) == loads(k));
    h(end+1) = plot(rad2deg(al(i,:,4)), F52(i,:,4), '-',  'Color', cols(k,:), 'LineWidth', 2); hold on %#ok<SAGROW>
    plot(rad2deg(al(i,:,4)), F62(i,:,4), '--', 'Color', 'k', 'LineWidth', 1);
    plot(rad2deg(al(i,:,2)), F52(i,:,2), ':',  'Color', cols(k,:), 'LineWidth', 2);
end
grid on;  xlabel('Slip angle (deg)');  ylabel('Lateral force (N)');
legend(h, compose('%d N', loads), 'Location', 'northeast');
title({'C16 lateral force, track-scaled: original (colour) vs MF 6.2 (black dashed)', ...
       'solid 0 deg camber, dotted -2 deg  -  INTERNAL, Continental confidential'});
