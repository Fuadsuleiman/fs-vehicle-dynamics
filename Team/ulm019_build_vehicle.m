function [Vehicle, Car] = ulm019_build_vehicle(xlsxFile)
%ULM019_BUILD_VEHICLE  Build the Simscape Vehicle Templates structure for ULM019
%   [Vehicle, Car] = ulm019_build_vehicle()           reads Team/Hardpoints/FS_Car_Suspension_Input.xlsx
%   [Vehicle, Car] = ulm019_build_vehicle(xlsxFile)
%
%   The input sheet is the single source of truth. This function:
%     1. reads the hardpoints (CAD frame) and the Setup values
%     2. converts CAD -> template frame (ISO 8855: x forward, y left, z up, metres),
%        origin on the ground, x measured from each axle's wheel centre
%     3. starts from the template's pull-rod preset (rod from UPPER wishbone to a
%        rocker = the same mechanism as ULM019's pushrod on the upper wishbone)
%        and overwrites geometry, alignment, springs, mass and tyre
%     4. models "no anti-roll bar" as a bar with zero stiffness (the template has
%        no bar-less variant). Raise Vehicle.Chassis.SuspA1.AntiRollBar.k to study one.
%
%   Car holds the same data in mm plus derived values used by the check scripts.

if nargin < 1
    xlsxFile = fullfile(currentProject().RootFolder,'Team','Hardpoints','FS_Car_Suspension_Input.xlsx');
end
teamDir = fileparts(fileparts(xlsxFile));          % .../Team

%% 1. Read the sheet
H = readcell(xlsxFile,'Sheet','Hardpoints');
S = readcell(xlsxFile,'Sheet','Setup');

pts = struct();
for r = 1:size(H,1)
    id = H{r,1};
    if (ischar(id) || isstring(id)) && ~isempty(regexp(char(id),'^[FR]\d\d$','once'))
        v = H(r,6:8);
        if all(cellfun(@(c) isnumeric(c) && isscalar(c) && ~isnan(c), v))
            pts.(char(id)) = cell2mat(v);
        end
    end
end
getS = @(key) lookupSetup(S,key);

%% 2. CAD frame -> template frame
units = lower(string(getS("Units of the coordinates")));
switch units
    case "mm", scale = 1e-3;
    case "m",  scale = 1;
    case "in", scale = 0.0254;
    otherwise, error('Unknown units "%s" on the Setup sheet.', units);
end
eF = axisVec(getS("CAD axis pointing FORWARD"));
eU = axisVec(getS("CAD axis pointing UP"));
eL = cross(eU, eF);                                 % left = up x forward (right-handed)
if string(getS("Side you measured")) ~= "Left"
    error('This function expects left-side hardpoints (Setup sheet: "Side you measured").');
end
Rot = [eF; eL; eU];                                 % rows: template x, y, z in CAD components
toT = @(p) (Rot*p(:))' * scale;                     % CAD -> template orientation, metres

Rl  = nums(getS("Loaded tyre radius")) * 1e-3;      % [front rear] (sheet in mm)
if isscalar(Rl), Rl = [Rl Rl]; end
WCf = toT(pts.F01);  WCr = toT(pts.R01);
zGround = mean([WCf(3)-Rl(1), WCr(3)-Rl(2)]);       % ground plane, from loaded radius
x0F = WCf(1);  x0R = WCr(1);
wheelbase = x0F - x0R;
TF = @(id) toT(pts.(id)) - [x0F 0 zGround];         % front points, front-axle local
TR = @(id) toT(pts.(id)) - [x0R 0 zGround];         % rear points,  rear-axle local

%% 3. Layout check
for ax = ["Front" "Rear"]
    lay = string(getS(ax + " layout"));
    att = string(getS(ax + " push/pullrod attaches to"));
    if lay ~= "Pushrod" || att ~= "Upper wishbone"
        error('%s: this build supports a pushrod on the UPPER wishbone (sheet says %s on %s).', ax, lay, att);
    end
end

%% 4. Start from the template preset with the same mechanism
Vehicle_data_dwpullrod;                              % creates Vehicle (template defaults)

%% 5. Front corner (SuspA1)
L = Vehicle.Chassis.SuspA1.Linkage;
L = setLinkage(L, TF, 'F', getS("Front static camber"), getS("Front static toe"));
L.TrackRod.sInboard.Value  = TF('F10');
L.TrackRod.sOutboard.Value = TF('F11');
Vehicle.Chassis.SuspA1.Linkage = L;

St = Vehicle.Chassis.SuspA1.Steer;                   % move the steering column with the rack
dRack = TF('F12') - St.Rack.sMount.Value;
St.Rack.sMount.Value   = TF('F12');
St.Pinion.sMount.Value = St.Pinion.sMount.Value + dRack;
St.Wheel.sMount.Value  = St.Wheel.sMount.Value  + dRack;
cfac = nums(getS("Rack travel per steering-wheel revolution"));       % mm/rev
St.Pinion.xRad.Value = cfac(1)*1e-3/(2*pi);
Vehicle.Chassis.SuspA1.Steer = St;

%% 6. Rear corner (SuspA2, no steering)
L = Vehicle.Chassis.SuspA2.Linkage;
L = setLinkage(L, TR, 'R', getS("Rear static camber"), getS("Rear static toe"));
L.TrackRod.sInboard.Value  = TR('R10');              % toe link
L.TrackRod.sOutboard.Value = TR('R11');
Vehicle.Chassis.SuspA2.Linkage = L;

%% 7. No anti-roll bar today: zero stiffness and damping
% The template has no bar-less variant, so the preset bar stays in the model with k = 0.
% Its drop link is re-attached to the rocker port; the bar is moved with it in x and z
% (placeholder geometry: replaced by a real candidate bar in the anti-roll bar study).
for A = ["SuspA1" "SuspA2"]
    B = Vehicle.Chassis.(A).AntiRollBar;
    port = Vehicle.Chassis.(A).Linkage.Bellcrank.sAntiRollBar.Value;
    d = port - B.sSuspension.Value;  d(2) = 0;
    B.sSuspension.Value = port;
    B.sOutboard.Value   = B.sOutboard.Value + d;
    B.sInboard.Value    = B.sInboard.Value  + d;
    B.sMount.Value      = B.sMount.Value    + d;
    B.k.Value = 0;
    B.d.Value = 0;
    Vehicle.Chassis.(A).AntiRollBar = B;
end

%% 8. Springs (sheet in N/mm -> N/m)
Vehicle.Chassis.Spring.Axle1.K.Value        = nums(getS("Front spring rate"))*1e3;
Vehicle.Chassis.Spring.Axle2.K.Value        = nums(getS("Rear spring rate"))*1e3;
Vehicle.Chassis.Spring.Axle1.xPreload.Value = nums(getS("Front spring preload"))*1e-3;
Vehicle.Chassis.Spring.Axle2.xPreload.Value = nums(getS("Rear spring preload"))*1e-3;

%% 9. Mass and CG (sprung mass in Body)
M   = nums(getS("Total mass with driver"));
cw  = nums(getS("Corner weights"));                  % FL FR RL RR (kg)
mu  = nums(getS("Unsprung mass per corner"));        % [front rear] (kg)
if isscalar(mu), mu = [mu mu]; end
hCG = nums(getS("CG height above ground"))*1e-3;
fracF = (cw(1)+cw(2))/sum(cw);
xCG   = -wheelbase*(1-fracF);                        % total CG, from front axle
ms    = M - 2*mu(1) - 2*mu(2);
hu    = [WCf(3) WCr(3)] - zGround;                   % unsprung CG ~ wheel centre height
xs    = (M*xCG - 2*mu(2)*(-wheelbase)) / ms;
hs    = (M*hCG - 2*mu(1)*hu(1) - 2*mu(2)*hu(2)) / ms;
Vehicle.Chassis.Body.m.Value      = ms;
Vehicle.Chassis.Body.sCG.Value    = [xs 0 hs];
Vehicle.Chassis.Body.sAxle1.Value = [0 0 0];
Vehicle.Chassis.Body.sAxle2.Value = [-wheelbase 0 0];

%% 10. Tyre for the K&C rig: placeholder .tir per axle (size + vertical stiffness from the sheet)
% Grip studies use the real Continental C16 file directly (ulm019_lateral_limit); the K&C rig
% only needs the radius and vertical stiffness. UNLOADED_RADIUS = wheel-centre height above the
% common ground plane, so the rig starts exactly at design ride height with no tyre pre-load.
tyreDir = fullfile(teamDir,'Tyres');
kTyre   = nums(getS("Tyre vertical stiffness"))*1e3;  % N/m
Car.tyreRadius_m = [WCf(3) WCr(3)] - zGround;          % front, rear
tirF = 'ULM019_KnC_placeholder_front.tir';
tirR = 'ULM019_KnC_placeholder_rear.tir';
makePlaceholderTir(fullfile(tyreDir,tirF), Car.tyreRadius_m(1), kTyre);
makePlaceholderTir(fullfile(tyreDir,tirR), Car.tyreRadius_m(2), kTyre);
addpath(tyreDir);
Vehicle.Chassis.TireA1.tirFile.Value = ['which(''' tirF ''')'];
Vehicle.Chassis.TireA2.tirFile.Value = ['which(''' tirR ''')'];

%% 11. Damper endstops: +/-40 mm for kinematic K&C (real limits kept in Car for the travel check)
% Clear of the +/-21 mm used by the ride and roll tests. Not wider: the template sizes the damper
% body from the endstops (lower rod length = 138 mm - 2|xMin| - |xMax| for a 178 mm damper).
Car.damperTravelF_mm = nums(getS("Front damper travel from static"));   % [bump rebound]
Car.damperTravelR_mm = nums(getS("Rear damper travel from static"));
for A = ["SuspA1" "SuspA2"]
    Vehicle.Chassis.(A).Linkage.Endstop.xMax.Value =  0.04;
    Vehicle.Chassis.(A).Linkage.Endstop.xMin.Value = -0.04;
end

%% 12. Everything also returned in mm for checking
ids = fieldnames(pts);
for k = 1:numel(ids)
    id = ids{k};
    if id(1)=='F', Car.pts_mm.(id) = TF(id)*1e3; else, Car.pts_mm.(id) = TR(id)*1e3; end
end
Car.wheelbase_mm   = wheelbase*1e3;
Car.groundCAD_mm   = zGround*1e3;                     % ground plane along the CAD up-axis (reference only)
Car.mass_kg        = M;      Car.sprungMass_kg = ms;
Car.cornerWeights  = cw;     Car.unsprung_kg  = mu;
Car.cornerSprung_kg = [cw(1)-mu(1) cw(3)-mu(2)];      % front, rear (left side)
Car.CG_mm          = [xCG*1e3 0 hCG*1e3];
Car.sprungCG_mm    = [xs 0 hs]*1e3;
Car.tyreK_Npmm     = kTyre/1e3;
Car.springK_Npmm   = [Vehicle.Chassis.Spring.Axle1.K.Value Vehicle.Chassis.Spring.Axle2.K.Value]/1e3;
Car.staticCamber   = [getS("Front static camber") getS("Rear static camber")];
Car.staticToe      = [getS("Front static toe") getS("Rear static toe")];
Car.trackCP_mm     = 2*[Car.pts_mm.F01(2) Car.pts_mm.R01(2)];   % wheel-centre track (approx.)
if isfield(pts,'F03'), Car.trackCP_mm(1) = 2*Car.pts_mm.F03(2); end
if isfield(pts,'R03'), Car.trackCP_mm(2) = 2*Car.pts_mm.R03(2); end
end

% ======================================================================
function L = setLinkage(L, T, p, camber, toe)
% Common wishbone / rod / rocker / damper mapping for one corner.
% Point IDs follow the input sheet: p = 'F' (front) or 'R' (rear).
if p == 'F'
    id = struct('LF','F04','LR','F05','LO','F06','UF','F07','UR','F08','UO','F09', ...
                'WC','F01','ROD','F13','ROCK','F14','PIV','F15','DR','F17','DC','F18');
else
    id = struct('LF','R04','LR','R05','LO','R06','UF','R07','UR','R08','UO','R09', ...
                'WC','R01','ROD','R12','ROCK','R13','PIV','R14','DR','R16','DC','R17');
end
L.LowerWishbone.sInboardF.Value = T(id.LF);
L.LowerWishbone.sInboardR.Value = T(id.LR);
L.LowerWishbone.sOutboard.Value = T(id.LO);
L.UpperWishbone.sInboardF.Value = T(id.UF);
L.UpperWishbone.sInboardR.Value = T(id.UR);
L.UpperWishbone.sOutboard.Value = T(id.UO);
L.Upright.sWheelCentre.Value    = T(id.WC);
L.Upright.sCG.Value             = T(id.WC) - [0 0.03 0];   % ~30 mm inboard of wheel centre
L.Upright.aCamber.Value         = camber;
L.Upright.aToe.Value            = toe;
L.Pullrod.sUpperArm.Value       = T(id.ROD);    % ULM019 pushrod, upper-wishbone end
L.Pullrod.sBellcrank.Value      = T(id.ROCK);   % ULM019 pushrod, rocker end
L.Bellcrank.sPivot.Value        = T(id.PIV);
L.Bellcrank.sAntiRollBar.Value  = (T(id.DR) + T(id.ROCK))/2;  % no bar fitted: port mid-way between rod and damper eyes (in the rocker plane, distinct from both)
L.Shock.sBottom.Value           = T(id.DR);     % damper eye on rocker
L.Shock.sTop.Value              = T(id.DC);     % damper eye on chassis
end

function val = lookupSetup(S, key)
row = find(cellfun(@(c) (ischar(c) || isstring(c)) && startsWith(string(c), key), S(:,2)), 1);
if isempty(row), error('Setup item not found on the sheet: "%s"', key); end
val = S{row,3};
if isa(val,'missing'), val = NaN; end
end

function v = nums(x)
% Number(s) from a cell: 61.29 -> 61.29 ; '230 / 230' -> [230 230]
if isnumeric(x), v = x; return; end
v = str2double(strtrim(split(string(x), '/')))';
end

function e = axisVec(s)
s = upper(strtrim(char(string(s))));
if ~any(strcmp(s, {'+X','-X','+Y','-Y','+Z','-Z'}))
    error('Axis "%s" on the Setup sheet must be one of +X -X +Y -Y +Z -Z.', s);
end
e = zeros(1,3);
e(s(2)-'W') = 1 - 2*(s(1)=='-');                    % 'X'->1, 'Y'->2, 'Z'->3
end

function makePlaceholderTir(tirFile, unloadedR, kVert)
% Copy the template's generic FSAE .tir and set ULM019 dimensions and stiffness.
if ~isfolder(fileparts(tirFile)), mkdir(fileparts(tirFile)); end
txt = fileread(which('fsae190_50R10.tir'));
setv = @(t, key, val) regexprep(t, ['^(?<k>' key '\s*=\s*)[-+0-9.eE]+'], ['$<k>' sprintf('%.6g', val)], 'lineanchors');
txt = setv(txt, 'UNLOADED_RADIUS',    unloadedR);
txt = setv(txt, 'WIDTH',              0.205);
txt = setv(txt, 'RIM_RADIUS',         0.1651);   % 13 in rim
txt = setv(txt, 'RIM_WIDTH',          0.1778);   % 7 in rim (assumed)
txt = setv(txt, 'ASPECT_RATIO',       (unloadedR-0.1651)/0.205);
txt = setv(txt, 'VERTICAL_STIFFNESS', kVert);
hdr = sprintf(['!\n! ULM019 K&C PLACEHOLDER TYRE - generated by ulm019_build_vehicle.m (do not edit)\n' ...
    '! Size and vertical stiffness from the input sheet (205/470 R13).\n' ...
    '! UNLOADED_RADIUS = static wheel-centre height for the K&C rig (free radius 0.235 m).\n' ...
    '! Magic Formula coefficients are the template''s generic FSAE values: K&C ONLY.\n' ...
    '! Grip studies use C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir directly.\n!\n']);
fid = fopen(tirFile,'w');  fprintf(fid,'%s',[hdr txt]);  fclose(fid);
end
