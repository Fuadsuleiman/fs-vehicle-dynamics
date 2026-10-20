function [Vehicle, Car, B] = ulm019_build_fullcar(setup, opt)
%ULM019_BUILD_FULLCAR  ULM019 in the full-vehicle model (sm_car) for one anti-roll bar setting
%   [Vehicle, Car, B] = ulm019_build_fullcar(setup)
%   [Vehicle, Car, B] = ulm019_build_fullcar(setup, opt)
%
%   setup.barF, setup.barR   anti-roll bar roll stiffness AT THE WHEELS [N*m/deg], 0 = no bar.
%                            Same definition as the ARB decision table (axle roll moment per
%                            degree of body roll, bar only).
%   Everything else is FIXED for every setting: hardpoints, alignment, 350 lb/in springs,
%   TTX25 dampers, C16 tyres, masses. Only the two bars change.
%
%   opt (all optional)
%     .J           sprung-body inertia about its CG [Ixx Iyy Izz], kg*m^2 (default [30 105 115],
%                  an estimate: no CAD inertia available - same for every bar setting)
%     .clicks      TTX25 low-speed clicks [front rear] for the linear dampers (default [6 6],
%                  the best ride setting found by ulm019_arb_decision)
%     .wheelMass   tyre + rim [kg] (default 8.5: rim 4.0 + tyre 4.5 from the sheet breakdown)
%     .wheelIxx, .wheelIyy   wheel inertia [kg*m^2] (default 0.14 / 0.26)
%     .useMassCal  apply Team/Results/ULM019/fullcar_mass_calibration.csv (default true)
%     .portRadius, .linkLength, .armLength   bar layout [m] (default 0.030 / 0.100 / 0.060)
%     .tirName     use another .tir file instead of the C16 (diagnostics only)
%
%   Anti-roll bar layout (ULM019 has none, so the model gets a simple, buildable one):
%   a transverse torsion bar below each pair of rockers, 60 mm arms pointing forward,
%   vertical drop links from a port on the rocker 30 mm inboard of the pivot. The bar
%   torsional stiffness k is set so the bar gives exactly setup.barF / barR at the wheels:
%       K_wheels = k * (G * t)^2,   G = bar-arm rotation per metre of wheel travel,
%   with G from the validated rocker kinematics (ulm019_indep_kinematics) and t the
%   wheel-centre track (the template's K&C roll-stiffness definition). The steady-cornering
%   check in the 3D car confirms it.
%
%   B returns everything that was set (masses, CG, preloads, damper and bar values).

if nargin < 1 || isempty(setup), setup = struct('barF',0,'barR',0); end
if nargin < 2, opt = struct(); end
opt = withDefaults(opt, struct('J',[30 105 115], 'clicks',[6 6], 'wheelMass',8.5, ...
    'wheelIxx',0.14, 'wheelIyy',0.26, 'useMassCal',true, 'portRadius',0.030, ...
    'linkLength',0.100, 'armLength',0.060, 'tirName',''));
g = 9.81;
root    = currentProject().RootFolder;
teamDir = fullfile(root,'Team');
resDir  = fullfile(teamDir,'Results','ULM019');
tyreDir = fullfile(teamDir,'Tyres');
xlsx    = fullfile(teamDir,'Hardpoints','FS_Car_Suspension_Input.xlsx');

%% 1. Geometry, alignment, springs, steering: the validated K&C vehicle
[Vehicle, Car] = ulm019_build_vehicle(xlsx);
L  = Car.wheelbase_mm/1e3;
KF = readtable(fullfile(resDir,'knc_front_template_metrics.csv'),'TextType','string');
KR = readtable(fullfile(resDir,'knc_rear_template_metrics.csv'), 'TextType','string');
MR = abs([KF.Values(KF.Names=="Spring Ratio") KR.Values(KR.Names=="Spring Ratio")]);  % damper/wheel
Kin = {ulm019_indep_kinematics(Car,'F'), ulm019_indep_kinematics(Car,'R')};
ax  = ["SuspA1" "SuspA2"];
x0  = [0 -L];                                     % axle positions in the vehicle frame

%% 2. Tyres: Continental C16, MF 6.2, track-scaled (same file as ulm019_check_tyre)
tirName = 'ULM019_C16_MF62_track.tir';
if isempty(opt.tirName)
    sc = ulm019_tyre_scaling();
    sc.tyreMass = opt.wheelMass;  sc.tyreIxx = opt.wheelIxx;  sc.tyreIyy = opt.wheelIyy;
    ulm019_make_c16_mf62(fullfile(tyreDir,'C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir'), ...
        fullfile(root,'Libraries','Vehicle','Tire','Data_TIR','fsae190_50R10.tir'), ...
        fullfile(tyreDir,tirName), sc);
else
    tirName = opt.tirName;                        % diagnostics only (e.g. the template's tyre)
end
for A = ["TireA1" "TireA2"]
    Vehicle.Chassis.(A).tirFile.Value = ['which(''' tirName ''')'];
    Vehicle.Chassis.(A).Mass.Value    = opt.wheelMass;
    Vehicle.Chassis.(A).Inertia.Value = [opt.wheelIxx opt.wheelIyy];
end
R0 = 0.235;                                       % C16 unloaded radius
B.rollingRadius = R0 - (R0 - Car.tyreRadius_m)/3; % effective rolling radius, front / rear (approx.)

%% 3. Masses: every part we set, then the body takes the rest (sheet: 380 kg incl. driver)
mLink   = [0.55 0.50 0.25 0.40];                  % lower, upper wishbone, pushrod, tie/toe rod (1.70 kg: sheet "half links 0.85")
mRocker = 0.25;
mAxle   = 0.60;                                   % rotating hub/axle body inside the template upright
mShock  = [0.30 0.40];                            % coil-over: piston side, cylinder side (TTX25 + spring ~0.7 kg)
mBarSet = 0.4;                                    % template bar: 6 bodies of m/4 -> 0.6 kg per axle
mu      = Car.unsprung_kg;                        % effective unsprung per corner [front rear]
mUpr    = mu - opt.wheelMass - mAxle - 0.5*sum(mLink);   % upright + hub motor + gearbox + brakes + jacket
P = @(id) Car.pts_mm.(id)/1e3;
ids = {struct('LF','F04','LR','F05','LO','F06','UF','F07','UR','F08','UO','F09','WC','F01', ...
              'ROD','F13','ROCK','F14','PIV','F15','DR','F17','DC','F18','TI','F10','TO','F11'), ...
       struct('LF','R04','LR','R05','LO','R06','UF','R07','UR','R08','UO','R09','WC','R01', ...
              'ROD','R12','ROCK','R13','PIV','R14','DR','R16','DC','R17','TI','R10','TO','R11')};
inv = zeros(0,3);  invName = strings(0,1);        % [mass x z] for the pair of corners on each axle
for a = 1:2
    id = ids{a};  Lk = Vehicle.Chassis.(ax(a)).Linkage;
    Lk.LowerWishbone.m.Value = mLink(1);  Lk.UpperWishbone.m.Value = mLink(2);
    Lk.Pullrod.m.Value       = mLink(3);  Lk.TrackRod.m.Value      = mLink(4);
    Lk.Bellcrank.m.Value     = mRocker;   Lk.Upright.m.Value       = mUpr(a);
    Lk.Upright.mAxle.Value   = mAxle;
    Lk.Shock.mPiston.Value   = mShock(1); Lk.Shock.mCylinder.Value = mShock(2);
    Vehicle.Chassis.(ax(a)).Linkage = Lk;
    xa = x0(a);
    [inv, invName] = addPart(inv, invName, opt.wheelMass, xa, P(id.WC), "wheel");
    [inv, invName] = addPart(inv, invName, mUpr(a), xa, Lk.Upright.sCG.Value, "upright");
    [inv, invName] = addPart(inv, invName, mAxle, xa, P(id.WC), "hub/axle");
    [inv, invName] = addPart(inv, invName, mShock(1), xa, 0.75*P(id.DR) + 0.25*P(id.DC), "damper piston side");
    [inv, invName] = addPart(inv, invName, mShock(2), xa, 0.25*P(id.DR) + 0.75*P(id.DC), "damper cylinder side");
    [inv, invName] = addPart(inv, invName, mLink(1), xa, mean([P(id.LF); P(id.LR); P(id.LO)]), "lower wishbone");
    [inv, invName] = addPart(inv, invName, mLink(2), xa, mean([P(id.UF); P(id.UR); P(id.UO)]), "upper wishbone");
    [inv, invName] = addPart(inv, invName, mLink(3), xa, mean([P(id.ROD); P(id.ROCK)]), "pushrod");
    [inv, invName] = addPart(inv, invName, mLink(4), xa, mean([P(id.TI); P(id.TO)]), "tie/toe rod");
    [inv, invName] = addPart(inv, invName, mRocker, xa, mean([P(id.PIV); P(id.ROCK); P(id.DR)]), "rocker");
end
St = Vehicle.Chassis.SuspA1.Steer;
% Steering sense: ULM019's rack and tie rods sit BEHIND the front axle (template: in front).
% With the template's pinion position the car would steer the wrong way, so the pinion goes
% to the other side of the rack (mirrored about the rack axis) - as on the real car.
r = St.Rack.sMount.Value;  pn = St.Pinion.sMount.Value;
if Car.pts_mm.F11(1) < 0 && St.Rack.sMount.Value(1) < 0
    St.Pinion.sMount.Value = [2*r(1) - pn(1), pn(2), 2*r(3) - pn(3)];
end
St.Rack.m.Value = 1.2;  St.Wheel.m.Value = 1.0;  St.Shaft_Upper.m.Value = 0.2;
St.Shaft_Lower.m.Value = 0.2;  St.Pinion.m.Value = 0.05;
Vehicle.Chassis.SuspA1.Steer = St;
pS = mean([St.Rack.sMount.Value; St.Wheel.sMount.Value]);
inv = [inv; 2.65, pS(1), pS(3)];  invName = [invName; "steering"];

%% 4. Anti-roll bars (layout above), stiffness from the at-wheel target
target = [setup.barF setup.barR];
for a = 1:2
    K   = Kin{a};
    e   = K.RockerAxis(:)';                       % rocker axis (unit)
    piv = K.RockerPivot(:)'/1e3;
    eh  = cross(e, [0 0 1]);  eh = eh/norm(eh);  if eh(2) > 0, eh = -eh; end   % horizontal, inboard
    port = piv + opt.portRadius*eh;               % on the rocker, in its plane
    tip  = port - [0 0 opt.linkLength];           % vertical drop link down to the arm
    inb  = tip  - [opt.armLength 0 0];            % arm points forward from the bar
    mnt  = [inb(1) 0.5*inb(2) inb(3)];            % bar bearing
    vPort = K.RockerRate*cross(e, port - piv);    % port velocity per m of wheel travel
    u     = (tip - port)/norm(tip - port);
    wTip  = cross([0 1 0], tip - inb);            % arm-tip velocity per rad of bar-arm rotation
    G     = abs(dot(vPort,u)/dot(wTip,u));        % rad of arm per m of wheel travel
    t     = 2*Car.pts_mm.(ids{a}.WC)(2)/1e3;      % wheel-centre track (as the K&C roll stiffness)
    gain  = (G*t)^2;                              % N*m/deg at the wheels per N*m/deg of bar
    Bar = Vehicle.Chassis.(ax(a)).AntiRollBar;
    Bar.sSuspension.Value = port;   Bar.sOutboard.Value = tip;
    Bar.sInboard.Value    = inb;    Bar.sMount.Value    = mnt;
    % Drop-link universal joint: the template turns its joint frames about y by qUniversal, and
    % both joint axes must be square to the link or the rocker locks (template default 90 deg
    % suits its fore-aft link; ULM019's link is vertical -> 0 deg).
    Bar.qUniversal.Value = mod(atan2d(u(1), u(3)), 180);
    Bar.k.Value = target(a)/gain;                 % N*m/deg, torsion of the whole bar
    Bar.d.Value = 0.005*Bar.k.Value;              % light structural damping (5 ms)
    Bar.m.Value = mBarSet;
    Vehicle.Chassis.(ax(a)).AntiRollBar = Bar;
    Vehicle.Chassis.(ax(a)).Linkage.Bellcrank.sAntiRollBar.Value = port;
    B.bar(a) = struct('target_Nmdeg',target(a), 'k_bar_Nmdeg',Bar.k.Value, 'gain',gain, ...
        'G_radpm',G, 'port',port, 'tip',tip, 'inboard',inb, 'mount',mnt);
    inv = [inv; 1.5*mBarSet, x0(a)+inb(1), inb(3)];  invName = [invName; "anti-roll bar "+a]; %#ok<AGROW>
end

%% 5. Body = everything else (frame, driver, battery, electronics ...)
M   = Car.mass_kg;   xCG = Car.CG_mm(1)/1e3;   hCG = Car.CG_mm(3)/1e3;
mH = 0;  mxH = 0;  calFile = fullfile(resDir,'fullcar_mass_calibration.csv');
if opt.useMassCal && isfile(calFile)              % mass the template carries that we did not set
    C = readtable(calFile);  mH = C.hiddenMass_kg(end);  mxH = C.hiddenMassMoment_kgm(end);
end
mb = M - sum(inv(:,1)) - mH;
xb = (M*xCG - sum(inv(:,1).*inv(:,2)) - mxH)/mb;
zb = (M*hCG - sum(inv(:,1).*inv(:,3)))/(mb + mH);
Vehicle.Chassis.Body.m.Value   = mb;
Vehicle.Chassis.Body.sCG.Value = [xb 0 zb];
Vehicle.Chassis.Body.J.Value   = opt.J;
B.inventory = table([invName; "body (frame, driver, battery ...)"; "template parts not set here"], ...
    [inv(:,1); mb; mH], round([inv(:,2); xb; NaN]*1e3), round([inv(:,3); zb; NaN]*1e3), ...
    'VariableNames', {'Part','Mass_kg','x_mm','z_mm'});
B.bodyMass = mb;  B.bodyCG = [xb 0 zb];  B.J = opt.J;  B.hiddenMass = mH;

%% 6. Springs: preload so the car sits at design ride height
cw = Car.cornerWeights;  Wc = [mean(cw(1:2)) mean(cw(3:4))];
Fs = (Wc - mu)*g./MR;                             % static spring force (sprung load / motion ratio)
Vehicle.Chassis.Spring.Axle1.xPreload.Value = 0;  Vehicle.Chassis.Spring.Axle1.fPreload.Value = Fs(1);
Vehicle.Chassis.Spring.Axle2.xPreload.Value = 0;  Vehicle.Chassis.Spring.Axle2.fPreload.Value = Fs(2);
B.springPreload_N = Fs;  B.motionRatio = MR;

%% 7. Dampers: linear equivalent of the TTX25 curves (low-speed, +/-0.1 m/s) at the chosen clicks
D = ulm019_damper_table();
v = [linspace(-0.1,-0.005,20) linspace(0.005,0.1,20)]';
c = zeros(1,2);  cB = c;  cR = c;
for a = 1:2
    Fd = ulm019_damper_force(D, opt.clicks(a), v);
    c(a)  = abs(sum(Fd.*v)/sum(v.^2));
    cB(a) = abs(sum(Fd(v<0).*v(v<0))/sum(v(v<0).^2));
    cR(a) = abs(sum(Fd(v>0).*v(v>0))/sum(v(v>0).^2));
end
Vehicle.Chassis.Damper.Axle1.Damping.d.Value = c(1);
Vehicle.Chassis.Damper.Axle2.Damping.d.Value = c(2);
B.damper_Nspm = c;  B.damperBump_Nspm = cB;  B.damperRebound_Nspm = cR;  B.clicks = opt.clicks;

%% 8. Aero from the sheet (0 = none) and visuals
S   = readcell(xlsx,'Sheet','Setup');
CLA = sheetNum(S,'downforce');  CDA = sheetNum(S,'drag coefficient');  bal = sheetNum(S,'Aero balance');
Ae = Vehicle.Chassis.Aero;
Ae.ARef.Value = 1;  Ae.CL.Value = -CLA;  Ae.CD.Value = CDA;     % template: CL positive = lift
Ae.sPressureCentre.Value = [-L*(1 - bal/100) 0 0.30];
Vehicle.Chassis.Aero = Ae;
if CLA == 0, Vehicle.Chassis.Body.BodyGeometry.AeroOpacity.Value = 0; end   % hide the template's wings
B.aero = [CLA CDA bal];

%% 9. Steering ratio (road wheel / steering wheel) for the torque-vectoring yaw reference
TO = P('F11');  LO = P('F06');  UO = P('F09');
s  = (TO(3) - LO(3))/(UO(3) - LO(3));  kp = LO + s*(UO - LO);
arm = abs(TO(1) - kp(1));                         % steering arm about the kingpin
B.steerRatio = Vehicle.Chassis.SuspA1.Steer.Pinion.xRad.Value/arm;
B.setup = setup;
end

% ======================================================================
function [inv, nm] = addPart(inv, nm, m, xAxle, p, name)
% A pair of identical parts (left + right) at axle-local point p
inv = [inv; 2*m, xAxle + p(1), p(3)];
nm  = [nm; name + " (x2, " + (1 + (xAxle < 0)) + ")"];
end

function o = withDefaults(o, d)
f = fieldnames(d);
for i = 1:numel(f)
    if ~isfield(o, f{i}) || isempty(o.(f{i})), o.(f{i}) = d.(f{i}); end
end
end

function v = sheetNum(S, key)
row = find(cellfun(@(c) (ischar(c) || isstring(c)) && contains(string(c), key), S(:,2)), 1);
if isempty(row), error('Setup item containing "%s" not found on the sheet.', key); end
v = S{row,3};
if ~isnumeric(v), v = str2double(string(v)); end
if isempty(v) || isnan(v), v = 0; end
end
