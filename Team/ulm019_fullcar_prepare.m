function [Vehicle, Car, B] = ulm019_fullcar_prepare(mdl, maneuver, setup, opt)
%ULM019_FULLCAR_PREPARE  Load sm_car with ULM019 and one anti-roll bar setting, ready to simulate
%   [Vehicle, Car, B] = ulm019_fullcar_prepare(mdl, maneuver, setup, opt)
%   mdl       'sm_car'
%   maneuver  template event: 'Skidpad', 'CRG Hockenheim F', 'WOT Braking', ...
%   setup     .barF, .barR at the wheels [N*m/deg] (see ulm019_build_fullcar)
%   opt       options for ulm019_build_fullcar, plus
%             .torqueVectoring  false (default): equal torque left/right, so the car's balance
%                               is purely mechanical (springs, bars, tyres). true: template
%                               yaw-rate torque vectoring, with ULM019's steering ratio.
%             .explorer         true opens Multibody Explorer during the run (default false)
%             .startOffset      true (default): start the car at its settled height and pitch
%                               from fullcar_start_offset.csv (ulm019_fullcar_startcheck), so it
%                               does not drop onto the road at t = 0
%
%   Puts Vehicle, Init, Maneuver, Driver and Control in the base workspace (where sm_car reads
%   them). Never saves the model: close it with close_system('sm_car',0).

if nargin < 4, opt = struct(); end
if ~isfield(opt,'torqueVectoring'), opt.torqueVectoring = false; end
if ~isfield(opt,'explorer'),        opt.explorer = false; end
if ~isfield(opt,'startOffset'),     opt.startOffset = true; end
if ~bdIsLoaded(mdl), load_system(mdl); end

[Vehicle, Car, B] = ulm019_build_fullcar(setup, opt);
assignin('base','Vehicle',Vehicle);
sm_car_config_vehicle(mdl, true);                 % select variants from Vehicle
sm_car_config_maneuver(mdl, maneuver);            % loads Init, Maneuver, Driver for the event

% Wheel speeds at the start for the C16 rolling radius (template values are for its own tyre)
Init = evalin('base','Init');
v0 = Init.Chassis.vChassis.Value(1);
Init.Axle1.nWheel.Value = [v0 v0 0]/B.rollingRadius(1) + [0 0 B.rollingRadius(1)];
Init.Axle2.nWheel.Value = [v0 v0 0]/B.rollingRadius(2) + [0 0 B.rollingRadius(2)];
% Start height and pitch: the template places the car about 0.11 m above the road (it falls,
% lands and bounces for ~1 s). Start it where it settles instead (same for every bar/spring
% setting: the spring preload always keeps the design ride height).
B.startOffset = [0 0];
offFile = fullfile(currentProject().RootFolder,'Team','Results','ULM019','fullcar_start_offset.csv');
if opt.startOffset && isfile(offFile)
    O = readtable(offFile);
    B.startOffset = [O.dz_m(end) O.dPitch_rad(end)];
    Init.Chassis.sChassis.Value(3) = Init.Chassis.sChassis.Value(3) + B.startOffset(1);
    Init.Chassis.aChassis.Value(2) = Init.Chassis.aChassis.Value(2) + B.startOffset(2);
end
assignin('base','Init',Init);

% Torque vectoring (template default is ON; config_vehicle re-copies it, so set it after)
TV = sm_car_controlparam_Ideal_L1_R1_L2_R2_achilles;
if opt.torqueVectoring
    TV.aStr_to_aWhl = B.steerRatio;               % ULM019 road-wheel / steering-wheel ratio
else
    TV.vx_enable = 1e3;                           % never enabled
    TV.max_torque_delta = 0;
end
Control = evalin('base','Control');
Control.Ideal_L1_R1_L2_R2_achilles = TV;
Control.TrqVec = TV;
assignin('base','Control',Control);
B.torqueVectoring = opt.torqueVectoring;

onoff = {'off','on'};
try                                               % 3D window during the run (Multibody Explorer)
    set_param(mdl,'SimMechanicsOpenEditorOnUpdate', onoff{1 + opt.explorer});
catch
end
end
