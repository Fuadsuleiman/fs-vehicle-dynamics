function R = ulm019_indep_kinematics(Car, ax)
%ULM019_INDEP_KINEMATICS  Independent suspension kinematics from hardpoints (no Simscape)
%   R = ulm019_indep_kinematics(Car, 'F')   front-left corner
%   R = ulm019_indep_kinematics(Car, 'R')   rear-left corner
%
%   Car comes from ulm019_build_vehicle (points in mm, template frame:
%   x forward, y left, z up, ground at z = 0, x from the axle's wheel centre).
%
%   Pure geometry: rigid wishbones rotate about their inboard axes, the upright
%   is a rigid body located by the two ball joints and the tie rod / toe link
%   (no steer), the rod drives the rocker, the rocker drives the damper.
%   Used to cross-check the Simscape K&C results with a completely separate method.
%
%   Outputs (R): static camber/toe, KPI, caster, scrub (at the wheel-centre plane),
%   mechanical trail, bump camber and bump steer (deg/m, +/-10 mm), motion ratio
%   (damper/wheel, + = damper shortens in bump), and curves over +/-20 mm.

p = Car.pts_mm;
if ax == 'F'
    id = {'F04','F05','F06','F07','F08','F09','F10','F11','F01','F02','F13','F14','F15','F16','F17','F18'};
else
    id = {'R04','R05','R06','R07','R08','R09','R10','R11','R01','R02','R12','R13','R14','R15','R16','R17'};
end
nm = {'LF','LR','LO','UF','UR','UO','TI','TO','WC','W2','ROD','ROCK','PIV','PV2','DR','DC'};
G = struct();
for k = 1:numel(id)
    G.(nm{k}) = p.(id{k})(:)';
end
G.Lkp = norm(G.UO - G.LO);                % ball-joint spacing
G.Ltr = norm(G.TO - G.TI);                % tie rod / toe link length
G.Lpr = norm(G.ROCK - G.ROD);             % push rod length
G.rax = G.PIV - G.PV2;                    % rocker axis

%% Steering-axis geometry at design position (ball joints)
ka = G.UO - G.LO;
R.KPI    = atan2d(-ka(2), ka(3));
R.Caster = atan2d(-ka(1), ka(3));
g = G.LO - G.LO(3)/ka(3)*ka;              % steering axis meets the ground
R.ScrubWC = G.WC(2) - g(2);               % + = axis meets ground inboard of wheel-centre plane
R.Trail   = g(1) - G.WC(1);               % + = axis meets ground ahead of wheel centre

%% Static roll-centre height (front view, design position)
% Instant centre = meeting point of the two wishbone lines projected on the y-z plane
% (inboard axis mid-point -> ball joint); roll centre = where the line from the contact
% patch to the instant centre crosses the car centreline (y = 0).
cpId = [ax '03'];
if isfield(p, cpId), cpY = p.(cpId)(2); else, cpY = G.WC(2); end
Lin = (G.LF + G.LR)/2;   Uin = (G.UF + G.UR)/2;
IC  = isect2([Lin(2) Lin(3)], [G.LO(2) G.LO(3)], [Uin(2) Uin(3)], [G.UO(2) G.UO(3)]);
RCp = isect2([cpY 0], IC, [0 0], [0 1]);
R.RCheight = RCp(2);                       % mm above ground
R.IC_yz    = IC;                           % mm

%% Heave sweep
s0 = pose(G, 0);
R.StaticCamber = s0.cam;
R.StaticToe    = s0.toe;
z0 = s0.z;
thAt = @(dz) fzero(@(th) zOf(G, th) - z0 - dz, [-0.12 0.12]);
sp = pose(G, thAt( 10));
sn = pose(G, thAt(-10));
R.BumpCamber  = (sp.cam - sn.cam)/0.020;        % deg/m
R.BumpSteer   = (sp.toe - sn.toe)/0.020;        % deg/m, + = toe-in in bump
R.MotionRatio = -(sp.dl - sn.dl)/20;            % damper/wheel
R.RockerRate  = (sp.b - sn.b)/0.020;            % rocker rotation, rad per m of wheel travel (sign: about PIV-PV2)
R.RockerAxis  = G.rax/norm(G.rax);              % unit vector PV2 -> PIV
R.RockerPivot = G.PIV;                          % mm
dzs = -20:5:20;
R.curve_dz = dzs;  R.curve_cam = zeros(size(dzs));  R.curve_toe = R.curve_cam;  R.curve_damper = R.curve_cam;
for k = 1:numel(dzs)
    s = pose(G, thAt(dzs(k)));
    R.curve_cam(k) = s.cam;  R.curve_toe(k) = s.toe;  R.curve_damper(k) = s.dl;
end
end

% ----------------------------------------------------------------------
function z = zOf(G, th)
s = pose(G, th);  z = s.z;
end

function s = pose(G, th)
% Lower arm angle th (rad) -> full corner position
LBJ = G.LF + rotv(G.LO - G.LF, G.LR - G.LF, th);
fU  = @(ph) norm(G.UF + rotv(G.UO - G.UF, G.UR - G.UF, ph) - LBJ) - G.Lkp;
ph  = fzero(fU, [-0.25 0.25]);
UBJ = G.UF + rotv(G.UO  - G.UF, G.UR - G.UF, ph);
ROD = G.UF + rotv(G.ROD - G.UF, G.UR - G.UF, ph);         % rod end rides on the upper arm
R1  = rotBetween(G.UO - G.LO, UBJ - LBJ);
a1  = UBJ - LBJ;
body = @(Q, ps) LBJ + rotv((R1*(Q - G.LO)')', a1, ps);
fT  = @(ps) norm(body(G.TO, ps) - G.TI) - G.Ltr;
ps  = fzero(fT, [-0.3 0.3]);
WC  = body(G.WC, ps);   W2 = body(G.W2, ps);
fR  = @(b) norm(G.PIV + rotv(G.ROCK - G.PIV, G.rax, b) - ROD) - G.Lpr;
b   = newton1(fR, 0);                                    % nearest root (rocker has two branches)
DR  = G.PIV + rotv(G.DR - G.PIV, G.rax, b);
sa  = (WC - W2)/norm(WC - W2);                             % outboard spin axis
s.z   = WC(3);
s.cam = -asind(sa(3));                                     % - = top in
s.toe = atan2d(sa(1), sa(2));                              % + = toe-in
s.dl  = norm(DR - G.DC);                                   % damper eye-to-eye
s.b   = b;                                                 % rocker angle (rad) from design
end

function X = isect2(p1, p2, p3, p4)
% Intersection of line p1->p2 with line p3->p4 (2-D points)
d1 = p2 - p1;  d2 = p4 - p3;
s  = [d1(:) -d2(:)] \ (p3(:) - p1(:));
X  = p1 + s(1)*d1;
end

function x = newton1(f, x)
% Scalar Newton iteration from x (finds the root nearest the start point)
for it = 1:50
    h  = 1e-7;
    fx = f(x);
    dx = -fx/((f(x + h) - fx)/h);
    x  = x + dx;
    if abs(dx) < 1e-12, return; end
end
error('ulm019_indep_kinematics: rocker position did not converge');
end

function v = rotv(v, k, a)
% Rodrigues rotation of row vector v about axis k by angle a (rad)
k = k/norm(k);
v = v*cos(a) + cross(k, v)*sin(a) + k*dot(k, v)*(1 - cos(a));
end

function Rm = rotBetween(a, b)
% Smallest rotation taking direction a onto direction b
a = a(:)/norm(a);  b = b(:)/norm(b);
v = cross(a, b);  s = norm(v);  c = dot(a, b);
if s < 1e-15, Rm = eye(3); return; end
vx = [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
Rm = eye(3) + vx + vx*vx*((1 - c)/s^2);
end
