function A = ulm019_skidpad_limit_analyse(R, Rc, lineTol, fitRange, g)
%ULM019_SKIDPAD_LIMIT_ANALYSE  Limit, balance and gradients from one skidpad limit run
%   A = ulm019_skidpad_limit_analyse(R, Rc, lineTol, fitRange, g)
%   R         raw signals on a regular grid (grabRaw in ulm019_fullcar_skidpad_limit), plus
%             R.dRamp (start of the ramp, m along the course) and R.xCG (CG x in the logged
%             frame, negative = behind it)
%   Rc        circle radius (m); lineTol: 'off the line' threshold (m); fitRange: g range for
%             the gradients; g = 9.81
%
%   The logged position and velocity belong to the vehicle frame at the front axle; body slip
%   and lateral acceleration are taken at the CG. Signals are smoothed over 0.5 s.
%   A.ayPeak   highest lateral g in the ramp (before any spin, body slip < 15 deg)
%   A.ayLine   highest lateral g while still within lineTol of the line (NaN if never)
%   A.limitedBy  axle with the larger slip angle at the peak ('front (understeer)' / 'rear ...')
%   A.steerGrad, A.usGrad, A.rollGrad   gradients per g over fitRange; A.lltd1g at 1 g
%   A.shareF   front axle share of the cornering force (%), A.shareF1g, A.shareFPeak

A = struct('ok', false, 'msg', '');
t = R.t;  d = R.d;  dRamp = R.dRamp;  dt = t(2) - t(1);  n = numel(t);
sm = @(s) movmean(s, max(1, round(0.5/dt)));
lap1 = d > 62 & d < dRamp - 2;
if ~any(d > dRamp + 10)
    A.msg = sprintf('run ended %.0f m along the course, before the ramp (%.0f m)', max(d), dRamp);
    return
end

%% Velocities in the vehicle frame, body slip and lateral acceleration at the CG
v = hypot(R.vx, R.vy);
if std(R.vx(lap1)) > 0.3*mean(v(lap1))            % logged in the world frame
    vxb =  cos(R.yaw).*R.vx + sin(R.yaw).*R.vy;
    vyb = -sin(R.yaw).*R.vx + cos(R.yaw).*R.vy;
    A.frame = 'world';
else                                               % logged in the vehicle frame
    vxb = R.vx;  vyb = R.vy;  A.frame = 'vehicle';
end
rY   = gradient(R.yaw, dt);                        % yaw rate from the unwrapped yaw angle
vyCG = vyb + R.xCG*rY;                             % lateral velocity at the CG
beta = atan2(vyCG, vxb);
vCG  = hypot(vxb, vyCG);
turn = sign(mean(rY(lap1)));                       % +1 = left turn
A.ay   = sm(vCG.*gradient(R.yaw + beta, dt))/g*turn;   % centripetal (path curvature x speed)
A.beta = -sm(beta)*turn*180/pi;                    % nose into the turn = positive
A.yawRateCheck = mean(R.nYaw(lap1))/mean(rY(lap1));   % logged / derived yaw rate (should be 1)

%% Roll, load transfer, slip angles, steering, distance off the line
st = d >= 45 & d <= 50;                            % entry straight at 6 m/s: static reference
A.roll = abs(sm(R.roll - mean(R.roll(st))))*180/pi;
Fz = sm(abs(R.Fz));
dF = turn*([Fz(:,2) - Fz(:,1), Fz(:,4) - Fz(:,3)] - ...
           repmat(mean([Fz(st,2) - Fz(st,1), Fz(st,4) - Fz(st,3)], 1), n, 1))/2;
A.lltd = 100*dF(:,1)./sum(dF, 2);
al = abs(R.aSlip);
if max(max(al(lap1,:))) < 0.2, al = al*180/pi; end   % rad -> deg (about 1 deg at 0.4 g)
al = sm(al);
A.aF = mean(al(:,1:2), 2);  A.aR = mean(al(:,3:4), 2);  A.dAlpha = A.aF - A.aR;
A.steer = sm(R.steer)*turn*180/pi;
A.e = hypot(R.x, R.y - turn*Rc) - Rc;              % + = wide (measured at the front axle)
A.offsetLap1 = mean(A.e(lap1));
A.eRel = sm(A.e - A.offsetLap1);
A.v = vCG;  A.d = d;  A.t = t;

%% Front axle share of the cornering force (vehicle frame, steered front wheels)
sr = 0.249;  if isfield(R,'B') && isfield(R.B,'steerRatio'), sr = R.B.steerRatio; end
dl = A.steer*pi/180*sr;                            % mean road-wheel steer angle (rad)
Fy = sm(R.Fy);  Fx = sm(R.Fx);
latF = sum(Fy(:,1:2), 2).*cos(dl) + sum(Fx(:,1:2), 2).*sin(dl);
latR = sum(Fy(:,3:4), 2);
A.shareF = 100*latF./(latF + latR);

%% Limit
ramp = d >= dRamp;
k0   = find(ramp, 1);
kSpin = find(ramp & abs(A.beta) >= 15, 1);   if isempty(kSpin), kSpin = n + 1; end
edge = round(0.5/dt);                              % derivatives and smoothing are unreliable
seg  = find(ramp);  seg = seg(seg < kSpin & seg <= n - edge);   % in the last half second
if numel(seg) < 50
    A.msg = sprintf(['body slip passed 15 deg right after the ramp start (there: %.2f m off the ' ...
                     'line, body slip %.1f deg, %.2f g; velocities in the %s frame, yaw-rate check %.2f)'], ...
                     A.eRel(k0), A.beta(k0), A.ay(k0), A.frame, A.yawRateCheck);
    return
end
[A.ayPeak, j] = max(A.ay(seg));  A.kPeak = seg(j);
A.betaPeak = A.beta(A.kPeak);  A.vPeak = vCG(A.kPeak);
win = max(1, A.kPeak - 12):min(n, A.kPeak + 12);
if mean(A.dAlpha(win)) > 0, A.limitedBy = 'front (understeer)'; else, A.limitedBy = 'rear (oversteer)'; end
kOff = find(ramp & abs(A.eRel) >= lineTol, 1);   if isempty(kOff), kOff = n + 1; end
segL = seg(seg < kOff);
if isempty(segL)
    A.ayLine = NaN;  A.kLine = NaN;
else
    [A.ayLine, j] = max(A.ay(segL));  A.kLine = segL(j);
end
A.spun = kSpin <= n;

%% Gradients in the near-linear range, LLTD at 1 g
lin = seg(A.ay(seg) >= fitRange(1) & A.ay(seg) <= fitRange(2));
A.steerGrad = slope(A.ay(lin), A.steer(lin));
A.usGrad    = slope(A.ay(lin), A.dAlpha(lin));
A.rollGrad  = slope(A.ay(lin), A.roll(lin));
A.lltd1g    = mean(A.lltd(seg(abs(A.ay(seg) - 1) < 0.05)));
A.shareF1g  = mean(A.shareF(seg(abs(A.ay(seg) - 1) < 0.05)));
A.shareFPeak = mean(A.shareF(max(1, A.kPeak - 12):min(n, A.kPeak + 12)));
A.kPlot = find(d >= dRamp - 30 & (1:n)' <= min(kSpin + 50, n));
A.ok = true;
end

function s = slope(x, y)
ok = ~isnan(x) & ~isnan(y);
if nnz(ok) < 10, s = NaN; return, end
c = polyfit(x(ok), y(ok), 1);  s = c(1);
end
