function road = ulm019_road(kind, speed, dt, opt)
%ULM019_ROAD  Road input for the quarter-car ride model
%   road = ulm019_road('iso8608', speed, dt, opt)  random road, ISO 8608 PSD
%          opt.class 'A' (very good) or 'B' (good), opt.length [m], opt.seed (integer)
%   road = ulm019_road('bump', speed, dt, opt)     single half-cosine bump
%          opt.height [m], opt.bumpLength [m]
%   speed [m/s], dt [s]. Output: road.t, road.zr [m, + up], road.dt, road.name.
%   Phases come from a Park-Miller generator (exact integer arithmetic), so the road is
%   reproducible and identical in MATLAB and Octave.

switch lower(kind)
    case 'iso8608'
        Gd0 = struct('A',16e-6,'B',64e-6,'C',256e-6);       % m^3 at n0 = 0.1 cycle/m (geometric mean)
        G0  = Gd0.(upper(opt.class));
        n0  = 0.1;  dn = 0.005;
        n   = (0.02:dn:5)';                                 % 50 m down to 0.2 m wavelength
        A   = sqrt(2*G0*(n/n0).^(-2)*dn);
        phi = 2*pi*parkMiller(numel(n), opt.seed);          % random phases, same in MATLAB and Octave
        x   = (0:speed*dt:opt.length)';
        zr  = zeros(size(x));
        for i = 1:numel(n)
            zr = zr + A(i)*cos(2*pi*n(i)*x + phi(i));
        end
        ramp = min(x/5, 1);                                 % fade in over the first 5 m
        road.zr   = zr.*ramp;
        road.name = sprintf('ISO 8608 class %s, %.0f m/s', upper(opt.class), speed);
    case 'bump'
        lead = 2*speed;  tail = 2*speed;                    % 2 s before and after
        x  = (0:speed*dt:lead + opt.bumpLength + tail)';
        xb = x - lead;
        zr = zeros(size(x));
        on = xb >= 0 & xb <= opt.bumpLength;
        zr(on) = opt.height/2*(1 - cos(2*pi*xb(on)/opt.bumpLength));
        road.zr   = zr;
        road.name = sprintf('%.0f mm bump over %.2f m, %.0f m/s', opt.height*1e3, opt.bumpLength, speed);
    otherwise
        error('Unknown road kind "%s".', kind);
end
road.t  = x/speed;
road.dt = dt;
end

function u = parkMiller(N, seed)
% Park-Miller minimal-standard generator, N uniform numbers in (0,1)
m = 2147483647;  a = 16807;
s = mod(floor(abs(seed))*7919 + 12345, m);  if s == 0, s = 1; end
u = zeros(N,1);
for i = 1:N
    s = mod(a*s, m);
    u(i) = s/m;
end
end
