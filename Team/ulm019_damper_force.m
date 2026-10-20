function F = ulm019_damper_force(D, clicks, vExt)
%ULM019_DAMPER_FORCE  Öhlins TTX25 MkII (C12/R12, HS 4.3 turns) force from the dyno table
%   F = ulm019_damper_force(D, clicks, vExt)
%   D       table from ulm019_damper_table: D.v [m/s, + = extension], D.clicks, D.F [N]
%   clicks  low-speed clicks from fully closed (0 = stiffest). Between measured settings
%           the force is interpolated linearly in clicks (an approximation).
%   vExt    damper velocity [m/s], + = extension (rebound), - = compression
%   F       damper force [N], + = rebound (resists extension), - = compression
%   Beyond the +/-0.25 m/s dyno range the last slope is extended linearly.

c  = min(max(clicks, D.clicks(1)), D.clicks(end));
k  = find(D.clicks <= c, 1, 'last');
if k == numel(D.clicks)
    Fc = D.F(:,k);
else
    w  = (c - D.clicks(k))/(D.clicks(k+1) - D.clicks(k));
    Fc = (1-w)*D.F(:,k) + w*D.F(:,k+1);
end
F = interp1(D.v, Fc, vExt, 'linear', 'extrap');
end
