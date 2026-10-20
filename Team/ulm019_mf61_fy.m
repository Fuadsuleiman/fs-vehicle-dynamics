function Fy = ulm019_mf61_fy(T, Fz, alpha, gamma)
%ULM019_MF61_FY  Pure lateral force, Magic Formula 6.1/6.2 (Pacejka 2012, eq. 4.E19-E30), no turn slip
%   Fy = ulm019_mf61_fy(T, Fz, alpha, gamma)
%   T      .tir coefficients from ulm019_read_tir (MF 6.1 / 6.2 file)
%   Fz [N], alpha [rad] (ISO: + alpha gives - Fy), gamma [rad] (ISO: + = top towards +y)
%   Used to verify the C16 MF 5.2 -> MF 6.2 conversion. Element-wise.

L = struct('LFZO',1,'LCY',1,'LMUY',1,'LEY',1,'LKY',1,'LKYC',1,'LHY',1,'LVY',1);
f = fieldnames(L);
for i = 1:numel(f), if isfield(T, f{i}), L.(f{i}) = T.(f{i}); end, end
g0 = @(k) getd(T, k);

Fz0  = T.FNOMIN*L.LFZO;
dfz  = (Fz - Fz0)./Fz0;
dpi  = (g0('INFLPRES') - g0('NOMPRES'))/max(g0('NOMPRES'), 1);
gs   = sin(gamma);
as   = tan(alpha);
Kya  = T.PKY1*Fz0*(1 + g0('PPY1')*dpi).*(1 - T.PKY3*abs(gs)) ...
       .*sin(g0('PKY4')*atan((Fz./Fz0)./((T.PKY2 + g0('PKY5')*gs.^2)*(1 + g0('PPY2')*dpi))))*L.LKY;
SVyg = Fz.*(T.PVY3 + T.PVY4*dfz).*gs*L.LKYC*L.LMUY;
SVy  = Fz.*(T.PVY1 + T.PVY2*dfz)*L.LVY*L.LMUY + SVyg;
Kyg0 = Fz.*(g0('PKY6') + g0('PKY7')*dfz)*(1 + g0('PPY5')*dpi)*L.LKYC;
SHy  = (T.PHY1 + T.PHY2*dfz)*L.LHY + (Kyg0.*gs - SVyg)./(Kya + 1e-6*sign(Kya + eps));
ay   = as + SHy;
Cy   = T.PCY1*L.LCY;
muy  = (T.PDY1 + T.PDY2*dfz)*(1 + g0('PPY3')*dpi + g0('PPY4')*dpi^2).*(1 - T.PDY3*gs.^2)*L.LMUY;
Dy   = muy.*Fz;
Ey   = (T.PEY1 + T.PEY2*dfz).*(1 + g0('PEY5')*gs.^2 - (T.PEY3 + T.PEY4*gs).*sign(ay))*L.LEY;
Ey   = min(Ey, 1);
By   = Kya./(Cy*Dy + 1e-6);
Fy   = Dy.*sin(Cy*atan(By.*ay - Ey.*(By.*ay - atan(By.*ay)))) + SVy;
Fy(Fz <= 0) = 0;
end

function v = getd(T, k)
if isfield(T, k), v = T.(k); else, v = 0; end
end
