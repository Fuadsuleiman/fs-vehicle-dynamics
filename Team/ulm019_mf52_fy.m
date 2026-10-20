function Fy = ulm019_mf52_fy(T, Fz, alpha, gamma, sc)
%ULM019_MF52_FY  Pure lateral force, Magic Formula 5.2 (Pacejka 2006, sec. 4.3.2 / MF-Tyre 5.2)
%   Fy = ulm019_mf52_fy(T, Fz, alpha, gamma, sc)
%   T      .tir coefficients from ulm019_read_tir
%   Fz     vertical load [N] (> 0)
%   alpha  slip angle [rad], gamma inclination angle [rad], in the file's own sign convention
%   sc     optional struct of scaling factors that override the file (e.g. sc.LMUY = 0.77)
%   Element-wise: Fz, alpha, gamma can be arrays of the same size (or scalars).

L = struct('LFZO',1,'LCY',1,'LMUY',1,'LEY',1,'LKY',1,'LHY',1,'LVY',1,'LGAY',1);
f = fieldnames(L);
for i = 1:numel(f)
    if isfield(T, f{i}), L.(f{i}) = T.(f{i}); end
    if nargin > 4 && isfield(sc, f{i}), L.(f{i}) = sc.(f{i}); end
end

Fz0  = T.FNOMIN*L.LFZO;
dfz  = (Fz - Fz0)./Fz0;
gy   = gamma*L.LGAY;
SHy  = (T.PHY1 + T.PHY2*dfz)*L.LHY + T.PHY3*gy;
SVy  = Fz.*((T.PVY1 + T.PVY2*dfz)*L.LVY + (T.PVY3 + T.PVY4*dfz).*gy)*L.LMUY;
ay   = alpha + SHy;
Cy   = T.PCY1*L.LCY;
muy  = (T.PDY1 + T.PDY2*dfz).*(1 - T.PDY3*gy.^2)*L.LMUY;
Dy   = muy.*Fz;
Ey   = (T.PEY1 + T.PEY2*dfz).*(1 - (T.PEY3 + T.PEY4*gy).*sign(ay))*L.LEY;
Ey   = min(Ey, 1);
Kya  = T.PKY1*Fz0*sin(2*atan(Fz./(T.PKY2*Fz0)))*L.LKY.*(1 - T.PKY3*abs(gy));
By   = Kya./(Cy*Dy);
Fy   = Dy.*sin(Cy*atan(By.*ay - Ey.*(By.*ay - atan(By.*ay)))) + SVy;
Fy(Fz <= 0) = 0;
end
