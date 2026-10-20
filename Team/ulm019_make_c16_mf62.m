function info = ulm019_make_c16_mf62(c16File, baseFile, outFile, sc)
%ULM019_MAKE_C16_MF62  Convert the Continental C16 MF 5.2 .tir into an MF 6.2 file for Simscape
%   info = ulm019_make_c16_mf62(c16File, baseFile, outFile, sc)
%   c16File   C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir (MF 5.2, Continental)
%   baseFile  an MF 6.2 file that the Simscape Multibody tyre block accepts (template's
%             fsae190_50R10.tir): used ONLY as the list of parameters the block needs
%   outFile   MF 6.2 file to write (keep it out of Git: derived from confidential data)
%   sc        Continental track scaling (e.g. LMUY 0.77, LEY 0.55, LCY 0.98, LGAY 0.8,
%             LMUX 0.72, LXAL 1.36, LYKA 1.30, LS 1.5); optional tyreMass [kg], tyreIxx,
%             tyreIyy [kg*m^2]: the rotating wheel Simscape puts at the wheel centre (tyre + rim;
%             defaults 8.5 kg = rim 4.0 + tyre 4.5 from the input sheet, 0.14 / 0.26 kg*m^2)
%
%   Conversion (both files use the TYDEX/ISO W-axis convention, so no sign changes; the C16 was
%   measured as a RIGHT tyre, so TYRESIDE stays 'Right' and Simscape mirrors it on the left side
%   of the car when the tyre block's "Tire side" is set to Left):
%   - pure lateral and longitudinal force: MF 6.2 contains MF 5.2 as a special case
%     (PKY4 = 2, PKY5 = PEY5 = 0, pressure terms 0 at the nominal 80 kPa);
%   - MF 5.2 camber scaling LGAY does not exist in 6.2: it is built into the camber
%     coefficients (PDY3, PEY4, PKY3, PVY3, PVY4);
%   - MF 5.2 camber shift PHY3 is replaced by the 6.2 camber stiffness PKY6/PKY7, fitted so
%     the camber-induced horizontal shift matches over 230-1600 N (valid for the given LMUY);
%   - vertical model made linear (88.37 N/mm, as measured by Continental);
%   - relaxation (lateral structural stiffness) from the C16 relaxation length at FNOMIN;
%   - aligning/overturning/rolling: C16 values where the term exists in both versions
%     (QDZ3 multiplies gamma in 5.2 but |gamma| in 6.2, so it is set to 0; small effect on Mz).
%   Every value written is listed in info.set for traceability.

C = ulm019_read_tir(c16File);
txt = fileread(baseFile);
g = 1;  if isfield(sc,'LGAY'), g = sc.LGAY; end
lmuy = 1;  if isfield(sc,'LMUY'), lmuy = sc.LMUY; end

% PKY6/PKY7: match (Kyg0*gamma - SVyg)/Kya to the 5.2 camber shift PHY3*g*gamma
Fz0 = C.FNOMIN;  Fz = linspace(230, 1600, 60)';  dfz = (Fz - Fz0)/Fz0;
Kya = C.PKY1*Fz0*sin(2*atan(Fz/(C.PKY2*Fz0)));
y   = C.PHY3*g*Kya./Fz + (C.PVY3*g + C.PVY4*g*dfz)*lmuy;
p   = [ones(size(dfz)) dfz] \ y;                         % y = PKY6 + PKY7*dfz
R0  = C.UNLOADED_RADIUS;
sigY = C.PTY1*sin(2*atan(1/C.PTY2))*R0;                  % 5.2 relaxation length at FNOMIN
Kx0  = Fz0*C.PKX1;                                       % slip stiffness at FNOMIN (N per unit slip)

vals = { ...
 % --- model, dimensions, operating conditions
 'FITTYP',62; 'LONGVL',C.LONGVL; 'VXLOW',1;
 'UNLOADED_RADIUS',R0; 'WIDTH',C.WIDTH; 'RIM_RADIUS',C.RIM_RADIUS; 'RIM_WIDTH',C.RIM_WIDTH; 'ASPECT_RATIO',C.ASPECT_RATIO;
 'INFLPRES',80000; 'NOMPRES',80000;
 'MASS',fld(sc,'tyreMass',8.5); 'IXX',fld(sc,'tyreIxx',0.14); 'IYY',fld(sc,'tyreIyy',0.26);
 'BELT_MASS',3.0; 'BELT_IXX',0.06; 'BELT_IYY',0.11;
 % --- vertical: linear 88.37 N/mm, effective rolling radius from C16
 'FNOMIN',Fz0; 'VERTICAL_STIFFNESS',C.VERTICAL_STIFFNESS; 'VERTICAL_DAMPING',C.VERTICAL_DAMPING;
 'BREFF',C.BREFF; 'DREFF',C.DREFF; 'FREFF',C.FREFF; 'Q_RE0',1; 'Q_V1',0; 'Q_V2',0; 'Q_FZ2',0;
 'Q_FCX',0; 'Q_FCY',0; 'Q_CAM',0; 'PFZ1',0; 'Q_FCY2',0; 'Q_CAM1',0; 'Q_CAM2',0; 'Q_CAM3',0;
 'Q_FYS1',0; 'Q_FYS2',0; 'Q_FYS3',0;
 % --- structural (relaxation)
 'LONGITUDINAL_STIFFNESS',Kx0/0.15; 'LATERAL_STIFFNESS',abs(C.PKY1*Fz0*sin(2*atan(1/C.PKY2)))/sigY;
 'PCFX1',0; 'PCFX2',0; 'PCFX3',0; 'PCFY1',0; 'PCFY2',0; 'PCFY3',0;
 % --- validity ranges (widened so the block never clips loads at the cornering limit)
 'PRESMIN',60000; 'PRESMAX',100000; 'FZMIN',50; 'FZMAX',2500; 'KPUMIN',-0.3; 'KPUMAX',0.3;
 'ALPMIN',-0.35; 'ALPMAX',0.35; 'CAMMIN',-0.1047; 'CAMMAX',0.1047;
 % --- scaling (Continental exemplary values for operating temperature; LGAY built in below)
 'LFZO',1; 'LCX',1; 'LMUX',fld(sc,'LMUX',1); 'LEX',1; 'LKX',1; 'LHX',1; 'LVX',1;
 'LCY',fld(sc,'LCY',1); 'LMUY',lmuy; 'LEY',fld(sc,'LEY',1); 'LKY',1; 'LKYC',1; 'LKZC',1;
 'LHY',1; 'LVY',1; 'LTR',1; 'LRES',0; 'LXAL',fld(sc,'LXAL',1); 'LYKA',fld(sc,'LYKA',1);
 'LVYKA',1; 'LS',fld(sc,'LS',1); 'LMX',1; 'LVMX',1; 'LMY',1; 'LMP',1;
 % --- longitudinal (identical in 5.2 and 6.2; pressure terms 0)
 'PCX1',C.PCX1; 'PDX1',C.PDX1; 'PDX2',C.PDX2; 'PDX3',C.PDX3; 'PEX1',C.PEX1; 'PEX2',C.PEX2;
 'PEX3',C.PEX3; 'PEX4',C.PEX4; 'PKX1',C.PKX1; 'PKX2',C.PKX2; 'PKX3',C.PKX3; 'PHX1',C.PHX1;
 'PHX2',C.PHX2; 'PVX1',C.PVX1; 'PVX2',C.PVX2; 'PPX1',0; 'PPX2',0; 'PPX3',0; 'PPX4',0;
 'RBX1',C.RBX1; 'RBX2',C.RBX2; 'RBX3',0; 'RCX1',C.RCX1; 'REX1',C.REX1; 'REX2',C.REX2; 'RHX1',C.RHX1;
 % --- lateral (LGAY = g built into the camber terms)
 'PCY1',C.PCY1; 'PDY1',C.PDY1; 'PDY2',C.PDY2; 'PDY3',C.PDY3*g^2;
 'PEY1',C.PEY1; 'PEY2',C.PEY2; 'PEY3',C.PEY3; 'PEY4',C.PEY4*g; 'PEY5',0;
 'PKY1',C.PKY1; 'PKY2',C.PKY2; 'PKY3',C.PKY3*g; 'PKY4',2; 'PKY5',0; 'PKY6',p(1); 'PKY7',p(2);
 'PHY1',C.PHY1; 'PHY2',C.PHY2; 'PVY1',C.PVY1; 'PVY2',C.PVY2; 'PVY3',C.PVY3*g; 'PVY4',C.PVY4*g;
 'PPY1',0; 'PPY2',0; 'PPY3',0; 'PPY4',0; 'PPY5',0;
 'RBY1',C.RBY1; 'RBY2',C.RBY2; 'RBY3',C.RBY3; 'RBY4',0; 'RCY1',C.RCY1; 'REY1',C.REY1; 'REY2',C.REY2;
 'RHY1',C.RHY1; 'RHY2',C.RHY2; 'RVY1',C.RVY1; 'RVY2',C.RVY2; 'RVY3',C.RVY3; 'RVY4',C.RVY4;
 'RVY5',C.RVY5; 'RVY6',C.RVY6;
 % --- overturning, rolling resistance, aligning (secondary for vehicle motion)
 'QSX1',C.QSX1; 'QSX2',C.QSX2; 'QSX3',C.QSX3; 'QSX4',0; 'QSX5',0; 'QSX6',0; 'QSX7',0; 'QSX8',0;
 'QSX9',0; 'QSX10',0; 'QSX11',0; 'QSX12',0; 'QSX13',0; 'QSX14',0; 'PPMX1',0;
 'QSY1',abs(C.QSY1); 'QSY2',0; 'QSY3',0; 'QSY4',0; 'QSY5',0; 'QSY6',0; 'QSY7',1; 'QSY8',0;
 'QBZ1',C.QBZ1; 'QBZ2',C.QBZ2; 'QBZ3',C.QBZ3; 'QBZ4',C.QBZ4; 'QBZ5',C.QBZ5; 'QBZ9',C.QBZ9; 'QBZ10',C.QBZ10;
 'QCZ1',C.QCZ1; 'QDZ1',C.QDZ1; 'QDZ2',C.QDZ2; 'QDZ3',0; 'QDZ4',C.QDZ4; 'QDZ6',C.QDZ6; 'QDZ7',C.QDZ7;
 'QDZ8',C.QDZ8; 'QDZ9',C.QDZ9; 'QDZ10',0; 'QDZ11',0; 'QEZ1',C.QEZ1; 'QEZ2',C.QEZ2; 'QEZ3',C.QEZ3;
 'QEZ4',C.QEZ4; 'QEZ5',C.QEZ5; 'QHZ1',C.QHZ1; 'QHZ2',C.QHZ2; 'QHZ3',C.QHZ3; 'QHZ4',C.QHZ4;
 'PPZ1',0; 'PPZ2',0; 'SSZ1',C.SSZ1; 'SSZ2',C.SSZ2; 'SSZ3',C.SSZ3; 'SSZ4',C.SSZ4 };

missing = {};
for i = 1:size(vals,1)
    key = vals{i,1};  val = vals{i,2};
    pat = ['^(' key '\s*=)\s*[-+0-9.eE]+'];
    if isempty(regexp(txt, pat, 'once', 'lineanchors'))
        missing{end+1} = key; %#ok<AGROW>
        continue
    end
    txt = regexprep(txt, pat, ['$1 ' sprintf('%.10g', val)], 'lineanchors');
end
if ~isempty(missing)
    error('ulm019_make_c16_mf62: base file has no entry for %s', strjoin(missing, ', '));
end
txt = regexprep(txt, '^(TYRESIDE\s*=\s*)''\w+''', '$1''Right''', 'lineanchors');
% header: strip the base file's comment block and state what this file is
txt = regexprep(txt, '^(![^\n]*\n)+', '', 'once');
hdr = sprintf(['!\n! ULM019 tyre: Continental C16 205/470 R13, 80 kPa - converted MF 5.2 -> MF 6.2\n' ...
    '! Generated by ulm019_make_c16_mf62.m on %s. Do not edit; regenerate instead.\n' ...
    '! Source: C16_CONTINENTAL_FORMULASTUDENT_205_470_R13_80kPa.tir (Continental AG,\n' ...
    '!   proprietary and confidential - do not distribute or commit to Git).\n' ...
    '! Track scaling (Continental, operating temperature): LMUY %.2f LMUX %.2f LEY %.2f\n' ...
    '!   LCY %.2f LXAL %.2f LYKA %.2f LS %.2f; LGAY %.2f built into the camber terms.\n' ...
    '! PKY6/PKY7 fitted to the 5.2 camber shift (valid for LMUY = %.2f).\n!\n'], ...
    datestr(now, 'yyyy-mm-dd HH:MM'), lmuy, fld(sc,'LMUX',1), fld(sc,'LEY',1), fld(sc,'LCY',1), ...
    fld(sc,'LXAL',1), fld(sc,'LYKA',1), fld(sc,'LS',1), g, lmuy);
fid = fopen(outFile, 'w');  fprintf(fid, '%s', [hdr txt]);  fclose(fid);
info.set = vals;  info.PKY6 = p(1);  info.PKY7 = p(2);  info.sigmaY = sigY;
end

function v = fld(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
