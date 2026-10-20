function sc = ulm019_tyre_scaling()
%ULM019_TYRE_SCALING  Continental's exemplary C16 scaling to FS track grip (operating temperature)
%   sc = ulm019_tyre_scaling()
%   One place for the scaling used by the full-car tyre file (ulm019_check_tyre,
%   ulm019_build_fullcar). The steady-state ARB decision uses the same LMUY/LEY/LCY/LGAY.
sc = struct('LMUY',0.77,'LEY',0.55,'LCY',0.98,'LGAY',0.8, ...
            'LMUX',0.72,'LXAL',1.36,'LYKA',1.30,'LS',1.5);
end
