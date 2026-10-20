function T = ulm019_read_tir(tirFile)
%ULM019_READ_TIR  Read the numeric "KEY = value" entries of a Magic Formula .tir file
%   T = ulm019_read_tir(tirFile)   ->  T.PDY1, T.FNOMIN, T.LMUY, ...  (upper-case names)
%   Text values (e.g. TYRESIDE = 'Right') are kept as char. Comments after $ are ignored.

txt = fileread(tirFile);
lines = regexp(txt, '\r?\n', 'split');
T = struct();
for i = 1:numel(lines)
    L = strtrim(lines{i});
    if isempty(L) || any(L(1) == '!$[{('), continue; end
    k = strfind(L, '$');  if ~isempty(k), L = strtrim(L(1:k(1)-1)); end
    tok = regexp(L, '^([A-Za-z][A-Za-z0-9_]*)\s*=\s*(.+)$', 'tokens', 'once');
    if isempty(tok), continue; end
    key = upper(tok{1});  v = strtrim(tok{2});
    num = str2double(v);
    if ~isnan(num)
        T.(key) = num;
    else
        T.(key) = strrep(v, '''', '');
    end
end
need = {'FNOMIN','PCY1','PDY1','PDY2','PDY3','PEY1','PEY2','PEY3','PEY4','PKY1','PKY2','PKY3', ...
        'PHY1','PHY2','PVY1','PVY2','PVY3','PVY4'};
if isfield(T,'FITTYP') && T.FITTYP >= 61, need = [need {'PKY4','PKY6','PKY7'}]; else, need = [need {'PHY3'}]; end
miss = need(~isfield(T, need));
if ~isempty(miss)
    error('ulm019_read_tir: %s is missing %s', tirFile, strjoin(miss, ', '));
end
end
