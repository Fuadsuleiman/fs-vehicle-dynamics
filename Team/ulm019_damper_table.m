function D = ulm019_damper_table(xlsxFile)
%ULM019_DAMPER_TABLE  Read the Öhlins TTX25 C12/R12 low-speed sweep (sheet Simscape_C12)
%   D = ulm019_damper_table()            reads Team/Dampers/ULM019_TTX25_damper_data.xlsx
%   D.v [m/s, + = extension], D.clicks [LS clicks from closed], D.F [N] (rows = v, cols = clicks)
if nargin < 1
    xlsxFile = fullfile(currentProject().RootFolder,'Team','Dampers','ULM019_TTX25_damper_data.xlsx');
end
C = readcell(xlsxFile, 'Sheet', 'Simscape_C12');
hdr = string(C(2,2:end));
D.clicks = str2double(regexp(hdr, '(?<=LS )\d+', 'match', 'once'));
rows = cellfun(@(c) isnumeric(c) && isscalar(c) && ~isnan(c), C(:,1));
M = cell2mat(C(rows, 1:numel(hdr)+1));
D.v = M(:,1);
D.F = M(:,2:end);
[D.v, i] = sort(D.v);  D.F = D.F(i,:);
if any(isnan(D.clicks)) || size(D.F,2) ~= numel(D.clicks)
    error('Could not read the click settings from sheet Simscape_C12 of %s', xlsxFile);
end
end
