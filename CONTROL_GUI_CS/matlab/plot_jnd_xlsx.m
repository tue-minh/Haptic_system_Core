%% plot_jnd_xlsx.m
% Analyse the JND (just-noticeable difference) experiment workbook exported
% from ControlGui_CS ("JND data_12 ppl.xlsx": one sheet P01..P12 per
% participant, five 5-column blocks A50..E50 = [Trial, deltaP, Result, Action, Switch]).
%
% Definitions (paper Sec. III-B, IV-D):
%   Reversal : sign change of diff(deltaP) (zero steps ignored)
%   JND      : mean deltaP of the LAST 8 reversals of each staircase [kPa]
%   Weber k  : JND / Pref   (Pref = 50 kPa, parsed from the block header)
%   Step-reduction accuracy: % 'R' from the trial after the first Switch >= 4 to the end
%
% Outputs:
%   Console : Table V, staircase protocol stats, Friedman / Wilcoxon / Holm results,
%             per-participant table
%   Fig. 1  : JND per chamber (Paper Fig. 9) with Weber-k overlay axis
%   Fig. 2  : representative staircase (Paper Fig. 5c)
%   Fig. 3  : Base (A,B,C) vs Side-Wall (D,E) paired comparison
%
% Usage:
%   plot_jnd_xlsx()                                  % file picker (starts in ../ControlGui.Wpf/recordings)
%   plot_jnd_xlsx('auto')                            % loads "JND data_12 ppl.xlsx" if present, else picker
%   plot_jnd_xlsx('path/to/file.xlsx')               % explicit workbook
%   plot_jnd_xlsx('auto', 'export')                  % also save 300-DPI PNG + vector PDF into ./exports
%   plot_jnd_xlsx('auto', 'staircase', 'P05', 'C')   % choose participant / chamber for Fig. 2 (default P01, A)
%
% No Statistics Toolbox required (Friedman, Wilcoxon, Holm are implemented locally).

function plot_jnd_xlsx(varargin)
    opts = localParseArgs(varargin{:});
    if isempty(opts.xlsxPath)
        disp('Cancelled / no workbook selected.');
        return;
    end
    if ~isfile(opts.xlsxPath)
        error('Workbook not found: %s', opts.xlsxPath);
    end

    D = localParseJndWorkbook(opts.xlsxPath);
    S = localComputeStats(D);

    localPrintTableV(D, S);
    localPrintProtocol(D);
    localPrintStats(S);
    localPrintPerParticipant(D, S);

    thisDir = fileparts(mfilename('fullpath'));
    exportDir = fullfile(thisDir, 'exports');

    fig1 = localPlotFig1(D, S);
    fig2 = localPlotFig2(D, opts.participant, opts.chamber);
    fig3 = localPlotFig3(D, S);

    if opts.doExport
        if ~isfolder(exportDir)
            mkdir(exportDir);
        end
        localExportFig(fig1, fullfile(exportDir, 'jnd_fig1_chamber_jnd'));
        localExportFig(fig2, fullfile(exportDir, 'jnd_fig2_staircase'));
        localExportFig(fig3, fullfile(exportDir, 'jnd_fig3_base_vs_sidewall'));
        fprintf('Exported figures to %s\n', exportDir);
    end
end

%% ---------------------------------------------------------------- args

function opts = localParseArgs(varargin)
    opts = struct('xlsxPath', '', 'doExport', false, 'participant', 'P01', 'chamber', 'A');
    thisDir = fileparts(mfilename('fullpath'));
    recDir = fullfile(thisDir, '..', 'ControlGui.Wpf', 'recordings');
    if ~isfolder(recDir)
        recDir = fullfile(thisDir, '..', 'recordings');
    end
    defaultFile = fullfile(recDir, 'JND data_12 ppl.xlsx');

    wantAuto = false;
    pathArg = '';
    i = 1;
    while i <= numel(varargin)
        a = varargin{i};
        if ~(ischar(a) || (isstring(a) && isscalar(a)))
            error('plot_jnd_xlsx: unsupported argument #%d (expected text).', i);
        end
        s = char(a);
        key = lower(strtrim(s));
        if strcmp(key, 'export')
            opts.doExport = true;
        elseif strcmp(key, 'auto')
            wantAuto = true;
        elseif strcmp(key, 'staircase')
            % optional participant, then optional chamber
            if i + 1 <= numel(varargin) && localIsText(varargin{i+1}) && ...
                    ~isempty(regexpi(strtrim(char(varargin{i+1})), '^P\d+$', 'once'))
                opts.participant = upper(strtrim(char(varargin{i+1})));
                i = i + 1;
                if i + 1 <= numel(varargin) && localIsText(varargin{i+1}) && ...
                        ~isempty(regexpi(strtrim(char(varargin{i+1})), '^[A-E]$', 'once'))
                    opts.chamber = upper(strtrim(char(varargin{i+1})));
                    i = i + 1;
                end
            end
        else
            pathArg = s;
        end
        i = i + 1;
    end

    if ~isempty(pathArg)
        opts.xlsxPath = pathArg;
    elseif wantAuto && isfile(defaultFile)
        opts.xlsxPath = defaultFile;
    else
        opts.xlsxPath = localPickFile(recDir);
    end
end

function tf = localIsText(a)
    tf = ischar(a) || (isstring(a) && isscalar(a));
end

function p = localPickFile(startDir)
    p = '';
    spec = '*.xlsx';
    if isfolder(startDir)
        spec = fullfile(startDir, '*.xlsx');
    end
    [f, d] = uigetfile(spec, 'Select JND workbook (.xlsx)');
    if isequal(f, 0)
        return;
    end
    p = fullfile(d, f);
end

%% ---------------------------------------------------------------- parser

function D = localParseJndWorkbook(xlsxPath)
    try
        names = cellstr(sheetnames(xlsxPath));
    catch
        [~, names] = xlsfinfo(xlsxPath);
        names = cellstr(names);
    end
    names = names(:)';

    chambers = {'A', 'B', 'C', 'D', 'E'};
    nCh = numel(chambers);
    pNames = {};
    stairs = {};     % stairs{p, c} = struct, [] if absent
    for si = 1:numel(names)
        raw = readcell(xlsxPath, 'Sheet', names{si});
        if isempty(raw) || size(raw, 1) < 2
            continue;
        end
        row = cell(1, nCh);
        found = false;
        for c = 1:size(raw, 2)
            h = localCellAt(raw, 1, c);
            if isempty(h) || ~(ischar(h) || (isstring(h) && isscalar(h)))
                continue;
            end
            tok = regexp(strtrim(char(h)), '^([A-E])(\d+(?:\.\d+)?)$', 'tokens', 'once');
            if isempty(tok)
                continue;
            end
            ci = find(strcmp(chambers, tok{1}), 1);
            if ~isempty(row{ci})
                continue;   % keep first block per chamber
            end
            row{ci} = localExtractBlock(raw, c, str2double(tok{2}));
            found = true;
        end
        if found
            pNames{end+1} = names{si}; %#ok<AGROW>
            stairs(numel(pNames), 1:nCh) = row; %#ok<AGROW>
        end
    end
    if isempty(pNames)
        error('No A..E blocks (headers like "A50") found in %s', xlsxPath);
    end
    [pNames, ord] = sort(pNames);
    stairs = stairs(ord, :);

    nP = numel(pNames);
    D.chambers = chambers;
    D.participants = pNames;
    D.stairs = stairs;
    D.Pref = nan(nP, nCh);
    D.JND = nan(nP, nCh);
    D.nTrials = nan(nP, nCh);
    D.nRev = nan(nP, nCh);
    D.acc = nan(nP, nCh);
    for p = 1:nP
        for c = 1:nCh
            s = stairs{p, c};
            if isempty(s)
                continue;
            end
            D.Pref(p, c) = s.pref;
            D.JND(p, c) = s.jnd;
            D.nTrials(p, c) = numel(s.dP);
            D.nRev(p, c) = numel(s.revIdx);
            D.acc(p, c) = s.acc;
        end
    end
    D.K = D.JND ./ D.Pref;
    D.xlsxPath = xlsxPath;
end

function s = localExtractBlock(raw, c0, pref)
    % Block columns: c0 = Trial, c0+1 = deltaP, c0+2 = Result, c0+3 = Action, c0+4 = Switch
    nR = size(raw, 1);
    trial = []; dP = []; res = ''; act = {}; sw = [];
    for r = 2:nR
        d = localToNum(localCellAt(raw, r, c0 + 1));
        if ~isfinite(d)
            continue;
        end
        trial(end+1, 1) = localToNum(localCellAt(raw, r, c0)); %#ok<AGROW>
        dP(end+1, 1) = d; %#ok<AGROW>
        rs = upper(localToStr(localCellAt(raw, r, c0 + 2)));
        if isempty(rs)
            rs = ' ';
        end
        res(end+1, 1) = rs(1); %#ok<AGROW>
        act{end+1, 1} = localToStr(localCellAt(raw, r, c0 + 3)); %#ok<AGROW>
        sw(end+1, 1) = localToNum(localCellAt(raw, r, c0 + 4)); %#ok<AGROW>
    end

    % Forward-fill the cumulative Switch counter over blank cells
    swF = sw;
    last = 0;
    for k = 1:numel(swF)
        if isfinite(swF(k))
            last = swF(k);
        else
            swF(k) = last;
        end
    end

    % Reversals: sign changes of diff(deltaP); lastDir updated on nonzero steps only
    revIdx = [];
    if numel(dP) >= 3
        dd = diff(dP);
        lastDir = 0;
        for k = 1:numel(dd)
            if abs(dd(k)) < 1e-9
                continue;
            end
            dirk = sign(dd(k));
            if lastDir ~= 0 && dirk ~= lastDir
                revIdx(end+1) = k; %#ok<AGROW>   % turning point is trial k
            end
            lastDir = dirk;
        end
    end
    revVals = dP(revIdx);
    nUse = min(8, numel(revVals));
    if nUse > 0
        useIdx = revIdx(end-nUse+1:end);
        jnd = mean(dP(useIdx));
    else
        useIdx = [];
        jnd = NaN;
    end

    % Accuracy after step reduction (from trial after first Switch >= 4)
    f = find(swF >= 4, 1, 'first');
    acc = NaN;
    if ~isempty(f) && f < numel(res)
        post = res(f+1:end);
        post = post(post == 'R' | post == 'W');
        if ~isempty(post)
            acc = 100 * mean(post == 'R');
        end
    end

    if all(isfinite(trial)) && ~isempty(trial)
        x = trial;
    else
        x = (1:numel(dP))';
    end
    s = struct('pref', pref, 'trial', x, 'dP', dP, 'result', res, 'action', {act}, ...
        'sw', swF, 'revIdx', revIdx(:)', 'revVals', revVals(:)', 'useIdx', useIdx(:)', ...
        'jnd', jnd, 'acc', acc, 'switchIdx', f);
end

function v = localCellAt(raw, r, c)
    if r < 1 || c < 1 || r > size(raw, 1) || c > size(raw, 2)
        v = [];
        return;
    end
    v = raw{r, c};
    if isa(v, 'missing')
        v = [];
    end
end

function x = localToNum(v)
    if isempty(v)
        x = NaN;
    elseif (isnumeric(v) || islogical(v)) && isscalar(v)
        x = double(v);
    elseif ischar(v) || (isstring(v) && isscalar(v))
        x = str2double(char(v));
    else
        x = NaN;
    end
end

function s = localToStr(v)
    if isempty(v)
        s = '';
    elseif ischar(v)
        s = strtrim(v);
    elseif isstring(v) && isscalar(v)
        if ismissing(v)
            s = '';
        else
            s = char(strtrim(v));
        end
    elseif isnumeric(v) && isscalar(v) && isfinite(v)
        s = num2str(v);
    else
        s = '';
    end
end

%% ---------------------------------------------------------------- stats

function S = localComputeStats(D)
    J = D.JND;
    S.baseIdx = 1:3;
    S.sideIdx = 4:5;
    S.baseP = mean(J(:, S.baseIdx), 2);     % per-participant Base mean
    S.sideP = mean(J(:, S.sideIdx), 2);     % per-participant Side-Wall mean

    ok = all(isfinite(J), 2);
    [S.chi2, S.dfF, S.pF] = localFriedman(J(ok, :));
    [S.pBS, S.WBS, S.nBS] = localSignrank(S.baseP(ok), S.sideP(ok));

    pairs = nchoosek(1:5, 2);
    S.pairs = pairs;
    S.pRaw = nan(size(pairs, 1), 1);
    for i = 1:size(pairs, 1)
        S.pRaw(i) = localSignrank(J(ok, pairs(i, 1)), J(ok, pairs(i, 2)));
    end
    S.pHolm = localHolmAdjust(S.pRaw);
end

function [chi2, df, p] = localFriedman(M)
    % Friedman test with tie correction. M is n blocks (rows) x k treatments (cols).
    [n, k] = size(M);
    df = k - 1;
    R = zeros(n, k);
    tieSum = 0;
    for i = 1:n
        [R(i, :), t] = localRankAvg(M(i, :));
        tieSum = tieSum + sum(t.^3 - t);
    end
    Rj = sum(R, 1);
    chi2 = 12 / (n * k * (k + 1)) * sum(Rj.^2) - 3 * n * (k + 1);
    corr = 1 - tieSum / (n * k * (k^2 - 1));
    if corr <= 0
        chi2 = NaN;
        p = NaN;
        return;
    end
    chi2 = chi2 / corr;
    p = gammainc(chi2 / 2, df / 2, 'upper');
end

function [p, Wplus, n] = localSignrank(x, y)
    % Two-sided Wilcoxon signed-rank test (paired). Zero differences dropped.
    d = x(:) - y(:);
    d = d(isfinite(d) & abs(d) > 1e-12);
    n = numel(d);
    if n == 0
        p = 1; Wplus = 0;
        return;
    end
    [r, t] = localRankAvg(abs(d));
    r = r(:);
    Wplus = sum(r(d > 0));
    if n <= 16
        idx = (0:2^n - 1)';
        bits = double(bitand(idx, 2.^(0:n-1)) > 0);   % each row = one sign assignment
        sums = bits * r;
        pLo = mean(sums <= Wplus + 1e-9);
        pHi = mean(sums >= Wplus - 1e-9);
        p = min(1, 2 * min(pLo, pHi));
    else
        mu = n * (n + 1) / 4;
        sig2 = n * (n + 1) * (2 * n + 1) / 24 - sum(t.^3 - t) / 48;
        z = (abs(Wplus - mu) - 0.5) / sqrt(sig2);
        z = max(z, 0);
        p = min(1, erfc(z / sqrt(2)));
    end
end

function [r, tieSizes] = localRankAvg(x)
    % Average ranks (ties share the mean rank). tieSizes = sizes of tie groups (>1).
    x = x(:)';
    [s, ord] = sort(x);
    n = numel(x);
    rs = zeros(1, n);
    tieSizes = [];
    i = 1;
    while i <= n
        j = i;
        while j < n && s(j + 1) == s(i)
            j = j + 1;
        end
        rs(i:j) = (i + j) / 2;
        if j > i
            tieSizes(end+1) = j - i + 1; %#ok<AGROW>
        end
        i = j + 1;
    end
    r = zeros(1, n);
    r(ord) = rs;
    tieSizes = tieSizes(:);
end

function pAdj = localHolmAdjust(pVals)
    % Step-down Holm-Bonferroni adjusted p-values.
    p = pVals(:);
    m = numel(p);
    [ps, ord] = sort(p);
    adj = zeros(m, 1);
    runMax = 0;
    for i = 1:m
        runMax = max(runMax, (m - i + 1) * ps(i));
        adj(i) = min(1, runMax);
    end
    pAdj = zeros(m, 1);
    pAdj(ord) = adj;
end

function q = localQuantile(x, pr)
    % Same definition as MATLAB prctile: x_(i) sits at (i-0.5)/n, linear in between.
    x = sort(x(isfinite(x(:))));
    n = numel(x);
    if n == 0
        q = NaN; return;
    end
    pos = pr * n + 0.5;
    if pos <= 1
        q = x(1);
    elseif pos >= n
        q = x(n);
    else
        lo = floor(pos);
        q = x(lo) + (pos - lo) * (x(lo + 1) - x(lo));
    end
end

function s = localFmtP(p)
    if ~isfinite(p)
        s = 'n/a';
    elseif p < 0.001
        s = '< 0.001';
    else
        s = sprintf('= %.3f', p);
    end
end

%% ---------------------------------------------------------------- console output

function localPrintTableV(D, S)
    fprintf('\n=== Table V: JND per chamber (n = %d participants) ===\n', numel(D.participants));
    fprintf('%-10s %5s  %-14s %-14s %-18s %-13s %-13s\n', ...
        'Chamber', 'Pref', 'JND [kPa]', 'k = JND/Pref', 'Median [IQR]', 'Trials', 'Reversals');
    for c = 1:5
        localTableRow(D.chambers{c}, D.Pref(:, c), D.JND(:, c), D.K(:, c), D.nTrials(:, c), D.nRev(:, c));
    end
    bi = S.baseIdx; si = S.sideIdx;
    localTableRow('Base', D.Pref(:, bi), D.JND(:, bi), D.K(:, bi), D.nTrials(:, bi), D.nRev(:, bi));
    localTableRow('Side-wall', D.Pref(:, si), D.JND(:, si), D.K(:, si), D.nTrials(:, si), D.nRev(:, si));
    localTableRow('Overall', D.Pref, D.JND, D.K, D.nTrials, D.nRev);
end

function localTableRow(name, pref, jnd, k, nTr, nRev)
    jnd = jnd(isfinite(jnd)); k = k(isfinite(k));
    nTr = nTr(isfinite(nTr)); nRev = nRev(isfinite(nRev));
    pr = pref(isfinite(pref));
    fprintf('%-10s %5.0f  %5.1f +/- %-5.1f  %4.2f +/- %-5.2f  %5.1f [%4.1f, %4.1f]  %5.1f +/- %-4.1f %5.1f +/- %-4.1f\n', ...
        name, mean(pr), mean(jnd), std(jnd), mean(k), std(k), ...
        localQuantile(jnd, 0.5), localQuantile(jnd, 0.25), localQuantile(jnd, 0.75), ...
        mean(nTr), std(nTr), mean(nRev), std(nRev));
end

function localPrintProtocol(D)
    fprintf('\n=== Staircase protocol statistics (all %d staircases) ===\n', nnz(isfinite(D.nTrials)));
    fprintf('Trials per staircase     : %d - %d (mean %.1f)\n', min(D.nTrials(:)), max(D.nTrials(:)), mean(D.nTrials(isfinite(D.nTrials))));
    fprintf('Reversals per staircase  : %d - %d (mean %.1f)\n', min(D.nRev(:)), max(D.nRev(:)), mean(D.nRev(isfinite(D.nRev))));
    a = D.acc(isfinite(D.acc));
    fprintf('Accuracy after step reduction (2.5 kPa phase): %.1f %% (range %.1f - %.1f %%)\n', mean(a), min(a), max(a));
end

function localPrintStats(S)
    fprintf('\n=== Statistics ===\n');
    fprintf('Friedman chi2(%d) = %.1f, p %s\n', S.dfF, S.chi2, localFmtP(S.pF));
    fprintf('Base (A,B,C) vs Side-Wall (D,E): Wilcoxon signed-rank n = %d, W+ = %.1f, p %s\n', S.nBS, S.WBS, localFmtP(S.pBS));
    fprintf('Pairwise Wilcoxon signed-rank (Holm-Bonferroni corrected, m = %d):\n', size(S.pairs, 1));
    labs = 'ABCDE';
    for i = 1:size(S.pairs, 1)
        fprintf('  %s vs %s : raw p %-8s  Holm p %s\n', labs(S.pairs(i, 1)), labs(S.pairs(i, 2)), ...
            localFmtP(S.pRaw(i)), localFmtP(S.pHolm(i)));
    end
end

function localPrintPerParticipant(D, S)
    fprintf('\n=== Per-participant JND [kPa] ===\n');
    fprintf('%-6s %7s %7s %7s %7s %7s | %7s %9s\n', 'ID', 'A', 'B', 'C', 'D', 'E', 'Base', 'Side-wall');
    for p = 1:numel(D.participants)
        fprintf('%-6s %7.2f %7.2f %7.2f %7.2f %7.2f | %7.2f %9.2f\n', D.participants{p}, ...
            D.JND(p, 1), D.JND(p, 2), D.JND(p, 3), D.JND(p, 4), D.JND(p, 5), S.baseP(p), S.sideP(p));
    end
    fprintf('\n');
end

%% ---------------------------------------------------------------- plotting helpers

function C = localColors()
    C.base = [0.00 0.447 0.698];     % blue
    C.side = [0.835 0.369 0.000];    % vermillion/orange
    C.baseBand = [0.88 0.93 0.98];
    C.sideBand = [1.00 0.93 0.85];
    C.teal = [0.00 0.60 0.55];
    C.red = [0.80 0.10 0.10];
    C.gold = [0.95 0.65 0.00];
    C.gray = [0.45 0.45 0.45];
end

function localStyleAxes(ax)
    set(ax, 'FontName', 'Times New Roman', 'FontSize', 8, 'LineWidth', 0.6, ...
        'TickDir', 'in', 'Box', 'on', 'Layer', 'top');
end

function fig = localNewFig(name, wIn, hIn)
    fig = figure('Name', name, 'NumberTitle', 'off', 'Color', 'w', 'Units', 'inches');
    pos = get(fig, 'Position');
    set(fig, 'Position', [pos(1), pos(2), wIn, hIn], 'PaperUnits', 'inches', ...
        'PaperSize', [wIn hIn], 'PaperPosition', [0 0 wIn hIn]);
end

function localBox(ax, x, v, col)
    v = v(isfinite(v));
    q1 = localQuantile(v, 0.25); q2 = localQuantile(v, 0.5); q3 = localQuantile(v, 0.75);
    iqr = q3 - q1;
    wLo = min(v(v >= q1 - 1.5 * iqr));
    wHi = max(v(v <= q3 + 1.5 * iqr));
    hw = 0.22;
    patch(ax, [x-hw x+hw x+hw x-hw], [q1 q1 q3 q3], col, 'FaceAlpha', 0.25, ...
        'EdgeColor', col, 'LineWidth', 0.8);
    line(ax, [x-hw x+hw], [q2 q2], 'Color', col, 'LineWidth', 1.4);
    line(ax, [x x], [wHi q3], 'Color', col, 'LineWidth', 0.8);
    line(ax, [x x], [q1 wLo], 'Color', col, 'LineWidth', 0.8);
    line(ax, [x-hw/2 x+hw/2], [wHi wHi], 'Color', col, 'LineWidth', 0.8);
    line(ax, [x-hw/2 x+hw/2], [wLo wLo], 'Color', col, 'LineWidth', 0.8);
end

function j = localJitter(n)
    % Deterministic spread in [-0.15, 0.15]
    idx = mod((1:n) * 7, n + 1);
    if numel(unique(idx)) < n
        idx = 1:n;
    end
    j = ((idx - 0.5) / (n + 1) - 0.5 + 0.5 / (n + 1)) * 0.30;
    j = j(:);
end

function localExportFig(fig, basePath)
    try
        exportgraphics(fig, [basePath '.png'], 'Resolution', 300);
        exportgraphics(fig, [basePath '.pdf'], 'ContentType', 'vector');
    catch
        print(fig, [basePath '.png'], '-dpng', '-r300');
        print(fig, [basePath '.pdf'], '-dpdf', '-painters');
    end
end

%% ---------------------------------------------------------------- Fig 1

function fig = localPlotFig1(D, S)
    C = localColors();
    fig = localNewFig('Fig 1 - JND per chamber', 7.16, 3.2);
    ax = axes(fig, 'Position', [0.08 0.14 0.82 0.76]);
    hold(ax, 'on');
    localStyleAxes(ax);

    J = D.JND;
    pref = mean(D.Pref(isfinite(D.Pref)));
    lo = floor(min(J(:)) - 2);
    hi = ceil(max(J(:)) + 6);
    xlim(ax, [0.5 5.5]);
    ylim(ax, [lo hi]);

    % Base vs Side-Wall bands + divider
    patch(ax, [0.5 3.5 3.5 0.5], [lo lo hi hi], C.baseBand, 'EdgeColor', 'none');
    patch(ax, [3.5 5.5 5.5 3.5], [lo lo hi hi], C.sideBand, 'EdgeColor', 'none');
    line(ax, [3.5 3.5], [lo hi], 'Color', C.gray, 'LineStyle', '--', 'LineWidth', 0.8);
    text(ax, 2, lo + 0.04 * (hi - lo), 'Base', 'HorizontalAlignment', 'center', ...
        'FontName', 'Times New Roman', 'FontSize', 8, 'FontWeight', 'bold', 'Color', C.base);
    text(ax, 4.5, lo + 0.04 * (hi - lo), 'Side-Wall', 'HorizontalAlignment', 'center', ...
        'FontName', 'Times New Roman', 'FontSize', 8, 'FontWeight', 'bold', 'Color', C.side);

    hPts = []; hMean = [];
    for c = 1:5
        if c <= 3, col = C.base; else, col = C.side; end
        v = J(:, c);
        v = v(isfinite(v));
        localBox(ax, c, v, col);
        jit = localJitter(numel(v));
        hPts = plot(ax, c + jit, v, 'o', 'MarkerSize', 3.5, 'MarkerFaceColor', col, ...
            'MarkerEdgeColor', 'w', 'LineWidth', 0.3);
        hMean = plot(ax, c, mean(v), 'd', 'MarkerSize', 7, 'MarkerFaceColor', 'w', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1.0);
    end

    % Significance bracket Base (x=2) vs Side-Wall (x=4.5)
    yb = max(J(:)) + 2.2;
    line(ax, [2 2 4.5 4.5], [yb - 0.6 yb yb yb - 0.6], 'Color', 'k', 'LineWidth', 0.8);
    text(ax, 3.25, yb + 0.5, sprintf('Base vs Side-Wall: Wilcoxon p %s', localFmtP(S.pBS)), ...
        'HorizontalAlignment', 'center', 'FontName', 'Times New Roman', 'FontSize', 8);
    text(ax, 3.0, hi - 0.8, sprintf('Friedman \\chi^2(%d) = %.1f, p %s', S.dfF, S.chi2, localFmtP(S.pF)), ...
        'HorizontalAlignment', 'center', 'FontName', 'Times New Roman', 'FontSize', 8);

    set(ax, 'XTick', 1:5, 'XTickLabel', {'A', 'B', 'C', 'D', 'E'});
    xlabel(ax, 'Chamber', 'FontName', 'Times New Roman', 'FontSize', 9);
    ylabel(ax, 'JND [kPa]', 'FontName', 'Times New Roman', 'FontSize', 9);
    legend(ax, [hPts hMean], {'Participant (n = 12)', 'Mean'}, 'Location', 'southeast', ...
        'FontName', 'Times New Roman', 'FontSize', 7, 'Box', 'off');

    % Transparent right overlay axis: Weber fraction k = JND / Pref (linked to the left limits)
    ax2 = axes(fig, 'Position', get(ax, 'Position'), 'Color', 'none', ...
        'YAxisLocation', 'right', 'XTick', [], 'Box', 'off', 'HitTest', 'off');
    localStyleAxes(ax2);
    set(ax2, 'Box', 'off', 'XTick', [], 'XLim', [0.5 5.5], 'YLim', [lo hi] / pref, ...
        'YColor', [0.25 0.25 0.25]);
    ylabel(ax2, 'Weber fraction k = JND / P_{ref}', 'FontName', 'Times New Roman', 'FontSize', 9);
    lnk = linkprop([ax ax2], {'Position', 'XLim'});
    setappdata(ax, 'jndLink', lnk);
    addlistener(ax, 'YLim', 'PostSet', @(~, ~) set(ax2, 'YLim', get(ax, 'YLim') / pref));
end

%% ---------------------------------------------------------------- Fig 2

function fig = localPlotFig2(D, pName, chLetter)
    C = localColors();
    p = find(strcmpi(D.participants, pName), 1);
    c = find(strcmpi(D.chambers, chLetter), 1);
    if isempty(p) || isempty(c) || isempty(D.stairs{p, c})
        warning('plot_jnd_xlsx: staircase %s/%s not found; using first available.', pName, chLetter);
        p = 1; c = find(~cellfun(@isempty, D.stairs(1, :)), 1);
    end
    s = D.stairs{p, c};

    fig = localNewFig('Fig 2 - Staircase', 3.5, 2.6);
    ax = axes(fig, 'Position', [0.15 0.18 0.80 0.74]);
    hold(ax, 'on');
    localStyleAxes(ax);

    x = s.trial; y = s.dP;
    lo = max(0, floor(min(y) - 3));
    hi = ceil(max(y) + 3);
    xlim(ax, [min(x) - 1, max(x) + 1]);
    ylim(ax, [lo hi]);

    plot(ax, x, y, '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    isR = s.result == 'R';
    isW = s.result == 'W';
    hR = plot(ax, x(isR), y(isR), 'o', 'MarkerSize', 4, 'MarkerFaceColor', C.teal, ...
        'MarkerEdgeColor', C.base, 'LineWidth', 0.6, 'DisplayName', 'R (correct)');
    hW = plot(ax, x(isW), y(isW), 'x', 'MarkerSize', 5, 'Color', C.red, 'LineWidth', 1.1, ...
        'DisplayName', 'W (incorrect)');

    hSw = [];
    if ~isempty(s.switchIdx)
        xs = x(s.switchIdx);
        hSw = line(ax, [xs xs], [lo hi], 'Color', C.gray, 'LineStyle', '--', 'LineWidth', 0.8, ...
            'DisplayName', 'Step 5 \rightarrow 2.5 kPa (Switch = 4)');
    end

    hRev = []; hJ = [];
    if ~isempty(s.useIdx)
        hRev = plot(ax, x(s.useIdx), y(s.useIdx), 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'none', ...
            'MarkerEdgeColor', C.gold, 'LineWidth', 1.4, 'DisplayName', 'Last 8 reversals');
        hJ = line(ax, [x(s.useIdx(1)) x(s.useIdx(end))], [s.jnd s.jnd], 'Color', C.side, ...
            'LineStyle', '--', 'LineWidth', 1.2, 'DisplayName', sprintf('JND = %.1f kPa', s.jnd));
    end

    xlabel(ax, 'Trial', 'FontName', 'Times New Roman', 'FontSize', 9);
    ylabel(ax, '\DeltaP [kPa]', 'FontName', 'Times New Roman', 'FontSize', 9);
    title(ax, sprintf('%s, chamber %s', D.participants{p}, D.chambers{c}), ...
        'FontName', 'Times New Roman', 'FontSize', 9, 'FontWeight', 'normal');
    h = [hR hW hSw hRev hJ];
    legend(ax, h, 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 6.5, 'Box', 'off');
end

%% ---------------------------------------------------------------- Fig 3

function fig = localPlotFig3(D, S)
    C = localColors();
    fig = localNewFig('Fig 3 - Base vs Side-Wall', 7.16, 3.0);
    nP = numel(D.participants);

    % (a) paired slope chart
    axA = axes(fig, 'Position', [0.07 0.17 0.28 0.73]);
    hold(axA, 'on');
    localStyleAxes(axA);
    for i = 1:nP
        plot(axA, [1 2], [S.baseP(i) S.sideP(i)], '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 0.6);
    end
    plot(axA, ones(nP, 1), S.baseP, 'o', 'MarkerSize', 4, 'MarkerFaceColor', C.base, 'MarkerEdgeColor', 'w');
    plot(axA, 2 * ones(nP, 1), S.sideP, 'o', 'MarkerSize', 4, 'MarkerFaceColor', C.side, 'MarkerEdgeColor', 'w');
    mB = mean(S.baseP); sB = std(S.baseP);
    mS = mean(S.sideP); sS = std(S.sideP);
    errorbar(axA, [1.18 1.82], [mB mS], [sB sS], 'k', 'LineStyle', 'none', 'LineWidth', 1.0, 'CapSize', 4);
    plot(axA, [1.18 1.82], [mB mS], 'ks', 'MarkerSize', 5, 'MarkerFaceColor', 'k');
    allv = [S.baseP; S.sideP];
    lo = floor(min(allv) - 1.5); hi = ceil(max(allv) + 3);
    xlim(axA, [0.5 2.5]); ylim(axA, [lo hi]);
    text(axA, 1.5, hi - 0.06 * (hi - lo), sprintf('Wilcoxon p %s', localFmtP(S.pBS)), ...
        'HorizontalAlignment', 'center', 'FontName', 'Times New Roman', 'FontSize', 8);
    text(axA, 1.5, lo + 0.07 * (hi - lo), sprintf('%.1f \\pm %.1f  \\rightarrow  %.1f \\pm %.1f kPa', mB, sB, mS, sS), ...
        'HorizontalAlignment', 'center', 'FontName', 'Times New Roman', 'FontSize', 7);
    set(axA, 'XTick', [1 2], 'XTickLabel', {'Base (A,B,C)', 'Side-Wall (D,E)'});
    ylabel(axA, 'JND [kPa]', 'FontName', 'Times New Roman', 'FontSize', 9);
    text(axA, 0.02, 1.04, '(a)', 'Units', 'normalized', 'FontName', 'Times New Roman', ...
        'FontSize', 9, 'FontWeight', 'bold');

    % (b) per-participant grouped profile
    axB = axes(fig, 'Position', [0.43 0.17 0.55 0.73]);
    hold(axB, 'on');
    localStyleAxes(axB);
    b = bar(axB, 1:nP, [S.baseP S.sideP], 0.8, 'EdgeColor', 'none');
    b(1).FaceColor = C.base;
    b(2).FaceColor = C.side;
    xlim(axB, [0.4 nP + 0.6]);
    ylim(axB, [0 ceil(max(allv) * 1.25)]);
    set(axB, 'XTick', 1:nP, 'XTickLabel', D.participants);
    xlabel(axB, 'Participant', 'FontName', 'Times New Roman', 'FontSize', 9);
    ylabel(axB, 'JND [kPa]', 'FontName', 'Times New Roman', 'FontSize', 9);
    legend(axB, {'Base (A,B,C)', 'Side-Wall (D,E)'}, 'Location', 'northoutside', 'Orientation', 'horizontal', ...
        'FontName', 'Times New Roman', 'FontSize', 7, 'Box', 'off');
    text(axB, 0.01, 1.04, '(b)', 'Units', 'normalized', 'FontName', 'Times New Roman', ...
        'FontSize', 9, 'FontWeight', 'bold');
end
