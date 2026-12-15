%% plot_static_calibration_sqlite.m
% Verify & plot Experiment 0 (Static Calibration) logged by ControlGui_CS.
% Produces "Hình P theo u" (pressure/ADC vs command u) for up to 5 valves with
% Up vs Down branches (mean ± SD error bars + linear fit) and prints "Bảng II":
%   u_on (valve opening threshold), slope, R^2, hysteresis  for each valve.
%
% Usage:
%   plot_static_calibration_sqlite()                                    % opens multi-file picker (select 1 or more .db files) and plots
%   plot_static_calibration_sqlite('pick')                              % multi-file picker
%   plot_static_calibration_sqlite('path/to/folder')                   % all static_cal_valve*.db / *.db in folder
%   plot_static_calibration_sqlite('static_cal_valveA_20260101_...db') % single file
%   plot_static_calibration_sqlite({fileA, fileB, ...})                % cell array of files
%   plot_static_calibration_sqlite(fileA, fileB, ...)                  % varargin list
%
% Optional pressure calibration (applies to every plotted channel):
%   [mvOffset, mvToKpa] = optional scalars appended as name-value or trailing args:
%   plot_static_calibration_sqlite(files, 'mv_offset', 120, 'mv_to_kpa', 0.5)
%   When uncalibrated, plots stay in mV.

function plot_static_calibration_sqlite(varargin)
    [dbPaths, mvOffset, mvToKpa] = localParseArgs(varargin{:});
    if isempty(dbPaths)
        disp('Cancelled / no database files selected.');
        return;
    end

    nFiles = numel(dbPaths);
    results = cell(nFiles, 1);
    for i = 1:nFiles
        if ~isfile(dbPaths{i})
            error('SQLite file not found: %s', dbPaths{i});
        end
        results{i} = localProcessDb(dbPaths{i}, mvOffset, mvToKpa);
    end

    localPrintTable(results);
    localPlotHinhPtheoU(results, mvOffset, mvToKpa);
end

function [dbPaths, mvOffset, mvToKpa] = localParseArgs(varargin)
    mvOffset = 0.0;
    mvToKpa = 0.0;   % 0 => uncalibrated, keep mV
    posArgs = {};

    i = 1;
    while i <= numel(varargin)
        a = varargin{i};
        if (ischar(a) || (isstring(a) && isscalar(a))) && i < numel(varargin) && isnumeric(varargin{i+1})
            s = lower(strtrim(char(a)));
            if strcmp(s, 'mv_offset') || strcmp(s, 'offset')
                mvOffset = double(varargin{i+1});
                i = i + 2;
                continue;
            elseif strcmp(s, 'mv_to_kpa') || strcmp(s, 'mv_to_pressure')
                mvToKpa = double(varargin{i+1});
                i = i + 2;
                continue;
            end
        end
        posArgs{end+1} = a; %#ok<AGROW>
        i = i + 1;
    end

    dbPaths = localResolveDbPaths(posArgs{:});
end

function dbPaths = localResolveDbPaths(varargin)
    dbPaths = {};
    thisDir = fileparts(mfilename('fullpath'));
    recDir = fullfile(thisDir, '..', 'ControlGui.Wpf', 'recordings');
    if ~isfolder(recDir)
        recDir = fullfile(thisDir, '..', 'recordings');
    end

    if nargin == 0
        dbPaths = localPickFiles(recDir);
        return;
    end

    if nargin == 1
        arg = varargin{1};
        if (ischar(arg) || (isstring(arg) && isscalar(arg)))
            s = char(arg);
            if strcmpi(strtrim(s), 'pick')
                dbPaths = localPickFiles(recDir);
                return;
            elseif isfolder(s)
                d = dir(fullfile(s, 'static_cal_valve*.db'));
                if isempty(d)
                    d = dir(fullfile(s, '*.db'));
                end
                [~, ord] = sort({d.name});
                d = d(ord);
                dbPaths = arrayfun(@(x) fullfile(x.folder, x.name), d, 'UniformOutput', false);
                return;
            elseif contains(s, '*')
                d = dir(s);
                [~, ord] = sort({d.name});
                d = d(ord);
                dbPaths = arrayfun(@(x) fullfile(x.folder, x.name), d, 'UniformOutput', false);
                return;
            else
                dbPaths = {s};
                return;
            end
        elseif iscell(arg)
            dbPaths = cellfun(@char, arg(:)', 'UniformOutput', false);
            return;
        elseif isstring(arg)
            dbPaths = cellstr(arg(:)');
            return;
        end
    end

    for i = 1:nargin
        arg = varargin{i};
        if iscell(arg)
            dbPaths = [dbPaths, cellfun(@char, arg(:)', 'UniformOutput', false)]; %#ok<AGROW>
        elseif isstring(arg)
            dbPaths = [dbPaths, cellstr(arg(:)')]; %#ok<AGROW>
        else
            dbPaths{end+1} = char(arg); %#ok<AGROW>
        end
    end
end

function dbPaths = localPickFiles(startDir)
    dbPaths = {};
    filterSpec = '*.db';
    if isfolder(startDir)
        filterSpec = fullfile(startDir, '*.db');
    end
    [f, p] = uigetfile(filterSpec, 'Select Static Calibration SQLite DB(s) (Ctrl/Shift for multi-select)', 'MultiSelect', 'on');
    if isequal(f, 0)
        return;
    end
    if iscell(f)
        dbPaths = cellfun(@(fn) fullfile(p, fn), f, 'UniformOutput', false);
    else
        dbPaths = {fullfile(p, f)};
    end
end

function res = localProcessDb(dbPath, mvOffset, mvToKpa)
    conn = sqlite(dbPath, 'readonly');
    cleanup = onCleanup(@() close(conn)); %#ok<NASGU>

    metaTbl = fetch(conn, 'SELECT key, value FROM experiment_meta');
    summaryTbl = fetch(conn, [ ...
        'SELECT step_idx, repeat_idx, direction, dir_sign, u_pct, u_byte, ', ...
        'n_samples, mean_mv, std_mv ', ...
        'FROM calibration_summary ORDER BY step_idx ASC']);

    if isempty(summaryTbl)
        error('No calibration_summary rows in %s.', dbPath);
    end

    if istable(summaryTbl)
        step = double(summaryTbl.step_idx);
        rep = double(summaryTbl.repeat_idx);
        dirS = string(summaryTbl.direction);
        uPct = double(summaryTbl.u_pct);
        meanMv = double(summaryTbl.mean_mv);
        stdMv = double(summaryTbl.std_mv);
        nS = double(summaryTbl.n_samples);
    else
        step = cell2mat(summaryTbl(:, 1));
        rep = cell2mat(summaryTbl(:, 2));
        dirS = string(summaryTbl(:, 3));
        uPct = cell2mat(summaryTbl(:, 5));
        nS = cell2mat(summaryTbl(:, 7));
        meanMv = cell2mat(summaryTbl(:, 8));
        stdMv = cell2mat(summaryTbl(:, 9));
    end

    if istable(metaTbl)
        keys = string(metaTbl.key);
        vals = string(metaTbl.value);
    else
        keys = string(metaTbl(:, 1));
        vals = string(metaTbl(:, 2));
    end
    getMeta = @(k, defVal) localGetMeta(keys, vals, k, defVal);

    chIdx = str2double(getMeta("channel_index", "0"));
    if isnan(chIdx) || chIdx < 0 || chIdx > 4, chIdx = 0; end
    valveLetter = getMeta("valve_letter", "?");
    [~, baseName, ~] = fileparts(dbPath);

    % Convert to pressure units if calibrated, else keep mV
    if mvToKpa ~= 0
        meanP = (meanMv - mvOffset) * mvToKpa;
        stdP = stdMv * abs(mvToKpa);
        unit = 'kPa';
    else
        meanP = meanMv;
        stdP = stdMv;
        unit = 'mV';
    end

    upMask = dirS == "up";
    downMask = dirS == "down";

    [uUp, pUp, sUp] = localGroupBranch(uPct(upMask), meanP(upMask), stdP(upMask));
    [uDn, pDn, sDn] = localGroupBranch(uPct(downMask), meanP(downMask), stdP(downMask));

    [upFit, upStats, upFitRange] = localFitBranch(uUp, pUp, sUp);
    [downFit, downStats, dnFitRange] = localFitBranch(uDn, pDn, sDn);

    % Hysteresis: max gap between measured up and down levels at shared u values
    hysteresis = NaN;
    if ~isempty(uUp) && ~isempty(uDn)
        uShared = intersect(round(uUp, 4), round(uDn, 4));
        if ~isempty(uShared)
            gaps = zeros(size(uShared));
            for k = 1:numel(uShared)
                iU = find(abs(uUp - uShared(k)) < 1e-3, 1);
                iD = find(abs(uDn - uShared(k)) < 1e-3, 1);
                gaps(k) = abs(pDn(iD) - pUp(iU));
            end
            hysteresis = max(gaps);
        else
            uCommon = linspace(max(min(uUp), min(uDn)), min(max(uUp), max(uDn)), 200);
            if numel(uCommon) > 1
                hysteresis = max(abs(interp1(uDn, pDn, uCommon, 'linear') - interp1(uUp, pUp, uCommon, 'linear')));
            end
        end
    end

    res = struct();
    res.dbPath = dbPath;
    res.chIdx = chIdx;
    res.valveLetter = valveLetter;
    res.label = sprintf('Valve %s (%s)', valveLetter, regexprep(baseName, '_', ' '));
    res.unit = unit;
    res.uPct = uPct;
    res.meanP = meanP;
    res.stdP = stdP;
    res.uUp = uUp; res.pUp = pUp; res.sUp = sUp;
    res.uDn = uDn; res.pDn = pDn; res.sDn = sDn;
    res.upMask = upMask;
    res.downMask = downMask;
    res.upFit = upFit;
    res.downFit = downFit;
    res.upFitRange = upFitRange;
    res.dnFitRange = dnFitRange;
    res.upStats = upStats;
    res.downStats = downStats;
    res.hysteresis = hysteresis;
    res.nSamples = sum(nS);
end

function [uG, pG, sG] = localGroupBranch(u, p, sd)
%Groups repeated measurements at identical u_pct steps into sorted mean +/- SD.
    if isempty(u)
        uG = []; pG = []; sG = [];
        return;
    end
    uRound = round(u(:), 4);
    uG = sort(unique(uRound));
    pG = zeros(size(uG));
    sG = zeros(size(uG));
    for k = 1:numel(uG)
        m = (uRound == uG(k));
        pk = p(m);
        sk = sd(m);
        pG(k) = mean(pk);
        if numel(pk) > 1
            sG(k) = sqrt(mean(sk.^2) + var(pk));
        else
            sG(k) = sk(1);
        end
    end
end

function [fitCoeffs, stats, fitRange] = localFitBranch(u, y, sd)
    stats = struct('slope', NaN, 'intercept', NaN, 'r2', NaN, 'uOn', NaN);
    fitRange = [0, 100];
    if numel(u) < 2
        fitCoeffs = [0, 0];
        return;
    end
    u = u(:); y = y(:); sd = sd(:);
    fitRange = [min(u), max(u)];

    % Baseline at lowest command step; find opening threshold u_on
    yBaseline = y(1);
    sdBase = max(sd(1), 1e-6);
    ySpan = max(y) - min(y);
    thr = yBaseline + max(3 * sdBase, 0.03 * ySpan);

    uOn = NaN;
    idxAbove = find(y > thr, 1, 'first');
    if ~isempty(idxAbove) && ySpan > 1e-6
        if idxAbove == 1
            uOn = u(1);
        else
            dy = y(idxAbove) - y(idxAbove - 1);
            if abs(dy) > 1e-12
                frac = (thr - y(idxAbove - 1)) / dy;
                uOn = u(idxAbove - 1) + frac * (u(idxAbove) - u(idxAbove - 1));
            else
                uOn = u(idxAbove);
            end
        end
    end

    % Fit linear slope/R^2 over the active region (u >= u_on) to avoid deadband distortion
    activeMask = (y > thr) | (u >= uOn);
    if isnan(uOn) || nnz(activeMask) < 2
        activeMask = true(size(u));
    else
        % Include the onset boundary step immediately before threshold crossing
        firstAct = find(activeMask, 1, 'first');
        if firstAct > 1
            activeMask(firstAct - 1) = true;
        end
    end

    uAct = u(activeMask);
    yAct = y(activeMask);
    fitRange = [min(uAct), max(uAct)];

    p = polyfit(uAct, yAct, 1);
    fitCoeffs = p;
    yFit = polyval(p, uAct);
    ssRes = sum((yAct - yFit).^2);
    ssTot = sum((yAct - mean(yAct)).^2);
    r2 = 1 - ssRes / max(eps, ssTot);

    stats.slope = p(1);
    stats.intercept = p(2);
    stats.r2 = r2;
    stats.uOn = uOn;
end

function localPrintTable(results)
    n = numel(results);
    unit = results{1}.unit;
    hystHdr = sprintf('hyst (%s)', unit);
    fprintf('\n=== Bảng II: Static Calibration Summary (%d valve(s), units: %s) ===\n', n, unit);
    fprintf('%-10s | %-5s | %9s | %10s | %7s | %12s\n', ...
        'Valve', 'Ch', 'u_on (%)', 'slope', 'R^2', hystHdr);
    fprintf('%s\n', repmat('-', 1, 70));
    for i = 1:n
        r = results{i};
        st = r.upStats;
        if isnan(st.uOn) && ~isnan(r.downStats.uOn)
            st = r.downStats;
        end
        fprintf('%-10s | %5d | %9.1f | %10.4f | %7.4f | %12.2f\n', ...
            r.valveLetter, r.chIdx, st.uOn, st.slope, st.r2, r.hysteresis);
    end
    fprintf('\n');
    fprintf('Per-branch linear fits (active region):\n');
    for i = 1:n
        r = results{i};
        fprintf('  Valve %s  Up:   slope=%8.4f  int=%8.2f  R^2=%.4f  u_on=%.1f%%\n', ...
            r.valveLetter, r.upStats.slope, r.upStats.intercept, r.upStats.r2, r.upStats.uOn);
        fprintf('  Valve %s  Down: slope=%8.4f  int=%8.2f  R^2=%.4f  u_on=%.1f%%\n', ...
            r.valveLetter, r.downStats.slope, r.downStats.intercept, r.downStats.r2, r.downStats.uOn);
    end
    fprintf('\n');
end

function localPlotHinhPtheoU(results, mvOffset, mvToKpa) %#ok<INUSD>
    n = numel(results);
    colors = lines(max(n, 5));
    unit = results{1}.unit;

    figure('Name', sprintf('Experiment 0 - Hình P theo u (%d valves)', n), ...
        'Color', 'w', 'Position', [80, 80, 1280, 560]);

    valveLetters = cellfun(@(r) string(r.valveLetter), results);
    hasDupValve = numel(unique(valveLetters)) < numel(valveLetters);

    % Chart 1: Up branch (nhánh lên)
    axUp = subplot(1, 2, 1);
    hold on;
    legendUp = {};
    for i = 1:n
        r = results{i};
        c = colors(i, :);
        dispName = sprintf('Valve %s', r.valveLetter);
        if hasDupValve
            dispName = r.label;
        end
        if ~isempty(r.uUp)
            errorbar(r.uUp, r.pUp, r.sUp, '-o', 'Color', c, 'LineWidth', 1.4, ...
                'MarkerSize', 4, 'CapSize', 4, 'DisplayName', dispName);
            uFitRange = linspace(r.upFitRange(1), r.upFitRange(2), 100);
            plot(uFitRange, polyval(r.upFit, uFitRange), '--', 'Color', c, 'LineWidth', 1.0, ...
                'HandleVisibility', 'off');
            legendUp{end+1} = sprintf('%s (R^2=%.3f)', dispName, r.upStats.r2); %#ok<AGROW>
        end
    end
    grid on; box on;
    xlabel('Command u [%]');
    ylabel(sprintf('Response P [%s]', unit));
    title('Nhánh lên (Up: u_{min} \rightarrow u_{max})');
    if ~isempty(legendUp)
        legend(legendUp, 'Location', 'best', 'FontSize', 9, 'Interpreter', 'none');
    end

    % Chart 2: Down branch (nhánh xuống)
    axDn = subplot(1, 2, 2);
    hold on;
    legendDn = {};
    for i = 1:n
        r = results{i};
        c = colors(i, :);
        dispName = sprintf('Valve %s', r.valveLetter);
        if hasDupValve
            dispName = r.label;
        end
        if ~isempty(r.uDn)
            errorbar(r.uDn, r.pDn, r.sDn, '-s', 'Color', c, 'LineWidth', 1.4, ...
                'MarkerSize', 4, 'CapSize', 4, 'DisplayName', dispName);
            uFitRange = linspace(r.dnFitRange(1), r.dnFitRange(2), 100);
            plot(uFitRange, polyval(r.downFit, uFitRange), '--', 'Color', c, 'LineWidth', 1.0, ...
                'HandleVisibility', 'off');
            legendDn{end+1} = sprintf('%s (R^2=%.3f)', dispName, r.downStats.r2); %#ok<AGROW>
        end
    end
    grid on; box on;
    xlabel('Command u [%]');
    ylabel(sprintf('Response P [%s]', unit));
    title('Nhánh xuống (Down: u_{max} \rightarrow u_{min})');
    if ~isempty(legendDn)
        legend(legendDn, 'Location', 'best', 'FontSize', 9, 'Interpreter', 'none');
    end

    linkaxes([axUp, axDn], 'xy');
    sgtitle(sprintf('Hình P theo u — Static Calibration (%d valve(s))', n));
end

function val = localGetMeta(keys, vals, keyName, defaultVal)
    hit = find(keys == keyName, 1);
    if isempty(hit)
        val = string(defaultVal);
    else
        val = vals(hit);
    end
end
