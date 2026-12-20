%% plot_static_force_pressure_sqlite.m
% Analyze Experiment 1a Static Force-Pressure recordings logged by
% GripperStaticForceWindow / GripperTransitionRunner into SQLite.
%
% Usage:
%   plot_static_force_pressure_sqlite()                        % file picker
%   plot_static_force_pressure_sqlite('recordings/exp1a_A_Tip_rep1_xxx.db')
%   plot_static_force_pressure_sqlite({'a.db','b.db'})         % cell array
%   plot_static_force_pressure_sqlite("a.db")                  % string scalar
%   plot_static_force_pressure_sqlite('recordings', 'pick')    % pick folder
%
% Optional name/value pairs:
%   'mv_offset' : ADC mV offset removed before pressure conversion (default 0)
%   'mv_to_kpa' : pressure scale kPa/mV (default NaN -> keep mV)
%   'finger'    : 'auto' | 'left' | 'right' | 'max' (default 'auto')
%   'nbins'     : number of force bins for mean +/- SD curves (default 15)
%
% Table III chamber-to-force mapping:
%   A: -Fx, B: Fz, C: +Fx, D: -Fy, E: +Fy

function plot_static_force_pressure_sqlite(varargin)
    [files, opts] = localParseArgs(varargin{:});
    if isempty(files)
        disp('Cancelled / no SQLite files selected.');
        return;
    end
    calibrated = ~isnan(opts.mvToKpa) && opts.mvToKpa ~= 0;
    pUnit = localTernary(calibrated, "kPa", "mV");

    nFiles = numel(files);
    datasets = cell(1, nFiles);
    for i = 1:nFiles
        datasets{i} = localLoadDb(files{i}, opts, calibrated);
    end

    fprintf('\n=== Gripper Static Force-Pressure Analysis ===\n');
    for i = 1:nFiles
        ds = datasets{i};
        fprintf('  [%d] %s\n', i, files{i});
        fprintf('      %s\n', char(localMetaTitle(ds, ds.chIdx, ds.fingerUsed)));
        fprintf('      meta: experiment_type=%s, chamber_tag=%s, repeat_idx=%s\n', ...
            char(localNA(ds.meta.experiment_type)), char(localNA(ds.meta.chamber_tag)), ...
            char(localNA(ds.meta.repeat_idx)));
        fprintf(['            close_speed=%s, close_accel=%s, open_speed=%s, ' ...
                 'open_accel=%s, cycles=%s, max_force_stop_n=%s\n'], ...
            char(localNA(ds.meta.close_speed)), char(localNA(ds.meta.close_accel)), ...
            char(localNA(ds.meta.open_speed)), char(localNA(ds.meta.open_accel)), ...
            char(localNA(ds.meta.cycles)), char(localNA(ds.meta.max_force_stop_n)));
        if strlength(ds.meta.ramp_mode) > 0
            fprintf(['            ramp_mode=%s, staircase_steps=%s, step_hold_sec=%s, ' ...
                     'step_settle_sec=%s\n'], ...
                char(localNA(ds.meta.ramp_mode)), char(localNA(ds.meta.staircase_steps)), ...
                char(localNA(ds.meta.step_hold_sec)), char(localNA(ds.meta.step_settle_sec)));
        end
    end

    localPlotTimeDomain(datasets{1});

    res = localAnalyzeStatic(datasets, opts);
    localPlotStaticFig(res, pUnit);
    localPrintTableIII(res, pUnit);
end

%% ------------------------------------------------------------------
function [files, opts] = localParseArgs(varargin)
    opts.mvOffset = 0.0;
    opts.mvToKpa = NaN;
    opts.finger = 'auto';
    opts.nbins = 15;
    posArgs = {};
    i = 1;
    while i <= numel(varargin)
        a = varargin{i};
        if (ischar(a) || (isstring(a) && isscalar(a))) && i < numel(varargin)
            k = lower(strtrim(char(a)));
            if strcmp(k, 'mv_offset') && isnumeric(varargin{i+1})
                opts.mvOffset = double(varargin{i+1});
                i = i + 2;
                continue;
            elseif strcmp(k, 'mv_to_kpa') && isnumeric(varargin{i+1})
                opts.mvToKpa = double(varargin{i+1});
                i = i + 2;
                continue;
            elseif strcmp(k, 'finger') && (ischar(varargin{i+1}) || ...
                    (isstring(varargin{i+1}) && isscalar(varargin{i+1})))
                opts.finger = lower(strtrim(char(varargin{i+1})));
                i = i + 2;
                continue;
            elseif strcmp(k, 'nbins') && isnumeric(varargin{i+1})
                opts.nbins = max(2, round(double(varargin{i+1})));
                i = i + 2;
                continue;
            end
        end
        posArgs{end+1} = a; %#ok<AGROW>
        i = i + 1;
    end
    if ~ismember(opts.finger, {'auto', 'left', 'right', 'max'})
        error('finger must be one of auto, left, right, max.');
    end

    files = {};
    if isempty(posArgs)
        thisDir = fileparts(mfilename('fullpath'));
        recDir = fullfile(thisDir, '..', 'ControlGui.Wpf', 'recordings');
        spec = localTernary(isfolder(recDir), fullfile(recDir, '*.db'), '*.db');
        [f, p] = uigetfile(spec, 'Select Gripper Static Force-Pressure SQLite DB(s)', 'MultiSelect', 'on');
        if isequal(f, 0), return; end
        if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
        return;
    end

    if numel(posArgs) == 2 && (ischar(posArgs{1}) || isstring(posArgs{1})) && ...
       (ischar(posArgs{2}) || isstring(posArgs{2})) && strcmpi(strtrim(char(posArgs{2})), 'pick')
        startDir = char(posArgs{1});
        spec = localTernary(isfolder(startDir), fullfile(startDir, '*.db'), '*.db');
        [f, p] = uigetfile(spec, 'Select Gripper Static Force-Pressure DB(s)', 'MultiSelect', 'on');
        if isequal(f, 0), return; end
        if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
        return;
    end

    if numel(posArgs) == 1
        src = posArgs{1};
        if iscell(src)
            files = cellfun(@char, src(:)', 'UniformOutput', false);
        elseif isstring(src)
            files = cellstr(src(:)');
        elseif ischar(src)
            if strcmpi(strtrim(src), 'pick')
                [f, p] = uigetfile('*.db', 'Select Gripper Static Force-Pressure DB(s)', 'MultiSelect', 'on');
                if isequal(f, 0), return; end
                if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
            elseif isfolder(src)
                [f, p] = uigetfile(fullfile(src, '*.db'), 'Select Gripper Static Force-Pressure DB(s)', 'MultiSelect', 'on');
                if isequal(f, 0), return; end
                if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
            else
                files = {src};
            end
        else
            error('Unsupported input type for dbPath/source.');
        end
        return;
    end

    for j = 1:numel(posArgs)
        a = posArgs{j};
        if iscell(a)
            files = [files, cellfun(@char, a(:)', 'UniformOutput', false)]; %#ok<AGROW>
        elseif isstring(a)
            files = [files, cellstr(a(:)')]; %#ok<AGROW>
        else
            files{end+1} = char(a); %#ok<AGROW>
        end
    end
end

%% ------------------------------------------------------------------
function ds = localLoadDb(dbPath, opts, calibrated)
    if ~isfile(dbPath), error('SQLite file not found: %s', dbPath); end
    conn = sqlite(dbPath, 'readonly');
    cleanup = onCleanup(@() close(conn));

    try
        metaTbl = fetch(conn, ...
            'SELECT COALESCE(key, '''') AS key, COALESCE(CAST(value AS TEXT), '''') AS value FROM experiment_meta');
    catch
        metaTbl = [];
    end

    colsTbl = fetch(conn, 'SELECT name FROM pragma_table_info(''samples'')');
    if istable(colsTbl), colNames = string(colsTbl.name); else, colNames = string(colsTbl(:,1)); end
    hasCmd = all(ismember(["cmd_pct_a","cmd_pct_b","cmd_pct_c","cmd_pct_d","cmd_pct_e"], colNames));
    hasForce = all(ismember(["cmd_force_a","cmd_force_b","cmd_force_c","cmd_force_d","cmd_force_e"], colNames));
    hasServo = ismember("servo_pos", colNames);
    hasTargetPos = ismember("target_pos", colNames);

    sel = ['SELECT COALESCE(CAST(t_s AS TEXT),''NaN'') AS t_s, ', ...
           'COALESCE(phase,'''') AS phase, '];
    if hasServo
        sel = [sel, 'COALESCE(CAST(servo_pos AS TEXT),''NaN'') AS servo_pos'];
    else
        sel = [sel, '''NaN'' AS servo_pos'];
    end
    for c = 0:4
        sel = [sel, sprintf(', COALESCE(CAST(adc%d_mv AS TEXT),''NaN'') AS adc%d_mv', c, c)]; %#ok<AGROW>
    end
    sel = [sel, ...
        ', COALESCE(CAST(L_Fx_N AS TEXT),''NaN'') AS L_Fx_N', ...
        ', COALESCE(CAST(L_Fy_N AS TEXT),''NaN'') AS L_Fy_N', ...
        ', COALESCE(CAST(L_Fz_N AS TEXT),''NaN'') AS L_Fz_N', ...
        ', COALESCE(CAST(L_Fmag_N AS TEXT),''NaN'') AS L_Fmag_N', ...
        ', COALESCE(CAST(R_Fx_N AS TEXT),''NaN'') AS R_Fx_N', ...
        ', COALESCE(CAST(R_Fy_N AS TEXT),''NaN'') AS R_Fy_N', ...
        ', COALESCE(CAST(R_Fz_N AS TEXT),''NaN'') AS R_Fz_N', ...
        ', COALESCE(CAST(R_Fmag_N AS TEXT),''NaN'') AS R_Fmag_N'];
    if hasCmd
        for c = 0:4
            sel = [sel, sprintf(', COALESCE(CAST(cmd_pct_%c AS TEXT),''0'') AS cmd_pct_%c', 97+c, 97+c)]; %#ok<AGROW>
        end
    end
    if hasForce
        for c = 0:4
            sel = [sel, sprintf(', COALESCE(CAST(cmd_force_%c AS TEXT),''0'') AS cmd_force_%c', 97+c, 97+c)]; %#ok<AGROW>
        end
    end
    if hasTargetPos
        sel = [sel, ', COALESCE(CAST(target_pos AS TEXT),''NaN'') AS target_pos'];
    else
        sel = [sel, ', ''NaN'' AS target_pos'];
    end
    sel = [sel, ' FROM samples ORDER BY id ASC'];
    tbl = fetch(conn, sel);
    if isempty(tbl), error('No rows in samples table of %s', dbPath); end

    ds = struct();
    ds.dbPath = dbPath;
    ds.t_s = localColDouble(tbl, 't_s', 1);
    ds.phase = localColString(tbl, 'phase', 2);
    ds.srvPos = localColDouble(tbl, 'servo_pos', 3);
    n = numel(ds.t_s);
    ds.adcMv = nan(n, 5);
    for c = 0:4
        ds.adcMv(:, c + 1) = localColDouble(tbl, sprintf('adc%d_mv', c), 4 + c);
    end
    base = 9;
    ds.lFx = localColDouble(tbl, 'L_Fx_N', base + 0);
    ds.lFy = localColDouble(tbl, 'L_Fy_N', base + 1);
    ds.lFz = localColDouble(tbl, 'L_Fz_N', base + 2);
    ds.lFmag = localColDouble(tbl, 'L_Fmag_N', base + 3);
    ds.rFx = localColDouble(tbl, 'R_Fx_N', base + 4);
    ds.rFy = localColDouble(tbl, 'R_Fy_N', base + 5);
    ds.rFz = localColDouble(tbl, 'R_Fz_N', base + 6);
    ds.rFmag = localColDouble(tbl, 'R_Fmag_N', base + 7);
    nextIdx = base + 8;
    ds.hasCmd = hasCmd;
    ds.hasForce = hasForce;
    ds.cmdPct = nan(n, 5);
    ds.cmdForce = nan(n, 5);
    if hasCmd
        for c = 0:4
            ds.cmdPct(:, c + 1) = localColDouble(tbl, sprintf('cmd_pct_%c', 97+c), nextIdx + c);
        end
        nextIdx = nextIdx + 5;
    end
    if hasForce
        for c = 0:4
            ds.cmdForce(:, c + 1) = localColDouble(tbl, sprintf('cmd_force_%c', 97+c), nextIdx + c);
        end
    end
    targetColIdx = 17 + 5 * double(hasCmd) + 5 * double(hasForce);
    ds.targetPos = localColDouble(tbl, 'target_pos', targetColIdx);
    ds.hasTargetPos = hasTargetPos;

    [mKeys, mVals] = localExtractKV(metaTbl);
    ds.meta.chamber_tag = localGetStr(mKeys, mVals, "chamber_tag", "Auto");
    ds.meta.repeat_idx = localGetStr(mKeys, mVals, "repeat_idx", "1");
    if strlength(strtrim(ds.meta.repeat_idx)) == 0, ds.meta.repeat_idx = "1"; end
    ds.meta.experiment_type = localGetOptStr(mKeys, mVals, "experiment_type");
    ds.meta.close_speed = localGetOptStr(mKeys, mVals, "close_speed");
    ds.meta.open_speed = localGetOptStr(mKeys, mVals, "open_speed");
    ds.meta.close_accel = localGetOptStr(mKeys, mVals, "close_accel");
    ds.meta.open_accel = localGetOptStr(mKeys, mVals, "open_accel");
    ds.meta.cycles = localGetOptStr(mKeys, mVals, "cycles");
    ds.meta.max_force_stop_n = localGetOptStr(mKeys, mVals, "max_force_stop_n");
    ds.meta.ramp_mode = localGetOptStr(mKeys, mVals, "ramp_mode");
    ds.meta.staircase_steps = localGetOptStr(mKeys, mVals, "staircase_steps");
    ds.meta.step_hold_sec = localGetOptStr(mKeys, mVals, "step_hold_sec");
    ds.meta.step_settle_sec = localGetOptStr(mKeys, mVals, "step_settle_sec");

    if calibrated
        ds.pressCols = (ds.adcMv - opts.mvOffset) * opts.mvToKpa;
    else
        ds.pressCols = ds.adcMv;
    end

    ds.chIdx = localChamberIndex(ds.meta.chamber_tag, ds.adcMv, dbPath);
    [ds.forceSensed, ds.fingerUsed] = localForceForChamber(ds, ds.chIdx, opts.finger);
end

%% ------------------------------------------------------------------
function idx = localChamberIndex(tag, adcMv, dbPath)
    tagU = upper(strtrim(string(tag)));
    idx = 0;
    if startsWith(tagU, "A_"), idx = 1;
    elseif startsWith(tagU, "B_"), idx = 2;
    elseif startsWith(tagU, "C_"), idx = 3;
    elseif startsWith(tagU, "D_"), idx = 4;
    elseif startsWith(tagU, "E_"), idx = 5;
    end
    if idx == 0 && ismember(tagU, ["A","B","C","D","E"])
        idx = double(char(tagU)) - double('A') + 1;
    end
    if idx == 0 && nargin >= 3 && ~isempty(dbPath)
        [~, baseName] = fileparts(char(dbPath));
        idx = localChamberFromName(lower(baseName));
    end
    if idx == 0
        spans = max(adcMv, [], 1, 'omitnan') - min(adcMv, [], 1, 'omitnan');
        spans(~isfinite(spans)) = -Inf;
        [bestVal, idx] = max(spans);
        if isempty(bestVal) || ~isfinite(bestVal), idx = 1; end
    end
end

function idx = localChamberFromName(name)
    idx = 0;
    if isempty(name), return; end
    toks = { ...
        '-fx', 1; 'minus_fx', 1; 'fx_neg', 1; 'fx-', 1; 'a_tip', 1; ...
        'chamber_a', 1; 'valve_a', 1; 'slide_down', 1; ...
        '+fx', 3; 'plus_fx', 3; 'fx_pos', 3; 'fx+', 3; 'c_base', 3; ...
        'chamber_c', 3; 'valve_c', 3; 'slide_up', 3; ...
        '-fy', 4; 'minus_fy', 4; 'fy_neg', 4; 'fy-', 4; 'd_left', 4; ...
        'chamber_d', 4; 'valve_d', 4; 'pull', 4; ...
        '+fy', 5; 'plus_fy', 5; 'fy_pos', 5; 'fy+', 5; 'e_right', 5; ...
        'chamber_e', 5; 'valve_e', 5; 'push', 5; ...
        'fz', 2; 'b_mid', 2; 'chamber_b', 2; 'valve_b', 2; 'squeeze', 2; 'normal', 2; ...
        'fx', 1; 'fy', 4};
    for k = 1:size(toks, 1)
        if contains(name, toks{k, 1})
            idx = toks{k, 2};
            return;
        end
    end
end

function lbl = localForceLabel(chIdx)
    switch chIdx
        case 1, lbl = "-Fx";
        case 2, lbl = "Fz";
        case 3, lbl = "+Fx";
        case 4, lbl = "-Fy";
        case 5, lbl = "+Fy";
        otherwise, lbl = "?";
    end
end

function [f, fgUsed] = localForceForChamber(ds, chIdx, fingerMode)
    mode = lower(string(fingerMode));
    if mode == "auto"
        m = localActiveMask(ds.phase);
        lPeak = max(abs(ds.lFmag(m)), [], 'omitnan');
        rPeak = max(abs(ds.rFmag(m)), [], 'omitnan');
        if isempty(lPeak) || ~isfinite(lPeak), lPeak = 0; end
        if isempty(rPeak) || ~isfinite(rPeak), rPeak = 0; end
        if lPeak >= rPeak, mode = "left"; else, mode = "right"; end
    end
    switch mode
        case "left"
            fgUsed = "Left";
            f = max(0, localMapComp(chIdx, ds.lFx, ds.lFy, ds.lFz));
        case "right"
            fgUsed = "Right";
            f = max(0, localMapComp(chIdx, ds.rFx, ds.rFy, ds.rFz));
        case "max"
            fgUsed = "Max";
            fL = max(0, localMapComp(chIdx, ds.lFx, ds.lFy, ds.lFz));
            fR = max(0, localMapComp(chIdx, ds.rFx, ds.rFy, ds.rFz));
            f = max(fL, fR);
        otherwise
            error('Unsupported finger mode: %s', char(mode));
    end
end

function c = localMapComp(chIdx, fx, fy, fz)
    switch chIdx
        case 1, c = -fx;
        case 2, c = fz;
        case 3, c = fx;
        case 4, c = -fy;
        case 5, c = fy;
        otherwise, c = fx;
    end
end

function m = localActiveMask(phase)
    phL = lower(strtrim(string(phase)));
    m = phL == "closing" | phL == "holding" | phL == "releasing";
    if ~any(m), m = true(size(phL)); end
end

function tf = localIsManualDataset(ds)
    expType = lower(strtrim(string(ds.meta.experiment_type)));
    rampMode = lower(strtrim(string(ds.meta.ramp_mode)));
    phL = lower(strtrim(string(ds.phase)));
    tf = expType == "static_fp_manual" || rampMode == "manual" || ...
        (~any(phL == "closing") && ~any(phL == "releasing"));
end

function [mLoad, mUnload] = localSplitManualLoadUnload(t, f)
    t = double(t(:));
    f = double(f(:));
    n = numel(f);
    dt = localMedianDt(t);
    if ~isfinite(dt) || dt <= 0, dt = 0.02; end
    if n == 0
        mLoad = false(0, 1); mUnload = false(0, 1);
        return;
    end

    good = isfinite(f);
    if ~any(good)
        fFill = zeros(n, 1);
    elseif all(good)
        fFill = f;
    else
        idxGood = find(good);
        if numel(idxGood) == 1
            fFill = repmat(f(idxGood), n, 1);
        else
            fFill = interp1(idxGood, f(good), (1:n)', 'linear');
            fFill(1:idxGood(1)) = f(idxGood(1));
            fFill(idxGood(end):n) = f(idxGood(end));
        end
    end

    win = max(3, round(0.25 / dt));
    win = min(win, n);
    fSmooth = movmean(fFill, win);

    tEff = t;
    dtAll = diff(t);
    if n >= 2 && (any(~isfinite(t)) || any(dtAll <= 0))
        tEff = (0:n-1)' * dt;
    end
    if n >= 2
        df = gradient(fSmooth, tEff);
    else
        df = zeros(n, 1);
    end

    fRange = max(fSmooth) - min(fSmooth);
    if ~isfinite(fRange), fRange = 0; end
    rateThr = max(0.05, 0.015 * max(0, fRange));

    dirV = zeros(n, 1);
    dir = 0;
    for k = 1:n
        dk = df(k);
        if isfinite(dk) && dk > rateThr
            dir = 1;
        elseif isfinite(dk) && dk < -rateThr
            dir = -1;
        end
        dirV(k) = dir;
    end
    mLoad = (dirV >= 0) & isfinite(f);
    mUnload = (dirV < 0) & isfinite(f);
end

function s = localMetaTitle(ds, chIdx, fgUsed)
    chLetter = char('A' + chIdx - 1);
    parts = {'Experiment 1a Static Force-Pressure', ...
        sprintf('Chamber %s (%s)', chLetter, char(localForceLabel(chIdx))), ...
        sprintf('Finger %s', char(fgUsed))};
    mt = ds.meta;
    if strlength(mt.experiment_type) > 0, parts{end+1} = sprintf('type=%s', char(mt.experiment_type)); end
    if strlength(mt.chamber_tag) > 0, parts{end+1} = sprintf('tag=%s', char(mt.chamber_tag)); end
    if strlength(mt.repeat_idx) > 0, parts{end+1} = sprintf('rep=%s', char(mt.repeat_idx)); end
    if strlength(mt.close_speed) > 0, parts{end+1} = sprintf('close=%s sps', char(mt.close_speed)); end
    if strlength(mt.close_accel) > 0, parts{end+1} = sprintf('closeAcc=%s', char(mt.close_accel)); end
    if strlength(mt.open_speed) > 0, parts{end+1} = sprintf('open=%s sps', char(mt.open_speed)); end
    if strlength(mt.open_accel) > 0, parts{end+1} = sprintf('openAcc=%s', char(mt.open_accel)); end
    if strlength(mt.cycles) > 0, parts{end+1} = sprintf('cycles=%s', char(mt.cycles)); end
    if strlength(mt.max_force_stop_n) > 0, parts{end+1} = sprintf('maxF=%s N', char(mt.max_force_stop_n)); end
    s = strjoin(parts, ' | ');
end

%% ------------------------------------------------------------------
function localPlotTimeDomain(ds)
    t = double(ds.t_s(:));
    ph = lower(strtrim(string(ds.phase(:))));
    ch = ds.chIdx;
    f = double(ds.forceSensed(:));
    adc = double(ds.adcMv(:, ch));
    if ds.hasCmd, cmd = double(ds.cmdPct(:, ch)); else, cmd = nan(size(adc)); end

    active = ph == "closing" | ph == "holding" | ph == "releasing";
    if ~any(active), active = true(size(ph)); end

    fNorm = localNormToMax(f, active);
    [adcNorm, adcBase, adcPeak] = localNormAdc(adc, ph, f, active);
    if ds.hasCmd
        cmdNorm = localNormToMax(cmd, active);
        cmdMax = max(cmd(active & isfinite(cmd)));
        if isempty(cmdMax), cmdMax = NaN; end
    else
        cmdNorm = nan(size(adc));
        cmdMax = NaN;
    end
    fMax = max(f(active & isfinite(f)));
    if isempty(fMax), fMax = NaN; end
    err = adcNorm - cmdNorm;
    errPlot = err;
    errPlot(~active) = NaN;

    m = active & isfinite(cmdNorm) & isfinite(adcNorm);
    rmse = NaN; mae = NaN; rVal = NaN; lagMs = NaN;
    if nnz(m) >= 2
        errV = err(m);
        rmse = sqrt(mean(errV.^2));
        mae = mean(abs(errV));
        rVal = localPearson(cmdNorm(m), adcNorm(m));
        dt = localMedianDt(t(m));
        lagMs = localXcorrLagMs(cmdNorm(m), adcNorm(m), dt);
    end

    letter = char('A' + ch - 1);
    forceLabel = char(localForceLabel(ch));

    figure('Name', 'Experiment 1a - Static Force-Pressure (Time Domain)', ...
        'Color', 'w', 'Position', [80, 50, 1180, 900]);
    ax = gobjects(1, 3);
    phaseNames = {'Closing', 'Holding', 'Releasing'};
    phaseColors = [0.85 0.33 0.10; 0.18 0.55 0.34; 0.25 0.41 0.88];
    tf = t(isfinite(t));

    isManual = localIsManualDataset(ds);
    ax(1) = subplot(3, 1, 1);
    yyaxis(ax(1), 'left');
    plot(ax(1), t, f, '-', 'Color', [0.86 0.08 0.24], 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Sensed force (%s) [N]', char(ds.fingerUsed)));
    ylabel(ax(1), 'Sensed Force [N]');
    yyaxis(ax(1), 'right');
    if isManual
        plot(ax(1), t, adc, '-', 'Color', [0.25 0.41 0.88], 'LineWidth', 1.1, ...
            'DisplayName', 'Measured valve ADC');
        ylabel(ax(1), 'Measured Valve ADC [mV]');
    else
        plot(ax(1), t, ds.srvPos, '-', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.1, ...
            'DisplayName', 'Servo position');
        ylabel(ax(1), 'Servo Position [step]');
    end
    grid(ax(1), 'on');
    hold(ax(1), 'on');
    title(ax(1), localMetaTitle(ds, ch, ds.fingerUsed), 'Interpreter', 'none');
    if isManual
        [mLoad, mUnload] = localSplitManualLoadUnload(t, f);
        localShadeMask(ax(1), t, mLoad, [0.18 0.55 0.34], 'Loading');
        localShadeMask(ax(1), t, mUnload, [0.25 0.41 0.88], 'Unloading');
    else
        localShadePhases(ax(1), t, ph, phaseNames, phaseColors);
    end
    legend(ax(1), 'Location', 'best');

    ax(2) = subplot(3, 1, 2);
    hold(ax(2), 'on'); grid(ax(2), 'on');
    if ds.hasCmd
        plot(ax(2), t, cmdNorm, '-', 'Color', [0.86 0.08 0.24], 'LineWidth', 1.3, ...
            'DisplayName', sprintf('Command norm [%%] (peak %.2f %%FS)', cmdMax));
    end
    plot(ax(2), t, fNorm, '-', 'Color', [0.18 0.55 0.34], 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Sensed force norm [%%] (peak %.2f N)', fMax));
    plot(ax(2), t, adcNorm, '-', 'Color', [0.25 0.41 0.88], 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Measured ADC norm [%%] (base %.1f, peak %.1f mV)', adcBase, adcPeak));
    ylabel(ax(2), 'Normalized [%]');
    title(ax(2), sprintf('Normalized command, sensed force and measured valve ADC - Chamber %s (%s)', ...
        letter, forceLabel));
    legend(ax(2), 'Location', 'best');
    localShadePhases(ax(2), t, ph, phaseNames, phaseColors);

    ax(3) = subplot(3, 1, 3);
    hold(ax(3), 'on'); grid(ax(3), 'on');
    plot(ax(3), t, errPlot, '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2, ...
        'DisplayName', 'Measured - Commanded [%]');
    if ~isempty(tf)
        plot(ax(3), [min(tf) max(tf)], [0 0], '--', 'Color', [0.4 0.4 0.4], ...
            'LineWidth', 0.8, 'HandleVisibility', 'off');
    end
    ylabel(ax(3), 'Tracking Error [%]');
    xlabel(ax(3), 'Time [s]');
    title(ax(3), 'Tracking Error (Measured - Commanded)');
    txt = sprintf('RMSE = %.2f %%\nMAE = %.2f %%\nPearson r = %.3f\nxcorr lag = %.1f ms', ...
        rmse, mae, rVal, lagMs);
    text(ax(3), 0.01, 0.95, txt, 'Units', 'normalized', 'VerticalAlignment', 'top', ...
        'BackgroundColor', [1 1 1], 'EdgeColor', [0.6 0.6 0.6], 'Margin', 4);
    legend(ax(3), 'Location', 'best');
    localShadePhases(ax(3), t, ph, phaseNames, phaseColors);

    linkaxes(ax, 'x');
    if ~isempty(tf), xlim(ax(1), [min(tf) max(tf)]); end
end

function localShadePhases(ax, t, ph, phaseNames, colors)
    t = double(t(:));
    ph = string(ph(:));
    yl = ylim(ax);
    if numel(yl) ~= 2 || any(~isfinite(yl)) || yl(1) == yl(2)
        yl = [0 1];
    end
    dtDefault = localMedianDt(t);
    if ~isfinite(dtDefault) || dtDefault <= 0, dtDefault = 1; end
    for k = 1:numel(phaseNames)
        mask = strcmpi(ph, string(phaseNames{k}));
        if ~any(mask), continue; end
        d = diff([false; mask(:); false]);
        starts = find(d == 1);
        ends = find(d == -1) - 1;
        for s = 1:numel(starts)
            i0 = starts(s); i1 = ends(s);
            if i1 < numel(t), x1 = t(i1 + 1); else, x1 = t(i1) + dtDefault; end
            x0 = t(i0);
            if ~isfinite(x0) || ~isfinite(x1) || x1 <= x0, continue; end
            patch(ax, 'XData', [x0 x1 x1 x0], 'YData', [yl(1) yl(1) yl(2) yl(2)], ...
                'FaceColor', colors(k, :), 'FaceAlpha', 0.12, 'EdgeColor', 'none', ...
                'HandleVisibility', 'off');
        end
    end
    ylim(ax, yl);
end

function localShadeMask(ax, t, mask, color, label)
    t = double(t(:));
    mask = logical(mask(:));
    if ~any(mask), return; end
    yl = ylim(ax);
    if numel(yl) ~= 2 || any(~isfinite(yl)) || yl(1) == yl(2)
        yl = [0 1];
    end
    dtDefault = localMedianDt(t);
    if ~isfinite(dtDefault) || dtDefault <= 0, dtDefault = 1; end
    d = diff([false; mask; false]);
    starts = find(d == 1);
    ends = find(d == -1) - 1;
    for s = 1:numel(starts)
        i0 = starts(s); i1 = ends(s);
        if i1 < numel(t), x1 = t(i1 + 1); else, x1 = t(i1) + dtDefault; end
        x0 = t(i0);
        if ~isfinite(x0) || ~isfinite(x1) || x1 <= x0, continue; end
        if s == 1
            patch(ax, 'XData', [x0 x1 x1 x0], 'YData', [yl(1) yl(1) yl(2) yl(2)], ...
                'FaceColor', color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', ...
                'DisplayName', label);
        else
            patch(ax, 'XData', [x0 x1 x1 x0], 'YData', [yl(1) yl(1) yl(2) yl(2)], ...
                'FaceColor', color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', ...
                'HandleVisibility', 'off');
        end
    end
    ylim(ax, yl);
end

function y = localNormToMax(x, mask)
    x = double(x);
    ok = mask(:) & isfinite(x(:));
    if ~any(ok), ok = isfinite(x(:)); end
    if ~any(ok), y = zeros(size(x)); return; end
    vmax = max(max(0, x(ok)));
    if ~isfinite(vmax) || vmax <= 0, vmax = 1; end
    y = 100.0 * max(0, x) / vmax;
    y(~isfinite(x)) = NaN;
end

function val = localPrctileSorted(x, p)
    x = double(x(:));
    x = x(isfinite(x));
    if isempty(x), val = NaN; return; end
    x = sort(x);
    k = ceil(p / 100.0 * numel(x));
    k = max(1, min(numel(x), k));
    val = x(k);
end

function val = localMedianFinite(x)
    x = double(x(:));
    x = x(isfinite(x));
    if isempty(x), val = NaN; else, val = median(x); end
end

function [y, base, peak] = localNormAdc(adc, phaseL, force, active)
    adc = double(adc(:));
    phaseL = lower(strtrim(string(phaseL(:))));
    force = double(force(:));
    active = active(:);
    baseMask = phaseL == "settleopen" & isfinite(adc);
    if ~any(baseMask)
        baseMask = isfinite(adc) & isfinite(force) & force <= 0.05;
    end
    if any(baseMask)
        base = median(adc(baseMask));
    else
        if any(active), base = localPrctileSorted(adc(active), 2);
        else, base = localPrctileSorted(adc, 2); end
        if ~isfinite(base), base = 0; end
    end
    if any(active), peak = localPrctileSorted(adc(active), 99);
    else, peak = localPrctileSorted(adc, 99); end
    if ~isfinite(peak), peak = base; end
    span = max(1e-6, peak - base);
    y = (adc - base) / span * 100;
    y = max(-20, min(120, y));
    y(~isfinite(adc)) = NaN;
end

function dt = localMedianDt(t)
    t = double(t(:));
    d = diff(t);
    d = d(isfinite(d) & d > 0);
    if isempty(d), dt = NaN; else, dt = median(d); end
end

function lagMs = localXcorrLagMs(cmd, meas, dt)
    lagMs = NaN;
    cmd = double(cmd(:)); meas = double(meas(:));
    n = numel(cmd);
    if n < 3 || ~isfinite(dt) || dt <= 0, return; end
    cmd = cmd - mean(cmd);
    meas = meas - mean(meas);
    maxLag = min([round(1.0 / dt), floor(n / 2), 200]);
    if maxLag < 1, maxLag = 1; end
    bestR = -Inf;
    bestD = 0;
    for d = -maxLag:maxLag
        if d >= 0
            a = cmd(1:(n - d));
            b = meas((1 + d):n);
        else
            a = cmd((1 - d):n);
            b = meas(1:(n + d));
        end
        if numel(a) < 3, continue; end
        r = localPearson(a, b);
        if isfinite(r) && r > bestR
            bestR = r;
            bestD = d;
        end
    end
    if isfinite(bestR), lagMs = bestD * dt * 1000.0; end
end

function r = localPearson(a, b)
    r = NaN;
    a = double(a(:)); b = double(b(:));
    m = isfinite(a) & isfinite(b);
    if nnz(m) < 2, return; end
    a = a(m); b = b(m);
    da = a - mean(a); db = b - mean(b);
    den = sqrt(sum(da.^2) * sum(db.^2));
    if den > 0, r = sum(da .* db) / den; end
end

%% ------------------------------------------------------------------
function res = localAnalyzeStatic(datasets, opts)
    nCh = 5;
    loadF = cell(1, nCh); loadP = cell(1, nCh);
    unloadF = cell(1, nCh); unloadP = cell(1, nCh);
    ctVals = cell(1, nCh); trkErr = cell(1, nCh);
    present = false(1, nCh);

    for i = 1:numel(datasets)
        ds = datasets{i};
        ch = ds.chIdx;
        present(ch) = true;
        f = ds.forceSensed;
        p = ds.pressCols(:, ch);
        phL = lower(strtrim(string(ds.phase)));
        active = phL == "closing" | phL == "holding" | phL == "releasing";
        if ~any(active), active = true(size(phL)); end

        isManual = localIsManualDataset(ds);
        isStair = lower(strtrim(ds.meta.ramp_mode)) == "staircase" && ...
            ds.hasTargetPos && any(isfinite(ds.targetPos));
        if isStair
            settleSec = 1.0;
            v = str2double(ds.meta.step_settle_sec);
            if isfinite(v) && v >= 0, settleSec = v; end
            [segF, segP] = localStaircaseMeans(ds.t_s, f, p, phL, ds.targetPos, "closing", settleSec);
            loadF{ch} = [loadF{ch}; segF];
            loadP{ch} = [loadP{ch}; segP];
            [segF, segP] = localStaircaseMeans(ds.t_s, f, p, phL, ds.targetPos, "releasing", settleSec);
            unloadF{ch} = [unloadF{ch}; segF];
            unloadP{ch} = [unloadP{ch}; segP];
        elseif isManual
            [mL, mU] = localSplitManualLoadUnload(ds.t_s, f);
            mL = mL & isfinite(p);
            mU = mU & isfinite(p);
            loadF{ch} = [loadF{ch}; f(mL)];
            loadP{ch} = [loadP{ch}; p(mL)];
            unloadF{ch} = [unloadF{ch}; f(mU)];
            unloadP{ch} = [unloadP{ch}; p(mU)];
        else
            keepL = localTrimFlatPhase(ds.t_s, ds.srvPos, phL, "closing");
            keepU = localTrimFlatPhase(ds.t_s, ds.srvPos, phL, "releasing");
            mL = phL == "closing" & isfinite(f) & isfinite(p) & keepL;
            mU = phL == "releasing" & isfinite(f) & isfinite(p) & keepU;
            loadF{ch} = [loadF{ch}; f(mL)];
            loadP{ch} = [loadP{ch}; p(mL)];
            unloadF{ch} = [unloadF{ch}; f(mU)];
            unloadP{ch} = [unloadP{ch}; p(mU)];
        end

        adc = double(ds.adcMv(:, ch));
        [adcNorm, ~, ~] = localNormAdc(adc, phL, f, active);
        if ds.hasCmd
            cmdNorm = localNormToMax(double(ds.cmdPct(:, ch)), active);
        else
            cmdNorm = nan(size(adc));
        end
        err = adcNorm - cmdNorm;
        me = active & isfinite(err);
        trkErr{ch} = [trkErr{ch}; err(me)];

        baseMask = phL == "settleopen";
        if ~any(baseMask)
            baseMask = isfinite(f) & f <= 0.05;
        end
        hiMask = phL == "holding" & isfinite(f);
        if ~any(hiMask)
            closMask = phL == "closing" & isfinite(f);
            if any(closMask)
                fTop = localPrctileSorted(f(closMask), 80);
                hiMask = closMask & f >= fTop;
            end
        end
        if ~any(hiMask) && isManual
            hiMask = active & isfinite(f) & f >= localPrctileSorted(f(active), 85);
        end
        if ~any(baseMask), baseMask = active; end
        if ~any(hiMask), hiMask = active; end
        delta = nan(1, nCh);
        for k = 1:nCh
            bk = localMedianFinite(ds.adcMv(baseMask, k));
            if ~isfinite(bk)
                bk = localPrctileSorted(ds.adcMv(active, k), 2);
            end
            hk = localMedianFinite(ds.adcMv(hiMask, k));
            if isfinite(bk) && isfinite(hk)
                delta(k) = max(0, hk - bk);
            end
        end
        deltaTarget = delta(ch);
        others = delta(setdiff(1:nCh, ch));
        others = others(isfinite(others));
        if isfinite(deltaTarget) && deltaTarget > 1e-6 && ~isempty(others)
            ctVals{ch} = [ctVals{ch}; max(others) / deltaTarget * 100];
        else
            ctVals{ch} = [ctVals{ch}; NaN];
        end
    end

    res = repmat(struct('present', false, 'chIdx', 0, 'letter', "", 'forceLabel', "", ...
        'fC', [], 'pM', [], 'pSD', [], 'fU', [], 'pUM', [], ...
        'a', NaN, 'b', NaN, 'r2', NaN, 'fitFmin', NaN, 'fitFmax', NaN, ...
        'hysteresis', NaN, 'crosstalk', NaN, 'rmse', NaN), 1, nCh);

    for ch = 1:nCh
        res(ch).present = present(ch);
        res(ch).chIdx = ch;
        res(ch).letter = string(char('A' + ch - 1));
        res(ch).forceLabel = localForceLabel(ch);
        if ~present(ch), continue; end

        [fC, pM, pSD] = localBinnedPF(loadF{ch}, loadP{ch}, opts.nbins);
        [fU, pUM] = localBinnedPF(unloadF{ch}, unloadP{ch}, opts.nbins);
        res(ch).fC = fC; res(ch).pM = pM; res(ch).pSD = pSD;
        res(ch).fU = fU; res(ch).pUM = pUM;
        if numel(fC) >= 2
            [aFit, bFit, r2, fminFit, fmaxFit] = localFitStatic(fC, pM);
            res(ch).a = aFit; res(ch).b = bFit; res(ch).r2 = r2;
            res(ch).fitFmin = fminFit; res(ch).fitFmax = fmaxFit;
        end
        res(ch).hysteresis = localHysteresis(fC, pM, fU, pUM);
        cv = ctVals{ch};
        cv = cv(isfinite(cv));
        if ~isempty(cv), res(ch).crosstalk = mean(cv); end
        ev = trkErr{ch};
        ev = ev(isfinite(ev));
        if ~isempty(ev), res(ch).rmse = sqrt(mean(ev.^2)); end
    end
end

function [segF, segP] = localStaircaseMeans(t, force, press, phaseL, targetPos, phaseName, settleSec)
    segF = []; segP = [];
    t = double(t(:)); force = double(force(:)); press = double(press(:));
    targetPos = double(targetPos(:));
    ph = lower(strtrim(string(phaseL(:))));
    mask = ph == string(phaseName) & isfinite(t) & isfinite(force) & ...
        isfinite(press) & isfinite(targetPos);
    idx = find(mask);
    if isempty(idx), return; end
    tp = targetPos(idx);
    nIdx = numel(idx);
    segStart = 1;
    for k = 2:(nIdx + 1)
        if k > nIdx
            isSplit = true;
        else
            isSplit = (idx(k) ~= idx(k - 1) + 1) || (abs(tp(k) - tp(k - 1)) > 1e-6);
        end
        if ~isSplit, continue; end
        seg = idx(segStart:(k - 1));
        tSeg = t(seg);
        fSeg = force(seg);
        pSeg = press(seg);
        nSeg = numel(seg);
        keep = (tSeg - tSeg(1)) >= settleSec;
        if ~any(keep)
            nKeep = max(1, ceil(0.3 * nSeg));
            keep = false(nSeg, 1);
            keep((nSeg - nKeep + 1):nSeg) = true;
        end
        if any(keep)
            segF(end+1, 1) = mean(fSeg(keep)); %#ok<AGROW>
            segP(end+1, 1) = mean(pSeg(keep)); %#ok<AGROW>
        end
        segStart = k;
    end
end

function keep = localTrimFlatPhase(t, servoPos, phaseL, phaseName)
    t = double(t(:));
    servoPos = double(servoPos(:));
    ph = lower(strtrim(string(phaseL(:))));
    keep = false(size(ph));
    mask = ph == phaseName;
    if ~any(mask)
        keep(:) = true;
        return;
    end
    d = diff([false; mask; false]);
    starts = find(d == 1);
    ends = find(d == -1) - 1;
    for s = 1:numel(starts)
        idx = (starts(s):ends(s))';
        tB = t(idx);
        spB = servoPos(idx);
        keepCount = numel(idx);
        if numel(idx) >= 2 && nnz(isfinite(spB)) >= 2 && all(isfinite(tB))
            dSp = diff(spB);
            moving = find(isfinite(dSp) & abs(dSp) > 0, 1, 'last');
            if isempty(moving)
                tailStart = 1;
            else
                tailStart = moving + 1;
            end
            if tailStart <= numel(idx)
                tailDur = tB(end) - tB(tailStart);
                if tailDur > 2.0
                    keepCount = max(1, tailStart);
                end
            end
        end
        keep(idx(1:keepCount)) = true;
    end
end

function [fC, pM, pSD] = localBinnedPF(force, press, nbins)
    fC = []; pM = []; pSD = [];
    force = double(force(:)); press = double(press(:));
    ok = isfinite(force) & isfinite(press);
    force = force(ok); press = press(ok);
    if numel(force) < 2, return; end
    fmin = min(force); fmax = max(force);
    if fmax <= fmin, return; end
    edges = linspace(fmin, fmax, nbins + 1);
    for b = 1:nbins
        m = force >= edges(b) & force < edges(b + 1);
        if b == nbins, m = force >= edges(b) & force <= edges(b + 1); end
        if ~any(m), continue; end
        fC(end+1, 1) = mean(force(m)); %#ok<AGROW>
        pM(end+1, 1) = mean(press(m)); %#ok<AGROW>
        pSD(end+1, 1) = std(press(m)); %#ok<AGROW>
    end
end

function [a, b, r2, fminFit, fmaxFit] = localFitStatic(fC, pM)
    a = NaN; b = NaN; r2 = NaN; fminFit = NaN; fmaxFit = NaN;
    f = double(fC(:)); p = double(pM(:));
    ok = isfinite(f) & isfinite(p);
    f = f(ok); p = p(ok);
    if numel(f) < 2, return; end
    pLo = min(p); pHi = max(p); pRange = pHi - pLo;
    if pRange <= 0, return; end
    deadF = localFirstOr(f, p >= pLo + 0.05 * pRange, f(1));
    satF = localFirstOr(f, p >= pLo + 0.98 * pRange, f(end));
    active = p > pLo + 0.05 * pRange & p < pLo + 0.98 * pRange;
    if nnz(active) < 2
        active = f >= deadF & f <= satF;
    end
    if nnz(active) < 2
        active = true(size(f));
    end
    pf = polyfit(f(active), p(active), 1);
    a = pf(1); b = pf(2);
    yhat = polyval(pf, f(active));
    ssr = sum((p(active) - yhat).^2);
    sst = sum((p(active) - mean(p(active))).^2);
    if sst > 0, r2 = 1 - ssr / sst; end
    fminFit = min(f(active)); fmaxFit = max(f(active));
end

function v = localFirstOr(vec, mask, defaultVal)
    hit = find(mask, 1, 'first');
    if isempty(hit), v = defaultVal; else, v = vec(hit); end
end

function h = localHysteresis(fC, pM, fU, pUM)
    h = NaN;
    if isempty(fC) || isempty(fU), return; end
    lo = max(min(fC), min(fU));
    hi = min(max(fC), max(fU));
    if ~(hi > lo), return; end
    gridF = linspace(lo, hi, max(10, numel(fC)));
    pLg = interp1(fC(:), pM(:), gridF, 'linear');
    pUg = interp1(fU(:), pUM(:), gridF, 'linear');
    fs = max(pM(:)) - min(pM(:));
    if ~isfinite(fs) || fs <= 0
        fs = max([pM(:); pUM(:)]) - min([pM(:); pUM(:)]);
    end
    if ~isfinite(fs) || fs <= 0, return; end
    h = max(abs(pLg - pUg)) / fs * 100;
end

%% ------------------------------------------------------------------
function localPlotStaticFig(res, pUnit)
    presentMask = arrayfun(@(r) r.present, res);
    tangList = find(presentMask & ismember(1:numel(res), [1 3 4 5]));
    normList = find(presentMask & ismember(1:numel(res), 2));
    yLab = char(localTernary(pUnit == "kPa", "Pressure [kPa]", "Valve ADC [mV]"));
    figure('Name', 'Experiment 1a - Static Force-Pressure Relation (Paper Fig. 7 style)', ...
        'Color', 'w', 'Position', [120, 80, 1240, 540]);
    if ~isempty(tangList) && ~isempty(normList)
        ax1 = subplot(1, 2, 1);
        localDrawStaticPanel(ax1, res, tangList, ...
            '(a) Tangential chambers (A, C, D, E)', yLab);
        ax2 = subplot(1, 2, 2);
        localDrawStaticPanel(ax2, res, normList, '(b) Normal chamber B', yLab);
    else
        allList = find(presentMask);
        ax1 = subplot(1, 1, 1);
        localDrawStaticPanel(ax1, res, allList, ...
            'Static Force-Pressure Relation (loading mean \pm SD, unloading dotted)', yLab);
    end
end

function localDrawStaticPanel(ax, res, chList, panelTitle, yLab)
    hold(ax, 'on'); grid(ax, 'on');
    colors = [0.86 0.08 0.24; 1.00 0.55 0.00; 0.18 0.55 0.34; 0.25 0.41 0.88; 0.50 0.00 0.50];
    markers = {'o', 's', '^', 'd', 'v'};
    for k = 1:numel(chList)
        ch = chList(k);
        r = res(ch);
        if ~r.present || isempty(r.fC), continue; end
        col = colors(ch, :);
        lbl = sprintf('%s (%s)', char(r.letter), char(r.forceLabel));
        errorbar(ax, r.fC, r.pM, r.pSD, markers{ch}, 'Color', col, ...
            'MarkerFaceColor', col, 'LineWidth', 1.1, 'MarkerSize', 5, ...
            'CapSize', 4, 'DisplayName', [lbl ' load']);
        if isfinite(r.a) && isfinite(r.b) && isfinite(r.fitFmin) && isfinite(r.fitFmax)
            xs = linspace(r.fitFmin, r.fitFmax, 40);
            plot(ax, xs, r.a * xs + r.b, '-', 'Color', col, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('%s fit (R^2=%.3f)', lbl, r.r2));
        end
        if ~isempty(r.fU) && ~isempty(r.pUM)
            plot(ax, r.fU, r.pUM, ':', 'Color', col, 'LineWidth', 1.5, ...
                'DisplayName', [lbl ' unload']);
        end
    end
    xlabel(ax, 'Force F [N]');
    ylabel(ax, yLab);
    title(ax, panelTitle);
    legend(ax, 'Location', 'best');
    hold(ax, 'off');
end

function localPrintTableIII(res, pUnit)
    fprintf('\n=== Table III: Static Force-Pressure Relation (%s) ===\n', char(pUnit));
    fprintf('%-8s %-8s %14s %14s %8s %16s %14s %18s\n', ...
        'Chamber', 'Force', sprintf('a (%s/N)', char(pUnit)), sprintf('b (%s)', char(pUnit)), ...
        'R^2', 'Hysteresis (%FS)', 'Crosstalk (%)', 'Tracking RMSE (%)');
    for ch = 1:numel(res)
        r = res(ch);
        if ~r.present, continue; end
        fprintf('%-8s %-8s %14.4f %14.4f %8.4f %16.2f %14.2f %18.3f\n', ...
            char(r.letter), char(r.forceLabel), r.a, r.b, r.r2, ...
            r.hysteresis, r.crosstalk, r.rmse);
    end
    fprintf('\n');
end

%% ------------------------------------------------------------------
function out = localTernary(cond, a, b)
    if cond, out = a; else, out = b; end
end

function s = localNA(v)
    if isempty(v)
        s = "n/a";
        return;
    end
    s = string(v);
    if any(ismissing(s)) || strlength(strtrim(s)) == 0, s = "n/a"; end
end

function [keys, vals] = localExtractKV(tbl)
    if isempty(tbl), keys = strings(0, 1); vals = strings(0, 1); return; end
    if istable(tbl)
        keys = string(tbl.key); vals = string(tbl.value);
    else
        keys = string(tbl(:, 1)); vals = string(tbl(:, 2));
    end
    keys(ismissing(keys)) = "";
    vals(ismissing(vals)) = "";
end

function val = localGetStr(keys, vals, keyName, defaultVal)
    hit = find(keys == keyName, 1);
    if isempty(hit) || ismissing(vals(hit)), val = string(defaultVal); else, val = string(strtrim(vals(hit))); end
end

function val = localGetOptStr(keys, vals, keyName)
    hit = find(keys == keyName, 1);
    if isempty(hit) || ismissing(vals(hit)), val = ""; else, val = string(strtrim(vals(hit))); end
end

function col = localColDouble(tbl, colName, colIdx)
    if istable(tbl), raw = tbl.(colName); else, raw = tbl(:, colIdx); end
    col = localCellOrArrayToDouble(raw);
end

function out = localCellOrArrayToDouble(raw)
    if isnumeric(raw), out = double(raw); return; end
    if isstring(raw) || iscategorical(raw), out = str2double(string(raw)); return; end
    if iscell(raw)
        n = numel(raw); out = nan(n, 1);
        for i = 1:n
            v = raw{i};
            if isnumeric(v) && isscalar(v), out(i) = double(v);
            elseif (ischar(v) || isstring(v)) && ~isempty(v), out(i) = str2double(v); end
        end
        return;
    end
    out = double(raw);
end

function col = localColString(tbl, colName, colIdx)
    if istable(tbl), col = string(tbl.(colName)); else, col = string(tbl(:, colIdx)); end
end
