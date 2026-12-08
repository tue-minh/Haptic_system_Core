%% plot_gripper_transition_sqlite.m
% Plot & analyze Experiment 1a (Force -> Pressure) logged by
% GripperTransitionWindow.xaml.cs / GripperTransitionRunner.cs into SQLite.
%
% The runner records, per sample: time, phase, valve command bytes
% (cmd_byte_a..e), commanded force (cmd_force_a..e), commanded valve drive
% percentage (cmd_pct_a..e), CNC position (step_x/y/z_mm), the 5 valve ADC
% channels (adc0..4_mv) and both PaXini finger metrics.
%
% Usage (single file):
%   plot_gripper_transition_sqlite()                          % opens file picker
%   plot_gripper_transition_sqlite('recordings/exp1a_B_Mid_rep1_xxx.db')
%
% Usage (multi-file, aggregate repeats per chamber):
%   plot_gripper_transition_sqlite('recordings', 'pick')      % pick folder, then multi-select DBs
%   plot_gripper_transition_sqlite({'a.db','b.db','c.db'})    % explicit cell array
%   files = dir('recordings/*.db');
%   plot_gripper_transition_sqlite(fullfile({files.folder}, {files.name}))
%
% Optional name/value options (varargin):
%   'mv_offset' : ADC mV offset removed before conversion (default 0)
%   'mv_to_kpa' : pressure scale (kPa per mV) (default NaN -> keep mV, uncalibrated)
%
% Backward compatible: older .db files without the costep_byte/cmd/step columns
% are still plotted (command/CNC/force-pressure analyses are skipped cleanly).

function plot_gripper_transition_sqlite(varargin)
    [files, mvOffset, mvToKpa] = localParseArgs(varargin{:});
    if isempty(files)
        disp('Cancelled / no SQLite files selected.');
        return;
    end
    calibrated = ~isnan(mvToKpa) && mvToKpa ~= 0;

    nFiles = numel(files);

    % ---- Load every file ---------------------------------------------
    datasets = cell(1, nFiles);
    for i = 1:nFiles
        datasets{i} = localLoadDb(files{i}, mvOffset, mvToKpa, calibrated);
    end

    % ---- Single-file detailed time-domain views ---------------------
    if nFiles == 1
        localPlotTimeDomain(datasets{1}, files{1});
    end

    % ---- Aggregate P-vs-F analysis (per chamber / valve / finger) ----
    [forceAll, adcAll, chamberAll, fingerAll, valveAll, repAll] = localGatherPF(datasets);
    if isempty(forceAll)
        fprintf('No force/pressure pairs available for P-vs-F analysis (older DB or no contact).\n');
        return;
    end

    pUnit = ternary(calibrated, 'kPa', 'mV');
    chambers = unique(chamberAll);
    valves = unique(valveAll);
    fingers = unique(fingerAll);

    % Figure: P vs F with error bars, per chamber & finger, plus fit annotation.
    figure('Name', 'Experiment 1a - Pressure vs Force (mean +/- SD)', ...
        'Color', 'w', 'Position', [120, 90, 1120, 720]);
    nCh = numel(chambers);
    for ci = 1:nCh
        subplot(nCh, 1, ci);
        hold on; grid on;
        ch = chambers(ci);
        fprintf('\n=== Chamber %s (%s) ===\n', ch, pUnit);
        for fi = 1:numel(fingers)
            fg = fingers(fi);
            m = chamberAll == ch & fingerAll == fg;
            if ~any(m), continue; end
            [fC, pM, pSD, nBin] = localBinnedPF(forceAll(m), adcAll(m), 18);
            if isempty(fC), continue; end
            err = pSD;
            col = localFingerColor(fg);
            errorbar(fC, pM, err, 'o', 'Color', col, 'LineWidth', 1.3, ...
                'MarkerFaceColor', col, 'CapSize', 4, 'DisplayName', sprintf('%s finger', fg));
            [slope, r2, deadband, sat, satForce] = localFitPF(fC, pM);
            fprintf(['  %-6s: slope=%.4f %s/N  R^2=%.3f  deadband=[0, %.3f] N  ' ...
                     'saturation=%.3f %s @ F>=%.3f N  (bins=%d)\n'], ...
                fg, slope, pUnit, r2, deadband, sat, pUnit, satForce, numel(fC));
            % Draw fitted line over the active (pre-saturation) span.
            xs = linspace(min(fC), satForce, 50);
            if slope ~= 0
                order = min(2, numel(fC) - 1);
                pf = polyfit(fC, pM, order);
                plot(xs, polyval(pf, xs), '--', 'Color', col, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
        end
        xlabel('Force F [N]'); ylabel(sprintf('Pressure [%s]', pUnit));
        title(sprintf('P vs F - Chamber %s (mean \\pm SD)', ch));
        legend('Location', 'best');
    end

    % ---- Deadband & saturation summary table ------------------------
    fprintf('\n=== Chamber deadband / saturation summary ===\n');
    for ci = 1:nCh
        ch = chambers(ci);
        m = chamberAll == ch;
        [fC, pM] = localBinnedPF(forceAll(m), adcAll(m), 18);
        if numel(fC) < 2, continue; end
        [slope, r2, deadband, sat, satForce] = localFitPF(fC, pM);
        fprintf('  %-8s slope=%.4f %s/N  R^2=%.3f  deadband=%.3f N  sat=%.3f %s @ %.3f N\n', ...
            ch, slope, pUnit, r2, deadband, sat, pUnit, satForce);
    end
    fprintf('\n');
end

%% ------------------------------------------------------------------
function ds = localLoadDb(dbPath, mvOffset, mvToKpa, calibrated)
    if ~isfile(dbPath), error('SQLite file not found: %s', dbPath); end
    conn = sqlite(dbPath, 'readonly');
    cleanup = onCleanup(@() close(conn));

    metaTbl = fetch(conn, 'SELECT COALESCE(key, '''') AS key, COALESCE(CAST(value AS TEXT), '''') AS value FROM experiment_meta');

    colsTbl = fetch(conn, 'SELECT name FROM pragma_table_info(''samples'')');
    if istable(colsTbl), colNames = string(colsTbl.name); else, colNames = string(colsTbl(:,1)); end
    hasCmd   = all(ismember(["cmd_byte_a","cmd_byte_e","cmd_pct_a","cmd_pct_e"], colNames));
    hasForce = all(ismember(["cmd_force_a","cmd_force_e"], colNames));
    hasStep  = all(ismember(["step_x_mm","step_y_mm","step_z_mm"], colNames));

    % Base select (always-present columns).
    sel = [ ...
        'SELECT COALESCE(CAST(t_s AS TEXT),''NaN'') AS t_s, ', ...
        'COALESCE(phase,'''') AS phase, ', ...
        'COALESCE(CAST(servo_pos AS TEXT),''NaN'') AS servo_pos, ', ...
        'COALESCE(CAST(servo_load_pct AS TEXT),''NaN'') AS servo_load_pct '];
    for c = 0:4
        sel = [sel, sprintf(', COALESCE(CAST(adc%d_mv AS TEXT),''NaN'') AS adc%d_mv', c, c)];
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
            sel = [sel, sprintf(', COALESCE(CAST(cmd_byte_%c AS TEXT),''0'') AS cmd_byte_%c', 97+c, 97+c)];
        end
        for c = 0:4
            sel = [sel, sprintf(', COALESCE(CAST(cmd_pct_%c AS TEXT),''0'') AS cmd_pct_%c', 97+c, 97+c)];
        end
    end
    if hasForce
        for c = 0:4
            sel = [sel, sprintf(', COALESCE(CAST(cmd_force_%c AS TEXT),''0'') AS cmd_force_%c', 97+c, 97+c)];
        end
    end
    if hasStep
        sel = [sel, ', COALESCE(CAST(step_x_mm AS TEXT),''NaN'') AS step_x_mm', ...
                    ', COALESCE(CAST(step_y_mm AS TEXT),''NaN'') AS step_y_mm', ...
                    ', COALESCE(CAST(step_z_mm AS TEXT),''NaN'') AS step_z_mm'];
    end
    sel = [sel, ' FROM samples ORDER BY id ASC'];
    tbl = fetch(conn, sel);
    if isempty(tbl), error('No rows in samples table of %s', dbPath); end

    [mKeys, mVals] = localExtractKV(metaTbl);
    ds.dbPath    = dbPath;
    ds.t_s       = localColDouble(tbl, 't_s', 1);
    ds.phase     = localColString(tbl, 'phase', 2);
    ds.srvPos    = localColDouble(tbl, 'servo_pos', 3);
    ds.srvLoad   = localColDouble(tbl, 'servo_load_pct', 4);
    ds.adcMv     = zeros(numel(ds.t_s), 5);
    for c = 0:4
        ds.adcMv(:, c + 1) = localColDouble(tbl, sprintf('adc%d_mv', c), 5 + c);
    end
    base = 10;
    ds.lFx    = localColDouble(tbl, 'L_Fx_N', base + 0);
    ds.lFy    = localColDouble(tbl, 'L_Fy_N', base + 1);
    ds.lFz    = localColDouble(tbl, 'L_Fz_N', base + 2);
    ds.lFmag  = localColDouble(tbl, 'L_Fmag_N', base + 3);
    ds.rFx    = localColDouble(tbl, 'R_Fx_N', base + 4);
    ds.rFy    = localColDouble(tbl, 'R_Fy_N', base + 5);
    ds.rFz    = localColDouble(tbl, 'R_Fz_N', base + 6);
    ds.rFmag  = localColDouble(tbl, 'R_Fmag_N', base + 7);

    ds.hasCmd = hasCmd; ds.hasForce = hasForce; ds.hasStep = hasStep;
    ds.cmdByte  = nan(numel(ds.t_s), 5);
    ds.cmdPct   = nan(numel(ds.t_s), 5);
    ds.cmdForce = nan(numel(ds.t_s), 5);
    if hasCmd
        for c = 0:4
            ds.cmdByte(:, c + 1) = localColDouble(tbl, sprintf('cmd_byte_%c', 97+c), base + 8 + c);
            ds.cmdPct(:, c + 1)  = localColDouble(tbl, sprintf('cmd_pct_%c', 97+c), base + 13 + c);
        end
    end
    if hasForce
        off = base + 8 + (5*hasCmd) + (5*hasCmd);
        for c = 0:4
            ds.cmdForce(:, c + 1) = localColDouble(tbl, sprintf('cmd_force_%c', 97+c), off + c);
        end
    end
    ds.stepX = nan(numel(ds.t_s), 1); ds.stepY = ds.stepX; ds.stepZ = ds.stepX;
    if hasStep
        so = base + 8 + (5*hasCmd) + (5*hasCmd) + (5*hasForce);
        ds.stepX = localColDouble(tbl, 'step_x_mm', so + 0);
        ds.stepY = localColDouble(tbl, 'step_y_mm', so + 1);
        ds.stepZ = localColDouble(tbl, 'step_z_mm', so + 2);
    end

    ds.chamber = string(localGetStr(mKeys, mVals, "chamber_tag", "Auto"));
    ds.repeat  = str2double(localGetStr(mKeys, mVals, "repeat_idx", "1"));
    if isnan(ds.repeat), ds.repeat = 1; end

    % Convert ADC to pressure (mV baseline-corrected) if calibrated, else keep mV.
    if calibrated
        ds.pressCols = (ds.adcMv - mvOffset) * mvToKpa;
    else
        ds.pressCols = ds.adcMv;
    end
end

%% ------------------------------------------------------------------
function [force, adc, chamber, finger, valve, rep] = localGatherPF(datasets)
    force = []; adc = []; chamber = strings(0,1); finger = strings(0,1);
    valve = strings(0,1); rep = [];
    activePhase = @(ph) ph == "Closing" | ph == "Holding" | ph == "MovingOut" | ph == "HoldAtTarget" | ph == "Returning" | ph == "Releasing";

    for i = 1:numel(datasets)
        ds = datasets{i};
        ch = string(ds.chamber);
        vList = localResolveActiveValves(ds, ch);
        for vi = 1:numel(vList)
            v = vList(vi);
            p = ds.pressCols(:, v);
            chLabel = ch;
            if ch == "Auto"
                chLabel = string(sprintf('Valve_%c', 64 + v));
            end

            % Pick the stimulus force component matching HapticPayloadSynthesizer:
            %   A(+Fy), B(Fz), C(-Fy), D(-Fx), E(+Fx); fallback to Fmag if shear component was not excited.
            for fgi = 1:2
                fg = ternary(fgi == 1, "Left", "Right");
                fx = ternary(fgi == 1, ds.lFx, ds.rFx);
                fy = ternary(fgi == 1, ds.lFy, ds.rFy);
                fz = ternary(fgi == 1, ds.lFz, ds.rFz);
                fm = ternary(fgi == 1, ds.lFmag, ds.rFmag);
                switch v
                    case 1 % A (+Fy)
                        f = max(0, fy);
                        if max(f, [], 'omitnan') < 0.15, f = fm; end
                    case 2 % B (Fz)
                        f = fz;
                    case 3 % C (-Fy)
                        f = max(0, -fy);
                        if max(f, [], 'omitnan') < 0.15, f = fm; end
                    case 4 % D (-Fx)
                        % Right sensor is opposite-facing in synthesizer: fxNet = (fxL - fxR)/2
                        f = ternary(fgi == 1, max(0, -fx), max(0, fx));
                        if max(f, [], 'omitnan') < 0.15, f = fm; end
                    case 5 % E (+Fx)
                        f = ternary(fgi == 1, max(0, fx), max(0, -fx));
                        if max(f, [], 'omitnan') < 0.15, f = fm; end
                end

                m = ~isnan(f) & ~isnan(p) & activePhase(ds.phase);
                if ~any(m), continue; end
                force   = [force; f(m)]; %#ok<AGROW>
                adc     = [adc; p(m)]; %#ok<AGROW>
                chamber = [chamber; repmat(chLabel, nnz(m), 1)]; %#ok<AGROW>
                finger  = [finger; repmat(fg, nnz(m), 1)]; %#ok<AGROW>
                valve   = [valve; repmat(string(sprintf('%c', 64 + v)), nnz(m), 1)]; %#ok<AGROW>
                rep     = [rep; repmat(ds.repeat, nnz(m), 1)]; %#ok<AGROW>
            end
        end
    end
end

function vList = localResolveActiveValves(ds, ch)
    if startsWith(ch, "A_"), vList = 1; return; end
    if startsWith(ch, "B_"), vList = 2; return; end
    if startsWith(ch, "C_"), vList = 3; return; end
    if startsWith(ch, "D_"), vList = 4; return; end
    if startsWith(ch, "E_"), vList = 5; return; end

    % Auto mode: pick valves with nonzero command or substantial ADC excursion
    vList = [];
    if ds.hasCmd
        vList = find(max(ds.cmdByte, [], 1, 'omitnan') > 0);
    end
    if isempty(vList)
        span = max(ds.adcMv, [], 1, 'omitnan') - min(ds.adcMv, [], 1, 'omitnan');
        vList = find(span > 20.0);
        if isempty(vList)
            [~, best] = max(span);
            vList = best;
        end
    end
end

function [files, mvOffset, mvToKpa] = localParseArgs(varargin)
    mvOffset = 0.0;
    mvToKpa = NaN;
    posArgs = {};
    i = 1;
    while i <= numel(varargin)
        a = varargin{i};
        if (ischar(a) || (isstring(a) && isscalar(a))) && i < numel(varargin) && isnumeric(varargin{i+1})
            k = lower(strtrim(char(a)));
            if strcmp(k, 'mv_offset')
                mvOffset = double(varargin{i+1});
                i = i + 2;
                continue;
            elseif strcmp(k, 'mv_to_kpa')
                mvToKpa = double(varargin{i+1});
                i = i + 2;
                continue;
            end
        end
        posArgs{end+1} = a; %#ok<AGROW>
        i = i + 1;
    end

    files = {};
    if isempty(posArgs)
        thisDir = fileparts(mfilename('fullpath'));
        recDir = fullfile(thisDir, '..', 'ControlGui.Wpf', 'recordings');
        spec = ternary(isfolder(recDir), fullfile(recDir, '*.db'), '*.db');
        [f, p] = uigetfile(spec, 'Select Gripper Transition Experiment SQLite DB(s)', 'MultiSelect', 'on');
        if isequal(f, 0), return; end
        if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
        return;
    end

    if numel(posArgs) == 2 && (ischar(posArgs{1}) || isstring(posArgs{1})) && ...
       (ischar(posArgs{2}) || isstring(posArgs{2})) && strcmpi(strtrim(char(posArgs{2})), 'pick')
        startDir = char(posArgs{1});
        spec = ternary(isfolder(startDir), fullfile(startDir, '*.db'), '*.db');
        [f, p] = uigetfile(spec, 'Select DB(s) to aggregate', 'MultiSelect', 'on');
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
                [f, p] = uigetfile('*.db', 'Select DB(s) to aggregate', 'MultiSelect', 'on');
                if isequal(f, 0), return; end
                if ischar(f), files = {fullfile(p, f)}; else, files = cellfun(@(x) fullfile(p, x), f, 'UniformOutput', false); end
            elseif isfolder(src)
                [f, p] = uigetfile(fullfile(src, '*.db'), 'Select DB(s) to aggregate', 'MultiSelect', 'on');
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
function [fC, pM, pSD, nB] = localBinnedPF(force, press, nbins)
    fC = []; pM = []; pSD = []; nB = [];
    ok = ~isnan(force) & ~isnan(press);
    force = force(ok); press = press(ok);
    if numel(force) < 4, return; end
    edges = linspace(min(force), max(force), nbins + 1);
    if edges(1) == edges(end), return; end
    for b = 1:nbins
        m = force >= edges(b) & force < edges(b + 1);
        if b == nbins, m = force >= edges(b) & force <= edges(b + 1); end
        if nnz(m) < 1, continue; end
        fC(end+1, 1) = mean(force(m));          %#ok<AGROW>
        pM(end+1, 1) = mean(press(m));          %#ok<AGROW>
        pSD(end+1, 1) = std(press(m));          %#ok<AGROW>
        nB(end+1, 1) = nnz(m);                  %#ok<AGROW>
    end
end

%% ------------------------------------------------------------------
function [slope, r2, deadband, sat, satForce] = localFitPF(fC, pM)
    % 1) slope + R^2 over the active (responsive) region.
    p = pM(:); f = fC(:);
    pRange = max(p) - min(p);
    active = p > (min(p) + 0.05 * pRange);     % ignore the flat closed deadband floor
    if nnz(active) >= 2
        pf = polyfit(f(active), p(active), 1);
        slope = pf(1);
        yhat = polyval(pf, f(active));
        ssr = sum((p(active) - yhat).^2);
        sst = sum((p(active) - mean(p(active))).^2);
        r2 = ternary(sst > 0, 1 - ssr / sst, NaN);
    else
        slope = 0; r2 = NaN;
    end
    % 2) deadband: force interval below which pressure stays near baseline.
    floorVal = min(p);
    responsive = p > floorVal + 0.05 * pRange;
    if any(responsive)
        deadband = f(find(responsive, 1, 'first'));
    else
        deadband = f(1);
    end
    % 3) saturation: plateau value reached at the high-force end.
    sat = max(p);
    hi = p >= (sat - 0.02 * pRange);
    satForce = f(find(hi, 1, 'first'));
end

%% ------------------------------------------------------------------
function localPlotTimeDomain(ds, dbPath)
    t = ds.t_s;
    % Auto-generate valve colours (neutral-friendly, information-carrying).
    valveColors = [0.86 0.08 0.24; 1.00 0.55 0.00; 0.18 0.55 0.34; 0.25 0.41 0.88; 0.50 0.00 0.50];
    valveLabels = {'A', 'B', 'C', 'D', 'E'};

    hasStepMotion = ds.hasStep && any(~isnan(ds.stepX) | ~isnan(ds.stepY) | ~isnan(ds.stepZ));
    nSub = 3 + double(ds.hasCmd) + double(hasStepMotion);

    figure('Name', 'Experiment 1a - Force -> Pressure (Time Domain)', ...
        'Color', 'w', 'Position', [80, 60, 1180, 900]);
    ax = gobjects(1, nSub);
    k = 0;
    phaseChanges = find(ds.phase(2:end) ~= ds.phase(1:end-1)) + 1;

    k = k + 1; ax(k) = subplot(nSub, 1, k); %#ok<NASGU>
    yyaxis left; plot(t, ds.srvPos, 'k-', 'LineWidth', 1.4, 'DisplayName', 'Servo Pos'); ylabel('Servo Step');
    yyaxis right; plot(t, ds.srvLoad, '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.0, 'DisplayName', 'Load [%]'); ylabel('Load [%]');
    grid on; hold on;
    for idx = phaseChanges.'
        xline(t(idx), ':', char(ds.phase(idx)), 'Color', [0.5 0.5 0.5], 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
    end
    title(sprintf('Experiment 1a: Force -> Pressure - %s', dbPath), 'Interpreter', 'none'); legend('Location', 'best');

    k = k + 1; ax(k) = subplot(nSub, 1, k); %#ok<NASGU>
    plot(t, ds.lFmag, 'b-', 'LineWidth', 1.3, 'DisplayName', 'Left |F|'); hold on;
    plot(t, ds.rFmag, '-', 'Color', [0.13 0.55 0.13], 'LineWidth', 1.3, 'DisplayName', 'Right |F|');
    grid on; ylabel('Force [N]'); legend('Location', 'best');

    k = k + 1; ax(k) = subplot(nSub, 1, k); %#ok<NASGU>
    hold on;
    for c = 1:5
        plot(t, ds.adcMv(:, c), 'Color', valveColors(c, :), 'LineWidth', 1.2, 'DisplayName', valveLabels{c});
    end
    grid on; ylabel('Valve ADC [mV]'); legend('Location', 'best');

    if ds.hasCmd
        k = k + 1; ax(k) = subplot(nSub, 1, k); %#ok<NASGU>
        hold on;
        for c = 1:5
            plot(t, ds.cmdPct(:, c), 'Color', valveColors(c, :), 'LineWidth', 1.2, 'DisplayName', sprintf('Cmd %s [%%]', valveLabels{c}));
        end
        grid on; ylabel('Valve Cmd [%]'); legend('Location', 'best');
    end

    if hasStepMotion
        k = k + 1; ax(k) = subplot(nSub, 1, k); %#ok<NASGU>
        plot(t, ds.stepX, 'r-', 'LineWidth', 1.2, 'DisplayName', 'X [mm]'); hold on;
        plot(t, ds.stepY, 'g-', 'LineWidth', 1.2, 'DisplayName', 'Y [mm]');
        plot(t, ds.stepZ, 'b-', 'LineWidth', 1.2, 'DisplayName', 'Z [mm]');
        grid on; ylabel('CNC [mm]'); legend('Location', 'best');
    end
    xlabel('Time [s]');
    if numel(ax) > 1, linkaxes(ax(ishghandle(ax)), 'x'); end
end

%% ------------------------------------------------------------------
function c = localFingerColor(fg)
    if string(fg) == "Left", c = [0.13 0.40 0.82]; else, c = [0.13 0.55 0.13]; end
end

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end

%% (KV / column helpers - unchanged, tolerant of table or cell fetch output)
function [keys, vals] = localExtractKV(tbl)
    if isempty(tbl), keys = strings(0,1); vals = strings(0,1); return; end
    if istable(tbl), keys = string(tbl.key); vals = string(tbl.value); else, keys = string(tbl(:,1)); vals = string(tbl(:,2)); end
end

function val = localGetStr(keys, vals, keyName, defaultVal)
    hit = find(keys == keyName, 1);
    if isempty(hit), val = string(defaultVal); else, val = vals(hit); end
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
