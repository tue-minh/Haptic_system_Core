# Plan 04: Staircase Hold Mode (Experiment 1a) & MATLAB Tracking/Crosstalk Fix

## Objective
1. Add **Staircase Hold (Static 1a)** mode (step-by-step close & open with per-step settle + hold) and smart settled-exit (eliminating the 24s timeout hang when the servo stops at object resistance or mechanical limits) to `GripperTransitionRunner` and `GripperStaticForceWindow`, plus `Use Cur` helper buttons next to `Open pos` and `Partial close pos`.
2. Fix `Tracking Error` normalization and `Crosstalk (%)` baseline subtraction in `plot_static_force_pressure_sqlite.m`, and add automatic staircase step-level averaging (`target_pos` grouping, discarding `step_settle_sec`) matching Experiment 1a in `I01_paper_draft_v1.4.docx`.

## Verified Context
- **Git Pre-Flight**: Branch `main`, `0  0` vs `origin/main` (up to date). Plan 03 changes are present in working tree (uncommitted).
- **Existing Files**:
  - `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`: `GripperTransitionConfig`, `RunUntilReached`, `MoveTimeoutSec`, `experiment_meta` writer.
  - `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` & `.xaml.cs`: standalone slow-ramp GUI (`--gripper-static-fp`).
  - `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`: 7 tests from Plan 03 (`37/37` total passing).
  - `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`: currently normalizes `adcNorm` to span (`0..100%`) while leaving `cmd` as `%FS` (causing fake `48.48%` RMSE at `2.2 N` where `Pearson r = 0.987`!), and computes `Crosstalk (%)` using raw `adc` spans without subtracting the `~450 mV` idle baseline.
- **Observed Data Issue (`exp1a_static_fp_Auto_rep1_20261219_132924.db`)**:
  - `Closing` stalled at `pos ~235` (`2.2 N`) for `t = 4.5..28 s` until `closeTimeout`.
  - `Releasing` stopped at `pos ~65` (outside `±6` of `OpenPos = 55`) until `openTimeout`.
  - `Tracking RMSE = 48.48%` (artifact of comparing `adcNorm` `% span` vs raw `cmdPct` `%FS`); actual `Pearson r = 0.987`, `xcorr lag = 120 ms`.
  - `Crosstalk = 91.41%` (artifact of unsubtracted zero-pressure baseline + idle noise spikes).

## Allowed Files (Scope Lock) — Disjoint Sets

### P1: `claude-code` (Level 1 — `--model sonnet --effort high`)
1. `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs` (edit)
2. `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs` (edit)
3. `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` (edit)
4. `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml.cs` (edit)

### P2: `command-code` (Level 2 — `cmdc.cmd -m deepseek/deepseek-v4.1-flash --effort high --yolo -t --skip-onboarding --max-turns 30 --verbose`)
1. `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m` (edit)

## Constraints
- **Zero Hallucination / Context-Only**: Use only verified types, APIs, columns, and paths.
- **Anti-AI-Slop**: Flat, concise, idiomatic C# / XAML / MATLAB.
- **Minimal Diff**: Touch ONLY files listed in your Allowed Files set.
- **Git Protection**: Never run `git commit`, `git push`, `git reset --hard`, or `git clean -fd`.
- **Windows `cmdc` Note**: Always invoke `cmdc.cmd`, single-line prompt without embedded newlines or shell metacharacters (`|`, `%`, `^`).

## Atomic Tasks

### [P1: claude-code] Level 1 (`--model sonnet --effort high`, resume session `a9335463-6b1b-4f35-9306-503ae37ca5db` if helpful)
1. **`GripperTransitionRunner.cs`**:
   - Add backward-compatible properties to `GripperTransitionConfig`:
     - `public bool UseStaircase { get; init; } = false;`
     - `public int StaircaseSteps { get; init; } = 8;` (clamped `>= 2`)
     - `public double StepHoldSec { get; init; } = 2.5;` (hold duration per step after reaching/settling)
     - `public double StepSettleSec { get; init; } = 1.0;` (metadata hint for MATLAB steady-state window)
   - Add helper `public static int[] BuildStaircaseTargets(int openPos, int closePos, int steps)` returning `steps + 1` evenly spaced integer positions from `openPos` to `closePos` (`targets[0] == openPos`, `targets[steps] == closePos`).
   - Add smart settled-stop parameter to `RunUntilReached`: `bool stopWhenSettled = false`.
     - Track `lastMovedPos = _lastServoPos` and `lastMovedTime = 0.0`. Whenever `Math.Abs(s.ServoPos - lastMovedPos) >= 2`, update `lastMovedPos = s.ServoPos; lastMovedTime = elapsed;`.
     - When `stopWhenSettled && elapsed >= 1.0 && (elapsed - lastMovedTime) >= 1.5`, exit cleanly! (Prevents 24s timeout hangs when the gripper stops at object resistance or mechanical end-stop, while never breaking slow ramps `>= 1.4 steps/s`.)
   - In non-schedule branch, when `_cfg.UseStaircase` is `true`:
     - Home to `OpenPos` (`Opening`, `InitOpenSpeed`, `stopWhenSettled: true`) -> `SettleOpen` (`SettleOpenSec`).
     - For each cycle (`1..Math.Max(1, Cycles)`):
       - **Loading (`Closing`)**: `reachedIdx = 0`; iterate `k = 1..steps` (`target = targets[k]`): `ServoMoveDirect(target, _cfg.Speed, _cfg.Accel)` -> `forceStop = RunUntilReached(GripperPhase.Closing, target, stepTimeout, st, allowGripStall: false, maxForceStopN: _cfg.MaxForceStopN, stopWhenSettled: true)` -> `reachedIdx = k` -> hold with `RunTimedPhase(GripperPhase.Closing, forceStop ? _lastServoPos : target, _cfg.StepHoldSec, st)` (if `forceStop`, command hold at `_lastServoPos` first and break loading loop early so unloading starts cleanly from `reachedIdx`).
       - Optional brief `Holding` (`HoldCloseSec` if `> 0`) at peak target.
       - **Unloading (`Releasing`)**: iterate `k = Math.Max(0, reachedIdx - 1)` down to `0` (`target = targets[k]`): `ServoMoveDirect(target, openSpeed, openAccel)` -> `RunUntilReached(GripperPhase.Releasing, target, stepTimeout, st, allowGripStall: false, stopWhenSettled: true)` -> `RunTimedPhase(GripperPhase.Releasing, target, _cfg.StepHoldSec, st)`.
       - If not last cycle and `SettleOpenSec > 0`: `RunTimedPhase(GripperPhase.SettleOpen, _cfg.OpenPos, _cfg.SettleOpenSec, st)`.
   - Also pass `stopWhenSettled: true` for continuous-mode `Opening`, `Closing` (when `!AllowGripStall`), and `Releasing` so continuous slow ramps no longer hang for 24s at the end either!
   - Persist in `experiment_meta`:
     - `["ramp_mode"] = _cfg.UseStaircase ? "staircase" : "continuous"`
     - `["staircase_steps"] = Math.Max(2, _cfg.StaircaseSteps).ToString(CultureInfo.InvariantCulture)`
     - `["step_hold_sec"] = _cfg.StepHoldSec.ToString(CultureInfo.InvariantCulture)`
     - `["step_settle_sec"] = _cfg.StepSettleSec.ToString(CultureInfo.InvariantCulture)`
2. **`GripperStaticForceWindow.xaml` & `.xaml.cs`**:
   - Add Mode selector (`ComboBox` `CboRampMode`): `"Staircase Hold (Static 1a)"` (default selected, Tag `"staircase"`) and `"Continuous Slow Ramp"` (Tag `"continuous"`).
   - Add staircase inputs (enabled when `staircase` selected): `Steps` (`TxtStairSteps`, default `8`), `Hold/step (s)` (`TxtStepHoldSec`, default `2.5`), `Settle/step (s)` (`TxtStepSettleSec`, default `1.0`).
   - Add compact `"Use Cur"` buttons next to `Open pos` and `Partial close pos` copying live `ServoPos` into `TxtOpenPos` / `TxtClosePos`.
   - Update defaults to `Close speed = 40`, `Open speed = 40`, `Close accel = 15`, `Open accel = 15`.
   - Pass `UseStaircase`, `StaircaseSteps`, `StepHoldSec`, `StepSettleSec` into `GripperTransitionConfig`.
3. **`GripperStaticFpRunnerTests.cs`**:
   - Add unit tests for `BuildStaircaseTargets`, `UseStaircase` defaults, and staircase config fields.
   - Self-verify with `dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj --no-restore` and `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj --no-build`.

### [P2: command-code] Level 2 (`cmdc.cmd -m deepseek/deepseek-v4.1-flash --effort high --yolo -t --skip-onboarding --max-turns 30 --verbose`)
1. **`CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`**:
   - Load `target_pos` column from `samples` (via `pragma_table_info('samples')`) and optional `experiment_meta` keys: `ramp_mode`, `staircase_steps`, `step_hold_sec`, `step_settle_sec`.
   - **Fix Tracking Error normalization** (both `localPlotTimeDomain` and `localAnalyzeStatic`):
     - Compute baseline `adcBase` from `SettleOpen` (or samples with `forceSensed <= 0.05` if no `SettleOpen`; fallback `prctile(adc(active), 2)` — use pure base MATLAB sorting/indexing instead of toolbox `prctile`!).
     - Compute `adcPeak` from top samples (e.g. 99th percentile via sorted array / `max`).
     - Normalize `adcNorm = max(-20, min(120, (adc - adcBase) / max(1e-6, adcPeak - adcBase) * 100))`.
     - Normalize `cmdNorm = localNormToMax(cmd, active)` (`0..100%` of the run's peak command) so `err = adcNorm - cmdNorm` compares on the SAME `0..100%` scale! Show peak `cmdMax` `%FS` and `fMax` `N` in Subplot 2 legend/title.
   - **Fix `Crosstalk (%)`** in `localAnalyzeStatic`:
     - Compute each channel's idle baseline `base_k = median(adc_k(baseMask))` using `SettleOpen` (or `forceSensed <= 0.05`).
     - Compute high-load steady value during `Holding` (or top 20% of `forceSensed` in `Closing`): `delta_k = max(0, median(adc_k(hiMask)) - base_k)`.
     - `crosstalk = max(delta_others) / delta_target * 100` (if `delta_target > 1e-6`, else `NaN`).
   - **Add Staircase Step Averaging** in `localAnalyzeStatic`:
     - When `ds.meta.ramp_mode == "staircase"` and `target_pos` exists: for `Closing` and `Releasing` separately, split into contiguous constant-`target_pos` segments; discard samples with `(t_s - t_seg_start) < stepSettleSec` (default `1.0 s`, keeping at least the last 30% of the segment if shorter); compute `(mean(F), mean(P))` per segment and pool step means across cycles/repeats into `loadF`/`loadP` and `unloadF`/`unloadP`.
     - When `ramp_mode ~= "staircase"` (continuous mode), keep binning, and trim flat timeout tails where `|dServoPos| == 0` for `> 2 s` at the end of `Closing`/`Releasing`.
   - Self-verify with MATLAB `checkcode` AND run on `exp1a_static_fp_Auto_rep1_20261219_132924.db` (`DefaultFigureVisible`, `'off'`), verifying exit code `0` and realistic `Tracking RMSE (%)` and `Crosstalk (%)`.

## Verification Checklist
- `git status --short` confirms ONLY Allowed Files (+ build outputs) were touched.
- `dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj --no-restore` exits `0`.
- `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj --no-build` exits `0`.
- MATLAB `checkcode` and live batch run on `exp1a_static_fp_Auto_rep1_20261219_132924.db` exit `0`.
