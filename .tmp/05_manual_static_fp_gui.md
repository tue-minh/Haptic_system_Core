# Plan 05: Manual Hand-Applied Static Force–Pressure GUI & Synchronized MATLAB Analysis

## Objective
Remove gripper servo motion/control from `GripperStaticForceWindow` (`run_gripper_static_fp.bat`) so the user applies force manually directly on the PaXini sensor(s) and clicks **Start Recording** / **Stop Recording**, while synchronizing `GripperTransitionRunner.cs` (`ManualSensorOnly` mode) with `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m` (infer direction/chamber from `chamber_tag` or filename, auto-split Loading vs Unloading from smoothed `dF/dt`, bin across the full force range into milestones with Mean ± SD, linear fit, hysteresis, crosstalk, and Fig. 7 + Table III).

## Verified Context
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`: `GripperPhase`, `GripperTransitionConfig`, `ExperimentType`, `ExperimentLoop()`, `Sample()`, `InitDatabase()`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` & `.xaml.cs`: Connections, `Hardware Setup (Gripper)`, `Gripper Slow Ramp (Close & Open)`, `HapticMappingPanel`, `Sampling & SQLite Logging`, `Start`/`Stop`, `Run Status`, Right Column (`Live readings`, `TaxelMapView`, `CanvasHapticMap`, `PanelValveReadouts`, `TxtHapticWire`, `AdcPanel`).
- `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`: `localParseArgs`, `localLoadDb`, `localChamberIndex`, `localForceForChamber`, `localPlotTimeDomain`, `localAnalyzeStatic`, `localBinnedPF`, `localFitStatic`, `localHysteresis`, `localPlotStaticFig`, `localPrintTableIII`.
- `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`.

## Allowed Files (Scope Lock)
- **Task 1 [P1: claude-code Level 1 (`--model sonnet --effort high`)]**:
  - `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`
- **Task 2 [P1: claude-code Level 1 (`--model sonnet --effort high`)]** (after Task 1):
  - `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml`
  - `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml.cs`
- **Task 3 [P2: command-code Level 2 (`deepseek/deepseek-v4.1-flash --effort high`)]** (parallel with Task 1):
  - `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`
- **Task 4 [P2: command-code Level 2 (`deepseek/deepseek-v4.1-flash --effort high`)]** (after Task 1, parallel with Task 2):
  - `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`
- **Step 4 [P2: command-code Level 1 (`reflection/beam-contributor:free`)]**:
  - `.tmp/05_edited_manual_static_fp_gui.md`
- **Orchestrator**:
  - `.tmp/05_manual_static_fp_gui.md`

## Constraints
- Zero hallucination: use only verified APIs, types, and symbols.
- Anti-AI-slop: flat, minimal, idiomatic code. Do not modify `GripperTransitionWindow` or other windows.
- Preserve backward compatibility for older servo/staircase SQLite databases in both `GripperTransitionRunner.cs` and `plot_static_force_pressure_sqlite.m`.
- Never run `git commit`, `git push`, `git reset --hard`, or `git clean -fd`. Never delete `.tmp/`.

## Atomic Tasks
- [ ] **Task 1 [P1: claude-code Level 1]**: Add `GripperPhase.Manual`, `GripperTransitionConfig.ManualSensorOnly`, `ExperimentType == "static_fp_manual"`, skip servo check/polling in `ExperimentLoop()` & `Sample()`, treat Stop as normal completion, and write `ramp_mode = "manual"` in `InitDatabase()`.
- [ ] **Task 2 [P1: claude-code Level 1]**: Remove servo controls from `GripperStaticForceWindow.xaml/.xaml.cs`, set `ManualSensorOnly = true`, rename buttons to `Start Recording` / `Stop Recording`, keep all live visualizations and ESP32/STM32/PaXini connections.
- [ ] **Task 3 [P2: command-code Level 2]**: Update `plot_static_force_pressure_sqlite.m` with filename-based chamber inference (`-fx`, `fz`, `+fx`, `-fy`, `+fy`, etc.), `localIsManualDataset`, `localSplitManualLoadUnload` (smoothed `dF/dt` with deadband preserving holds), manual time-domain plot, and default `nbins = 15`.
- [ ] **Task 4 [P2: command-code Level 2]**: Add `ManualSensorOnlyRunsWithoutServoAndCompletesOnStop()` to `GripperStaticFpRunnerTests.cs`.

## Verification Checklist
1. `dotnet build CONTROL_GUI_CS/ControlGui.sln` -> 0 warnings, 0 errors.
2. `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj` -> all tests pass.
3. `matlab -batch` on legacy servo DB (`exp1a_static_fp_Auto_rep1_20261219_132924.db`) AND a synthetic manual DB (`manual_minus_fx.db` with `experiment_type = 'static_fp_manual'`, `phase = 'Manual'`) -> exits 0 with non-empty Table III and Loading/Unloading curves.
4. `git status --short` & `git diff --stat` -> only Allowed Files modified.
