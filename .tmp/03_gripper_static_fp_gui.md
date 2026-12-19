# Plan 03: Gripper Static Force–Pressure GUI & MATLAB Analysis Script

## Objective
Create a standalone WPF GUI (`run_gripper_static_fp.bat` / `--gripper-static-fp`) without schedule or stepper controls for slow partial-close and slow open gripper ramps with live ESP32 haptic valve streaming, 2 PaXini sensor graphs, and SQLite logging; plus a dedicated MATLAB script (`plot_static_force_pressure_sqlite.m`) to evaluate force-to-valve tracking error and generate Experiment 1a Static Force–Pressure Relation outputs (Fig. 7 & Table III of `I01_paper_draft_v1.4.docx`).

## Verified Context
- **Git Pre-Flight**: Branch `main`, up to date with `origin/main` (ahead 0, behind 0). Only `bin/`/`obj/` artifacts are modified; `I01_paper_draft_v1.4.docx`, `gripper_schedule.json`, and 3 recording files are untracked.
- **CLI Entry**: `CONTROL_GUI_CS/ControlGui.Wpf/App.xaml.cs` parses CLI flags (`--gripper-schedule`, `--gripper-transition`, `--gripper-motion`, etc.) and launches standalone windows.
- **Reference GUI**: `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml` & `.xaml.cs` wire up:
  - Connections: `MotorWorker`, `SensorLink` (L & R), `Stm32HapticStreamer`, Ping ESP32 (`0x301`).
  - Hardware Setup: Servo ID, Scan ID, Ping, status.
  - Right column: `controls:TaxelMapView` (2 PaXini 52-taxel maps), `CanvasHapticMap` + 5 valve readouts + `TxtHapticWire`, `panels:HapticMappingPanel`, `panels:AdcPanel`.
- **Core Runner**: `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`:
  - `GripperTransitionConfig` (backward-compatible record; default `OpenPos = MotorConstants.GripperOpen`, `ClosePos = MotorConstants.GripperClose`, `Speed = 150`, `Accel = 20`, `SettleOpenSec = 1.5`, `HoldCloseSec = 3.0`, `ReleaseAtEnd = true`, `StreamHapticValves = true`, `ChamberTag = "Auto"`, `RepeatIndex = 1`).
  - `GripperPhase` enum (`Opening`, `SettleOpen`, `Closing`, `Holding`, `MovingOut`, `HoldAtTarget`, `Returning`, `Releasing`, `Done`, `Stopped`, `Error`).
  - `RunUntilReached(GripperPhase phase, int target, double timeoutSec, LoopCounters st, bool allowGripStall = false)`.
  - `SampleColumns` (`t_s`, `epoch_s`, `phase`, `phase_t_s`, `target_pos`, `servo_pos`, `servo_load_pct`, `servo_volt_v`, `step_x_mm`, `step_y_mm`, `step_z_mm`, `adc0_raw..adc4_raw`, `adc0_mv..adc4_mv`, `L_Fx_N..L_contact_taxels`, `R_Fx_N..R_contact_taxels`, `cmd_byte_a..e`, `cmd_force_a..e`, `cmd_pct_a..e`).
  - `experiment_meta` table written during DB initialization.
- **Reference MATLAB Script**: `CONTROL_GUI_CS/matlab/plot_gripper_transition_sqlite.m` (SQLite schema conventions).
- **Paper Draft (`I01_paper_draft_v1.4.docx`)** — Section III-A-2, III-C, IV-B:
  - Experiment 1a: Static Force–Pressure Relation.
  - Linear fit `P = a*F + b` on loading branch; report `a`, `b`, `R^2`, `Hysteresis (%FS)`, `Crosstalk (%)`.
  - Table III chamber-to-force mapping: `A: -Fx`, `B: Fz`, `C: +Fx`, `D: -Fy`, `E: +Fy`.
  - Fig. 7: `(a) Tangential chambers A, C, D, E`, `(b) Normal chamber B`; loading markers `mean ± SD`, unloading dotted curve.

## Allowed Files (Scope Lock) — Disjoint Sets

### P1: `claude-code` (Level 1 — `--model sonnet --effort high`)
1. `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs` (edit)
2. `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs` (new)
3. `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` (new)
4. `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml.cs` (new)
5. `CONTROL_GUI_CS/ControlGui.Wpf/App.xaml.cs` (edit)
6. `CONTROL_GUI_CS/run_gripper_static_fp.bat` (new)

### P2: `command-code` (Level 2 — `-m deepseek/deepseek-v4.1-flash --effort high --max-turns 30`)
1. `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m` (new)

### Approved Proposal Addition (Orchestrator)
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorConstants.cs` (edit, 1 line): Lower `GripperSpeedMin` from `100` to `1` so slow ramp speeds (`10–20 steps/s`) are not silently clamped up to `100 steps/s` by `MotorWorker.ServoMoveDirect`. Verified in `STM32_FIRMWARE/Core/Src/tue_usb_binary.c:1123-1135` and `STM32_FIRMWARE/Core/Src/tue_sts3215.c:944-959` that firmware forwards `speed` directly to STS3215 with no lower clamp (`1` avoids `0` which means unlimited speed on STS3215).

## Constraints
- **Zero Hallucination / Context-Only**: Use only verified types, APIs, columns, and paths. Do not invent APIs.
- **Anti-AI-Slop**: Flat, concise, idiomatic C# / XAML / MATLAB. No over-fragmented micro-helpers or unsolicited refactoring.
- **Minimal Diff**: Touch ONLY files listed in your Allowed Files set. Never edit `GripperTransitionWindow.*` or existing MATLAB scripts.
- **Git Protection**: Never run `git commit`, `git push`, `git reset --hard`, or `git clean -fd`.
- **Note for Windows `cmdc`**: Always invoke `cmdc.cmd` (not `cmdc.ps1`), and pass single-line prompts without embedded newlines so `.cmd` does not truncate arguments.

## Atomic Tasks

### [P1: claude-code] Level 1 (`--model sonnet --effort high`)
1. **Extend `GripperTransitionRunner.cs`**:
   - Add backward-compatible properties to `GripperTransitionConfig`:
     - `public int? OpenSpeed { get; init; } = null;` (falls back to `Speed`)
     - `public int? OpenAccel { get; init; } = null;` (falls back to `Accel`)
     - `public int? InitOpenSpeed { get; init; } = null;` (used for initial homing `Opening` before `SettleOpen`; falls back to `Speed`)
     - `public bool AllowGripStall { get; init; } = true;` (default `true` for legacy callers; `false` for slow partial-close ramp so `RunUntilReached` does not prematurely stop when `ServoPos` moves `< 1 step/sample` at 50 Hz)
     - `public double? MaxForceStopN { get; init; } = null;` (optional safety stop during `Closing`: if `max(L.FMag, R.FMag) >= MaxForceStopN` for 2 consecutive samples, hold current `ServoPos` before `Holding` and slow `Releasing`)
     - `public int Cycles { get; init; } = 1;` (repeats `Closing -> Holding -> Releasing -> SettleOpen` for `Math.Max(1, Cycles)` cycles; skip final `SettleOpen` after last cycle)
   - Compute separate `initOpenTimeout`, `closeTimeout`, and `openTimeout` using `Math.Abs(ClosePos - OpenPos) / Math.Max(1.0, speed) * 2.5 + 3.0` so very slow ramps (`10–20 steps/s`) never time out prematurely.
   - Persist `close_speed`, `open_speed`, `close_accel`, `open_accel`, `cycles`, `max_force_stop_n`, and `experiment_type` (`static_force_pressure` when `!_cfg.AllowGripStall || _cfg.OpenSpeed.HasValue`) in `experiment_meta`.
2. **Create `GripperStaticForceWindow.xaml` & `.xaml.cs`**:
   - Standalone window modeled on `GripperTransitionWindow`, with **NO Motion Schedule** and **NO Stepper UI/logic**.
   - Preserves:
     - Connections GroupBox (STM32, PaXini L, PaXini R, Refresh, Ping ESP32 `0x301`).
     - Hardware Setup GroupBox (Servo ID, Scan ID, Ping, status, plus manual `Go Open` / `Go Close` buttons for checking/calibrating the partial close position).
     - New **"Gripper Slow Ramp (Close & Open)"** GroupBox:
       - `Open pos` (default `55`)
       - `Partial close pos` (default `300`, clearly less than full close `420`)
       - `Close speed (steps/s)` (default `20`), `Close accel` (default `10`)
       - `Open speed (steps/s)` (default `20`), `Open accel` (default `10`)
       - `Settle open (s)` (default `1.5`), `Hold close (s)` (default `2.0`), `Cycles` (default `1`)
       - Optional `Max force stop (N)` checkbox + textbox (default `15.0`, unchecked by default)
     - `panels:HapticMappingPanel` (`PanelMapping`)
     - `Sampling & SQLite Logging` (Sample rate `50 Hz`, ADC CS, Vref `3300 mV`, Repeat `#`, Chamber `Auto / A_Tip / B_Mid / C_Base / D_Left / E_Right`, DB path auto-named `recordings\exp1a_static_fp_<Chamber>_rep<N>_<timestamp>.db`), Start/Stop, Run Status.
     - Right column: Live readings (Servo pos, Load %, L Fmag/Fz, R Fmag/Fz, Valve max mV), `controls:TaxelMapView` (2 PaXini graphs: Left & Right 52-taxel maps), Haptic Valve Position map (`CanvasHapticMap` + 5 chamber readouts + `TxtHapticWire`), and `panels:AdcPanel`.
     - Live ESP32 haptic streaming via `Stm32HapticStreamer` when idle and `GripperTransitionRunner` (`StreamHapticValves = true`) while running.
3. **Edit `App.xaml.cs` & create `CONTROL_GUI_CS/run_gripper_static_fp.bat`**:
   - Add `--gripper-static-fp` flag in `App.xaml.cs` launching `new GripperStaticForceWindow(() => null, () => null, () => null)`.
   - Create `CONTROL_GUI_CS/run_gripper_static_fp.bat`:
     ```bat
     @echo off
     cd /d "%~dp0ControlGui.Wpf"
     dotnet run -- --gripper-static-fp
     pause
     ```
4. **Create `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`**:
   - Unit tests verifying `GripperTransitionConfig` defaults/backward compatibility, separate close/open/init speeds, `AllowGripStall = false`, `Cycles`, and `MaxForceStopN`.
   - Self-verify with `dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj` and `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj`.

### [P2: command-code] Level 2 (`-m deepseek/deepseek-v4.1-flash --effort high --max-turns 30`)
1. **Create `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`**:
   - Supports no-arg interactive `uigetfile` (`MultiSelect: 'on'`, default dir `../ControlGui.Wpf/recordings`), explicit path/cell array, and optional name-value pairs (`'mv_offset'`, `'mv_to_kpa'`, `'finger'` `'auto'|'left'|'right'|'max'`, `'nbins'` default `20`).
   - Loads `experiment_meta` and `samples` (`t_s`, `phase`, `servo_pos`, `adc0_mv..adc4_mv`, `L_Fx_N..L_Fmag_N`, `R_Fx_N..R_Fmag_N`, `cmd_pct_a..e`, `cmd_force_a..e`). Check `pragma_table_info('samples')` for backward compatibility.
   - Maps chambers to force components per `I01_paper_draft_v1.4.docx` Table III: `A: -Fx`, `B: Fz`, `C: +Fx`, `D: -Fy`, `E: +Fy` (`Auto` selects chamber with largest ADC span).
   - Splits **Loading (`phase == 'Closing'`)** and **Unloading (`phase == 'Releasing'`)** branches.
   - **Figure 1 (Time-Domain Tracking & Error)** for single file (or first file):
     - Subplot 1: Sensed force (N) & Servo position vs time with phase shading (`Closing` / `Holding` / `Releasing`).
     - Subplot 2: Normalized (`0–100%`) Valve command (`cmd_pct`) & Sensed force vs Measured Valve ADC feedback (`adc_mv` normalized to min..max span).
     - Subplot 3: Tracking error (`Measured % - Commanded %`) vs time with RMSE (%), MAE (%), Pearson `r`, and cross-correlation lag (ms).
   - **Figure 2 (Static Force–Pressure Relation — Paper Fig. 7 style)**:
     - If both tangential (`A,C,D,E`) and normal (`B`) chambers are present: 2 subplots `(a) Tangential chambers` and `(b) Normal chamber B`; otherwise single-panel plot for the loaded chamber(s).
     - Loading branch: binned `mean ± SD` markers (pooled across repeats if multiple files) + linear fit `P = a*F + b` over active linear range (above dead zone, below saturation).
     - Unloading branch: dotted curve showing hysteresis.
   - **Console Table III Output**: prints `Chamber | Force | a (unit/N) | b (unit) | R^2 | Hysteresis (%FS) | Crosstalk (%) | Tracking RMSE (%)`.
   - Self-verify with MATLAB `checkcode('c:/Users/nguye/OneDrive/Desktop/Control/CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m', '-string')` (0 parse errors).

## Verification Checklist
- `git status --short` confirms ONLY Allowed Files (+ build outputs) were added/modified.
- `dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj` exits `0`.
- `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj` exits `0` with all tests passing.
- `matlab -batch "disp(checkcode('c:/Users/nguye/OneDrive/Desktop/Control/CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m', '-string'))"` exits `0` with no syntax/parse errors.
