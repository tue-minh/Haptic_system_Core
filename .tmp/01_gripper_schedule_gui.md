# Plan 01: Unify Gripper Motion & Transition GUIs into Dynamic Schedule GUI

## Objective
Unify `CONTROL_GUI_CS/run_gripper_motion.bat` and `CONTROL_GUI_CS/run_gripper_transition.bat` into `CONTROL_GUI_CS/run_gripper_schedule.bat` and replace the fixed post-close motion dropdown in `GripperTransitionWindow` / `GripperTransitionRunner` with a dynamic `+`-button motion schedule (`DelayStartSec` -> `GripperAction` -> `StepperDir` + `Distance/Vel/Accel` -> `DelayEndSec`) with Preset loading and Save/Load JSON, while preserving connections, live plotting, and SQLite/MATLAB compatibility.

## Verified Context
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`:
  - Enums/Types: `GripperPhase` (`Opening`, `SettleOpen`, `Closing`, `Holding`, `MovingOut`, `HoldAtTarget`, `Returning`, `Releasing`, `Done`, `Stopped`, `Error`), `GripperMotionMode`, `GripperTransitionConfig`, `GripperTransitionSample`, `GripperTransitionOnsets`, `GripperTransitionStatus`, `GripperTransitionRunner`.
  - Methods: `ExperimentLoop()`, `RunPostCloseExcursion()`, `IssueStepperMove()`, `RunUntilStepperIdle()`, `RunTimedPhase()`, `RunUntilReached()`, `SamplePhase()`, `Sample()`, `PublishStatus()`, `InitDatabase()`, `WriteSummaryToDb()`.
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorConstants.cs`:
  - `GripperOpen = 55`, `GripperClose = 420`, `GripperPosMin = 55`, `GripperPosMax = 420`, `GripperSpeedMin = 100`, `GripperSpeedMax = 3000`, `GripperAccelMin = 10`, `GripperAccelMax = 200`, `DefaultServoId = 1`.
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorWorker.cs`:
  - `StepGetPosDirect()`, `StepGetStatusDirect()`, `StepEnableDirect(bool)`, `StepMoveXYDirect(double xMm, double yMm, ushort feedMmS, ushort accelMmS2)`, `StepMoveZDirect(double zMm, ushort feedMmS, ushort accelMmS2)`, `StepStopDirect()`, `ServoMoveDirect(int pos, int speed, int accel, byte? sid)`, `ServoFeedbackDirect()`, `ReadSpiAdcChannelsDirect()`, `ConfigureSpiAdcDirect()`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml` & `.xaml.cs`:
  - Connections (`CboMotorPort`, `CboLeftPort`, `CboRightPort`), Servo ID/Scan/Ping, Live readings, `CanvasForce`, `CanvasValve`, SQLite DB path + Chamber/Repeat, `Start/Stop`.
- `CONTROL_GUI_CS/ControlGui.Wpf/App.xaml.cs`:
  - Parses `--gripper-transition` and `--gripper-motion` (add `--gripper-schedule`).
- `CONTROL_GUI_CS/ControlGui.Tests/CoreTests.cs`:
  - `TestGripperTransitionMockRun`, `TestGripperMotionZAndXMockRun`.
- `CONTROL_GUI_CS/matlab/plot_gripper_transition_sqlite.m`:
  - Line 224 filters `samples.phase` on `"Closing"`, `"Holding"`, `"MovingOut"`, `"HoldAtTarget"`, `"Returning"`. Keep `samples.phase` values strictly matching `GripperPhase` enum names!

## Allowed Files (Scope Lock)
### Task 1 [P1: claude-code, Level 1 (`--model sonnet --effort high`)]
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`

### Task 2 [P1/P2 (failover): claude-code, Level 1 (`--model sonnet --effort high`)]
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml`
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml.cs`
- `CONTROL_GUI_CS/ControlGui.Wpf/App.xaml.cs`
- `CONTROL_GUI_CS/run_gripper_schedule.bat` (create)
- `CONTROL_GUI_CS/run_gripper_motion.bat` (delete)
- `CONTROL_GUI_CS/run_gripper_transition.bat` (delete)

### Task 3 [P2 (failover): claude-code, Level 1 (`--model sonnet --effort high`)]
- `CONTROL_GUI_CS/ControlGui.Tests/CoreTests.cs`

### Orchestrator & Changelog
- `.tmp/01_gripper_schedule_gui.md`
- `.tmp/01_edited_gripper_schedule_gui.md`

## Constraints
- Zero hallucination: use only verified symbols, types, and APIs.
- Anti-AI-slop: flat, minimal, idiomatic code; no over-abstraction or unnecessary helper chains.
- Preserve SQLite schema (`samples`, `experiment_meta`, `transition_summary`) and `GripperPhase` strings in `samples.phase` for MATLAB compatibility.
- Preserve legacy `GripperTransitionConfig` properties & legacy `ExperimentLoop` branch when `Schedule` is null or empty so existing tests (`TestGripperTransitionMockRun`, `TestGripperMotionZAndXMockRun`) continue passing untouched.
- Never run `git commit`, `git push`, `git reset --hard`, or `git clean -fd`. Never delete `.tmp/`.

## Atomic Tasks
- [ ] **Task 1 [P1: claude-code Level 1]**: Add `ScheduleGripperAction`, `ScheduleStepperDir`, `GripperScheduleStep`, `GripperTransitionConfig.Schedule`, `HasStepperMotion()`, schedule execution loop in `ExperimentLoop()`, and `schedule_mode`/`schedule_json` in `InitDatabase()` inside `GripperTransitionRunner.cs`.
- [ ] **Task 2 [P1/P2 failover: claude-code Level 1]**: Redesign `GripperTransitionWindow.xaml` & `.xaml.cs` with dynamic `+ Add Step` scheduler (`ObservableCollection<ScheduleStepVm>`, Up/Down/Delete, Preset loader, Save/Load JSON, per-step `DelayStartSec`, `GripperAction`/`Pos`/`Speed`/`Accel`, `StepperDir`/`Distance`/`Vel`/`Accel`, `DelayEndSec`); update `App.xaml.cs` for `--gripper-schedule`; replace `run_gripper_motion.bat` and `run_gripper_transition.bat` with `run_gripper_schedule.bat`.
- [ ] **Task 3 [P2 failover: claude-code Level 1]**: Add `TestGripperScheduleMockRun` to `CONTROL_GUI_CS/ControlGui.Tests/CoreTests.cs`.

## Verification Checklist
1. `dotnet build CONTROL_GUI_CS/ControlGui.sln` -> exits 0, 0 errors.
2. `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj` -> all tests pass (including `TestGripperTransitionMockRun`, `TestGripperMotionZAndXMockRun`, `TestGripperScheduleMockRun`).
3. `git status --short` & `git diff --stat` -> only Allowed Files modified/created/deleted.
