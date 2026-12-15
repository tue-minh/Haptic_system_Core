# Plan 02: Gripper Schedule GUI v2 — ESP32/STM32 Slave Feedback, Taxel+Valve Map, ADC Level Bars & Force-Controlled Gripping

## Objective
Upgrade `GripperTransitionWindow` and `GripperTransitionRunner` (`run_gripper_schedule.bat`) to add:
1. ESP32 CAN 0x301 ping & `HapticMappingPanel` + STM32 SPI slave ADC feedback (`AdcPanel`).
2. Combined PaXini Left/Right `TaxelMapView` + 2D SuP/Ring Haptic Valve Position map (`CanvasHapticMap` + 5-chamber readouts).
3. Replace the ADC waveform plot with live `AdcPanel` level bars (`UpdateLive(...)` during active runs, `Update(ms)` when idle).
4. Add force-controlled gripping (`ScheduleGripperAction.GripToForce`) with speed/accel limits that holds the gripper position once target force `GripperTargetForceN` is reached.

## Verified Context
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`: `ScheduleGripperAction`, `ScheduleStepperDir`, `GripperScheduleStep`, `RunCustomSchedule()`, `SamplePhase()`, `RunUntilReached()`.
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorConstants.cs`: `GripperPosMin=55`, `GripperPosMax=420`, `GripperSpeedMin=100`, `GripperSpeedMax=3000`, `GripperAccelMin=10`, `GripperAccelMax=200`.
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorWorker.cs`: `PingHaptic(0x5A)`, `SetHapticMapping(...)`, `ReadHapticMapping()`, `ConfigureSpiAdc(...)`, `ReadSpiAdc()`, `ServoMoveDirect(...)`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Panels/AdcPanel.xaml` & `.xaml.cs`: `_raw`, `_mv`, `_bars`, `TxtStatus`, `TxtFooter`, `BtnApply`, `BtnRead`, `ApplyRequested`, `ReadRequested`, `Update(MotorSnapshot?)`, `Clear()`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Panels/HapticMappingPanel.xaml` & `.xaml.cs`: `CurrentConfig`, `ApplyRequested`, `ReadRequested`, `UpdateFromMotor(MotorSnapshot?)`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Controls/TaxelMapView.xaml` & `.xaml.cs`: `Update(SensorReading? left, SensorReading? right)`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/SupRingControlWindow.xaml` & `.xaml.cs`: `BtnPingEsp32`, `TxtPingResult`, `DrawSupPad` 5-chamber geometry (`A`, `B`, `C`, `D`, `E`), `PanelValveFeedback`, `TxtWireFrame`.
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml` & `.xaml.cs`: `ScheduleStepVm`, `ScheduleSteps`, `ApplyPreset()`, `TryParseConfig()`, `OnUiTick()`.
- `CONTROL_GUI_CS/ControlGui.Tests/CoreTests.cs`: `TestGripperScheduleMockRun()`.

## Allowed Files (Scope Lock)
- **Task 1 [P1: claude-code Level 1 (`--model sonnet --effort high`)]**:
  - `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`
- **Task 2 [P2: command-code Level 2 (`deepseek/deepseek-v4.1-flash --effort high`)]**:
  - `CONTROL_GUI_CS/ControlGui.Wpf/Panels/AdcPanel.xaml.cs`
- **Task 3 [P1: claude-code Level 1 (`--model sonnet --effort high`)]** (after Tasks 1 & 2):
  - `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml`
  - `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperTransitionWindow.xaml.cs`
- **Task 4 [P2: command-code Level 2 (`deepseek/deepseek-v4.1-flash --effort high`)]** (after Task 1):
  - `CONTROL_GUI_CS/ControlGui.Tests/CoreTests.cs`
- **Step 4 [P2: command-code Level 1 (`reflection/beam-contributor:free`)]**:
  - `.tmp/02_edited_gripper_schedule_v2.md`

## Constraints
- Zero hallucination: strictly use verified APIs, types, and symbols.
- Anti-AI-slop: flat, minimal, idiomatic code. Do not modify `SupRingControlWindow`, `TaxelMapView`, or `HapticMappingPanel`.
- Preserve `samples.phase` (`GripperPhase` enum strings) and SQLite schema compatibility for MATLAB.
- Never run `git commit`, `git push`, `git reset --hard`, or `git clean -fd`. Never delete `.tmp/`.

## Atomic Tasks
- [ ] **Task 1 [P1: claude-code Level 1]**: Add `ScheduleGripperAction.GripToForce`, `GripperScheduleStep.GripperTargetForceN`, and `RunGripToForce()` in `GripperTransitionRunner.cs`.
- [ ] **Task 2 [P2: command-code Level 2]**: Add `UpdateLive(ushort[]? rawChannels, double vrefMv, double rateHz, long sampleCount, long readErrors)` to `AdcPanel.xaml.cs`.
- [ ] **Task 3 [P1: claude-code Level 1]**: Add ESP32 Ping + `HapticMappingPanel`, `GripToForce` UI & `"force_grip"` preset, combined `TaxelMapView` + `CanvasHapticMap` + 5-chamber readouts, and `AdcPanel` level bars to `GripperTransitionWindow.xaml/.xaml.cs`.
- [ ] **Task 4 [P2: command-code Level 2]**: Add `TestGripperScheduleForceGripMockRun()` to `CoreTests.cs`.

## Verification Checklist
1. `dotnet build CONTROL_GUI_CS/ControlGui.sln` -> exits 0, 0 warnings, 0 errors.
2. `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj` -> all 30 tests pass (`Failed: 0`).
3. `git status --short` & `git diff --stat` -> only Allowed Files modified.
