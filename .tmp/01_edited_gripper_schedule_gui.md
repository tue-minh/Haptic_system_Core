# Changelog: Unify Gripper Motion & Transition GUIs into Dynamic Schedule GUI

## 1. Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên

- **P1 (claude-code, Level 1)**: Thêm `ScheduleGripperAction`, `ScheduleStepperDir`, `GripperScheduleStep`, `GripperTransitionConfig.Schedule`, `HasStepperMotion()`, vòng lặp `RunCustomSchedule()` trong `ExperimentLoop()`, và `schedule_mode`/`schedule_json` trong `InitDatabase()` (`GripperTransitionRunner.cs`).
- **P1/P2 failover (claude-code, Level 1)**: Thiết kế lại `GripperTransitionWindow.xaml`/`.xaml.cs` với bộ lập lịch động (`+ Add Step`, Up/Down/Delete, Preset loader, Save/Load JSON, per-step `DelayStartSec`, `GripperAction`/`Pos`/`Speed`/`Accel`, `StepperDir`/`Distance`/`Vel`/`Accel`, `DelayEndSec`); cập nhật `App.xaml.cs` cho `--gripper-schedule`; thay `run_gripper_motion.bat` + `run_gripper_transition.bat` bằng `run_gripper_schedule.bat`.
- **Ghi nhận**: failover tạm thời khi cmdc 403; command-code 1.96.2 dùng cho changelog.

## 2. Danh sách file & hàm đã sửa/thêm/xóa

- **GripperTransitionRunner.cs**: thêm enum `ScheduleGripperAction`, `ScheduleStepperDir`, record `GripperScheduleStep`, property `Schedule` trong `GripperTransitionConfig`, method `HasStepperMotion()`, `RunCustomSchedule()`, `RunScheduleStepperMove()`, branch `schedule_mode`/`schedule_json` trong `InitDatabase()`.
- **GripperTransitionWindow.xaml**: redesign UI scheduler (Motion Schedule group, step cards, preset bar, Save/Load JSON).
- **GripperTransitionWindow.xaml.cs**: thêm `ScheduleStepVm`, `ApplyPreset()`, `ReplaceSchedule()`, `OnAddStepClick`, `OnMoveStepUpClick`, `OnMoveStepDownClick`, `OnDeleteStepClick`, `OnSaveScheduleClick`, `OnLoadScheduleClick`, `OnClearScheduleClick`, `OnLoadPresetClick`, `TryBuildSteps()`, `ScheduleSteps` collection.
- **App.xaml.cs**: parse `--gripper-schedule` (cùng nhóm với `--gripper-transition`/`--gripper-motion`).
- **CoreTests.cs**: thêm `TestGripperScheduleMockRun`.
- **run_gripper_schedule.bat**: tạo mới.
- **Xóa**: `run_gripper_motion.bat`, `run_gripper_transition.bat`.

## 3. Lệnh kiểm tra & kết quả thực tế

- `dotnet build CONTROL_GUI_CS/ControlGui.sln`: **0 Warning(s), 0 Error(s)**.
- `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj`: **Passed 29/29, Failed 0, Skipped 0** (bao gồm `TestGripperTransitionMockRun`, `TestGripperMotionZAndXMockRun`, `TestGripperScheduleMockRun`).

## 4. Đề xuất / lưu ý / bước tiếp theo

- Chạy thử `run_gripper_schedule.bat` với phần cứng thật (STM32 + hai PaXini) để kiểm tra end-to-end scheduler, live plotting và SQLite/MATLAB compatibility.