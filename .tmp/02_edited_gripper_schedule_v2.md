# Changelog — Gripper Schedule GUI v2

## 1. Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên

- **P1 (claude-code)**: `GripperTransitionRunner.cs` — thêm `ScheduleGripperAction.GripToForce`, `GripperScheduleStep.GripperTargetForceN`, `RunGripToForce()` (đóng gắp đến lực mục tiêu rồi giữ vị trí servo). `GripperTransitionWindow.xaml`/`.xaml.cs` — thêm ESP32 Ping + `HapticMappingPanel`, UI `GripToForce` & preset `"force_grip"`, gộp `TaxelMapView` + `CanvasHapticMap` + 5-chamber readouts, level bars `AdcPanel`.
- **P2 (command-code)**: `AdcPanel.xaml.cs` — thêm `UpdateLive(rawChannels, vrefMv, rateHz, sampleCount, readErrors)` cho level bars live. `CoreTests.cs` — thêm `TestGripperScheduleForceGripMockRun()`. Changelog này.

## 2. Danh sách file & hàm đã sửa/thêm

- `GripperTransitionRunner.cs`: `ScheduleGripperAction.GripToForce`, `GripperScheduleStep.GripperTargetForceN`, `RunGripToForce()`, `RunCustomSchedule()` (nhánh `GripToForce`).
- `AdcPanel.xaml.cs`: `UpdateLive(ushort[]?, double, double, long, long)`.
- `GripperTransitionWindow.xaml`: ESP32 Ping, `HapticMappingPanel`, `GripToForce` UI & preset `"force_grip"`, `TaxelMapView` + `CanvasHapticMap` + 5-chamber readouts, `AdcPanel`.
- `GripperTransitionWindow.xaml.cs`: `ApplyPreset("force_grip")`, `UpdateRightColumn()` (gọi `PanelAdc.UpdateLive`/`Update`/`Clear`), `ScheduleStepVm` visibility `ForceTargetVisibility`/`CustomPosVisibility`.
- `CoreTests.cs`: `TestGripperScheduleForceGripMockRun()` (case reached + not-reached).

## 3. Lệnh kiểm tra & kết quả thực tế

- `dotnet build CONTROL_GUI_CS/ControlGui.sln`: 0 Warning(s), 0 Error(s).
- `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj`: Passed 30/30, Failed 0, Skipped 0.
- Ghi chú: lần chạy test đầu có 1 race thoáng qua ở `TestGripperTransitionMockRun`; chạy lại pass 30/30.

## 4. Đề xuất / lưu ý / bước tiếp theo

- Chạy thử `run_gripper_schedule.bat` trên phần cứng thật: STM32 + ESP32 + hai PaXini, xác nhận luồng GripToForce đạt/không đạt lực mục tiêu và log SQLite.