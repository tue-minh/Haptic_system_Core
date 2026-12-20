# Changelog — Manual Hand-Applied Static Force–Pressure GUI & Synchronized MATLAB Analysis

## 1) Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên

- **P1 (claude-code):** Thêm chế độ `ManualSensorOnly` trong `GripperTransitionRunner.cs` (enum `GripperPhase.Manual`, property `GripperTransitionConfig.ManualSensorOnly`, `ExperimentType == "static_fp_manual"`, bỏ qua kiểm tra servo/polling trong `ExperimentLoop()` & `Sample()`, coi `Stop` là hoàn thành bình thường, ghi `ramp_mode = "manual"` trong `InitDatabase()`); đồng thời thiết kế lại `GripperStaticForceWindow.xaml`/`.xaml.cs` bỏ servo controls, đặt `ManualSensorOnly = true`, đổi nút thành **Start Recording** / **Stop Recording**, giữ nguyên visualization và kết nối ESP32/STM32/PaXini.
- **P2 (command-code):** Cập nhật `plot_static_force_pressure_sqlite.m` (suy ra chamber/direction từ `chamber_tag` hoặc filename, `localIsManualDataset`, `localSplitManualLoadUnload` tách Loading/Unloading từ smoothed `dF/dt`, đồ thị time-domain manual, `nbins` mặc định 15); bổ sung `GripperStaticFpRunnerTests.cs` với `ManualSensorOnlyRunsWithoutServoAndCompletesOnStop()`; và changelog này.

## 2) Danh sách file & hàm đã sửa/thêm

- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`
  - Enum `GripperPhase.Manual`; property `GripperTransitionConfig.ManualSensorOnly`; `ExperimentType` trả `"static_fp_manual"`; `ExperimentLoop()` (bỏ qua servo check/polling khi manual, phase `Manual`); `Sample()` (không đọc servo feedback khi manual); `InitDatabase()` (ghi `ramp_mode = "manual"`); `HasStepperMotion()` (false khi manual).
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` / `.xaml.cs`
  - Bỏ servo controls, đặt `ManualSensorOnly = true`, đổi nút thành **Start Recording** / **Stop Recording**; giữ kết nối ESP32/STM32/PaXini và visualization.
- `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`
  - `localChamberIndex` / `localChamberFromName` (suy ra chamber từ filename: `-fx`, `fz`, `+fx`, `-fy`, `+fy`, ...); `localIsManualDataset`; `localSplitManualLoadUnload` (smoothed `dF/dt` với deadband giữ holds); manual time-domain plot; `nbins` mặc định 15; fix `'NaN' AS servo_pos/target_pos` trong `localLoadDb` để tương thích DB manual không có servo/target.
- `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`
  - Thêm `ManualSensorOnlyRunsWithoutServoAndCompletesOnStop()`.

## 3) Lệnh kiểm tra & kết quả thực tế

- `dotnet build CONTROL_GUI_CS/ControlGui.sln` → 0 Warning(s), 0 Error(s).
- `dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj` → Passed 42/42, Failed 0, Skipped 0 (ghi chú: lần chạy song song gặp race thoáng qua ở `TestGripperTransitionMockRun:933`).
- `matlab -batch`:
  - Legacy servo DB (`exp1a_static_fp_Auto_rep1_20261219_132924.db`): Chamber B Fz slope 65.1458 mV/N, R² = 0.6934.
  - Synthetic manual DB (`manual_minus_fx.db`, `experiment_type = 'static_fp_manual'`, `phase = 'Manual'`): tự suy ra Chamber A -Fx slope 249.9997 mV/N, b = 100.0012 mV, R² = 1.0000, hysteresis 2.07 %FS, crosstalk 0.00 %.

## 4) Đề xuất / lưu ý / bước tiếp theo

- Chạy `run_gripper_static_fp.bat` thu dữ liệu thật cho 5 hướng: `-Fx`, `+Fx`, `Fz`, `-Fy`, `+Fy`.
- Đặt tên file rõ hướng hoặc chọn Chamber tương ứng; sau đó gọi `plot_static_force_pressure_sqlite()` và chọn nhiều file để phân tích tổng hợp.
- Giữ backward compatibility với DB servo/staircase cũ; không chỉnh sửa `GripperTransitionWindow` hay các window khác.
