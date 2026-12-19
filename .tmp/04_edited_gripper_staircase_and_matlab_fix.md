# Changelog 04: Chế độ Staircase Hold (Experiment 1a) & Sửa chuẩn hóa/Crosstalk MATLAB

> Ghi chú điều phối: Kế thừa từ Plan 03; do model free Level 1 của `cmdc.cmd` v1.100.1 đang treo ở multi-turn `--accept-edits`, Orchestrator hoàn tất trực tiếp file changelog này sau khi P1 (`claude-code`) và P2 (`command-code` Level 2) đã hoàn tất và vượt qua đủ 4 gate kiểm chứng.

## 1. Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên
- **P1 (`claude-code` — Level 1 `sonnet --effort high`, resume session `a9335463-6b1b-4f35-9306-503ae37ca5db`)**:
  - Thêm chế độ **Staircase Hold (Static 1a)** vào `GripperTransitionRunner.cs` và `GripperStaticForceWindow`: đóng và mở ngược từng nấc đều nhau, dừng `StepHoldSec` ở mỗi nấc để đo điểm tĩnh chuẩn Experiment 1a.
  - Thêm dừng thông minh (`stopWhenSettled`) trong `RunUntilReached`: thoát ngay khi `ServoPos` đứng yên trong `±1` bước suốt `1.5 s` (sau `elapsed >= 1.0 s`), khắc phục tình trạng chờ hết timeout `24 s` khi kẹt lực hoặc dừng gần `Open pos`.
  - Thêm 2 nút `Use Cur` cạnh `Open pos` và `Partial close pos` để chép nhanh vị trí servo hiện tại, và nâng mặc định tốc độ/gia tốc đóng-mở lên `40 steps/s` / `15`.
  - Bổ sung 4 unit test mới trong `GripperStaticFpRunnerTests.cs`.
- **P2 (`command-code` — Level 2 `deepseek/deepseek-v4.1-flash --effort high`)**:
  - Sửa chuẩn hóa `Tracking Error` trong `plot_static_force_pressure_sqlite.m` (đưa `cmd` và `adc` về cùng thang `0..100%` dựa trên baseline `SettleOpen` và đỉnh thực của lần chạy).
  - Sửa tính `Crosstalk (%)` trừ baseline nền (`SettleOpen` median) cho cả 5 kênh trước khi chia cho độ tăng của kênh mục tiêu.
  - Bổ sung tự động lấy trung bình ổn định từng nấc (`target_pos` grouping, loại bỏ `step_settle_sec` đầu mỗi nấc) khi `ramp_mode == "staircase"`, và cắt đuôi phẳng timeout ở chế độ liên tục (`continuous`).

## 2. Danh sách file đã sửa
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`: thêm `UseStaircase`, `StaircaseSteps`, `StepHoldSec`, `StepSettleSec`, `BuildStaircaseTargets`, `RunStaircase`, tham số `stopWhenSettled`, và lưu `ramp_mode`, `staircase_steps`, `step_hold_sec`, `step_settle_sec` vào `experiment_meta`.
- `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`: thêm 4 test (tổng cộng `41/41` test passed).
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` & `.xaml.cs`: thêm `CboRampMode` (mặc định `Staircase Hold (Static 1a)`), `TxtStairSteps` (`8`), `TxtStepHoldSec` (`2.5`), `TxtStepSettleSec` (`1.0`), 2 nút `Use Cur`, tốc độ mặc định `40 steps/s`, gia tốc `15`.
- `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`: đọc `target_pos` và metadata staircase, thêm `localPrctileSorted`, `localNormAdc`, `localStaircaseMeans`, `localTrimFlatPhase`, sửa chuẩn hóa `Tracking Error` và `Crosstalk (%)`.
- Giữ nguyên `MotorConstants.GripperSpeedMin = 1` (đã xác nhận trực tiếp trên đĩa), nên tốc độ `40 steps/s` chạy đúng `40 steps/s` trên phần cứng.

## 3. Lệnh kiểm tra & kết quả thực tế (4-Gate Verification)
- **Scope (`git status --short`)**: chỉ chạm đúng 5 file trong Allowed Files (+ 2 file `.tmp/04_*`). Không `git commit`/`push`/`reset`.
- **`dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj --no-restore`**: `Build succeeded. 0 Warning(s) 0 Error(s)` (2.24s).
- **`dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj --no-build`**: `Passed! - Failed: 0, Passed: 41, Skipped: 0, Total: 41` (25s).
- **MATLAB `checkcode` & chạy thử trên `exp1a_static_fp_Auto_rep1_20261219_132924.db`**:
  - `checkcode`: không có bất kỳ lỗi hay cảnh báo nào (output trống).
  - Live run: `Command exited with code 0`.
  - Kết quả mới: `Tracking RMSE` giảm từ **`48.480%`** (lỗi chuẩn hóa giả) xuống **`8.320%`**.
  - Kiểm tra thêm dữ liệu thô trong `exp1a_static_fp_Auto_rep1_20261219_132924.db`: `DELTA = [131.0, 185.0, 7.7, 1.6, -12.9] mV` và `HI_CMD% = [8.16, 14.29, 0.0, 0.0, 0.0]`. Như vậy `Crosstalk = 70.81%` trên file cũ là do **lực tiếp tuyến `-Fx` thật** xuất hiện khi kẹp vật hơi nghiêng (`Ch A` thực sự được ra lệnh `8.16%`), còn 3 kênh không ra lệnh (`C, D, E`) chỉ biến thiên nhỏ quanh nhiễu (`~0.9–4.2%`).

## 4. Lưu ý & bước tiếp theo
- Chạy lại bằng `CONTROL_GUI_CS/run_gripper_static_fp.bat`, dùng **Staircase Hold (Static 1a)** với tấm silicon mềm đã đặt, dùng 2 nút `Use Cur` để chốt `Open pos` (vừa chạm nhẹ) và `Partial close pos` (lực mong muốn), sau đó plot lại bằng `plot_static_force_pressure_sqlite`.
