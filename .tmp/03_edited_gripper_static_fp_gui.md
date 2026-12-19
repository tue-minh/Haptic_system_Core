# Changelog 03: GUI Gripper Static Force–Pressure & Script MATLAB (Experiment 1a)

> Ghi chú điều phối: Khi tạo changelog ở bước 4, cả 4 model free Level 1 của `cmdc.cmd` v1.100.1 bị treo/hết hạn mức khi chạy multi-turn `--accept-edits` (sau khi đã rotate đầy đủ), nên Orchestrator hoàn tất trực tiếp file changelog này.

## 1. Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên
- **P1 (`claude-code` — Level 1 `sonnet --effort high`)**:
  - Mở rộng `GripperTransitionRunner.cs` hỗ trợ tốc độ đóng/mở/về gốc độc lập, tắt stall sớm khi đóng chậm (`AllowGripStall = false`), dừng bảo vệ theo lực tùy chọn (`MaxForceStopN`), lặp nhiều chu kỳ (`Cycles`) và ghi thêm metadata vào `experiment_meta`.
  - Tạo cửa sổ standalone mới `GripperStaticForceWindow` (không có Motion Schedule và không có Stepper UI/logic), giữ nguyên kết nối STM32/ESP32 (`0x300`/`0x301`), 2 bản đồ cảm biến PaXini (`TaxelMapView`), bản đồ van haptic + 5 dòng readout, `HapticMappingPanel`, `AdcPanel` và SQLite logging.
  - Thêm cờ CLI `--gripper-static-fp` trong `App.xaml.cs` và tạo file chạy `run_gripper_static_fp.bat`.
  - Tạo bộ unit test `GripperStaticFpRunnerTests.cs` (7 test mới).
- **Orchestrator (Duyệt Proposal 1 dòng)**:
  - Hạ `MotorConstants.GripperSpeedMin` từ `100` xuống `1` sau khi kiểm tra trực tiếp firmware STM32 (`STM32_FIRMWARE/Core/Src/tue_usb_binary.c:1123-1135` và `STM32_FIRMWARE/Core/Src/tue_sts3215.c:944-959`): firmware truyền thẳng `speed` xuống STS3215 không clamp ngưỡng dưới `100` (`1` tránh giá trị `0` vốn là tốc độ tối đa trên STS3215).
- **P2 (`command-code` — Level 2 `deepseek/deepseek-v4.1-flash --effort high`)**:
  - Tạo script MATLAB mới `plot_static_force_pressure_sqlite.m` để đánh giá độ bám/sai số giữa lực gripper cảm biến và áp suất van phản hồi, đồng thời vẽ biểu đồ & in bảng thông số cho mục **Static Force–Pressure Relation (Experiment 1a — Fig. 7 & Table III)** của `I01_paper_draft_v1.4.docx`.
  - Đã phối hợp ngang hàng (P1 <-> P2) xác nhận khớp 100% tên cột `samples`, giá trị `phase` và các khóa `experiment_meta` mới.

## 2. Danh sách file & hàm đã sửa / tạo mới
### Chỉnh sửa (3 file)
- `CONTROL_GUI_CS/ControlGui.Core/Haptic/GripperTransitionRunner.cs`:
  - Thêm các thuộc tính tương thích ngược vào `GripperTransitionConfig`: `OpenSpeed`, `OpenAccel`, `InitOpenSpeed`, `AllowGripStall` (mặc định `true`), `MaxForceStopN`, `Cycles` (mặc định `1`).
  - Thêm thuộc tính tính toán: `ResolvedOpenSpeed`, `ResolvedOpenAccel`, `ResolvedInitOpenSpeed`, `ExperimentType` (`"static_force_pressure"` khi `!AllowGripStall || OpenSpeed.HasValue`).
  - Thêm `MoveTimeoutSec(cfg, speed)` (`|ClosePos - OpenPos| / max(1, speed) * 2.5 + 3.0`) và dùng timeout riêng cho `Opening`, `Closing`, `Releasing`.
  - Cập nhật `RunUntilReached(..., allowGripStall, maxForceStopN)` trả về `bool` khi đạt lực giới hạn 2 mẫu liên tiếp và hỗ trợ vòng lặp `Cycles`.
  - Ghi thêm vào `experiment_meta`: `close_speed`, `open_speed`, `close_accel`, `open_accel`, `cycles`, `max_force_stop_n`, `experiment_type`.
- `CONTROL_GUI_CS/ControlGui.Core/Motor/MotorConstants.cs`:
  - Đổi `GripperSpeedMin = 100` -> `GripperSpeedMin = 1`.
- `CONTROL_GUI_CS/ControlGui.Wpf/App.xaml.cs`:
  - Thêm nhận diện cờ `--gripper-static-fp` mở `GripperStaticForceWindow`.

### Tạo mới (5 file + 2 artifact `.tmp`)
- `CONTROL_GUI_CS/ControlGui.Wpf/Windows/GripperStaticForceWindow.xaml` & `.xaml.cs`:
  - Giao diện **Gripper Slow Ramp (Close & Open)** với mặc định: `Open pos = 55`, `Partial close pos = 300`, `Close/Open speed = 20 steps/s`, `Close/Open accel = 10`, `Settle open = 1.5 s`, `Hold close = 2.0 s`, `Cycles = 1`, `Max force stop (N)` (tùy chọn, mặc định tắt / `15.0 N`).
  - Nút `Go Open` / `Go Close` để dò nhanh vị trí đóng một phần.
  - Auto-name file SQLite: `recordings\exp1a_static_fp_<Chamber>_rep<N>_<timestamp>.db`.
  - Stream haptic live tới ESP32 qua `Stm32HapticStreamer` (khi idle) và `GripperTransitionRunner` (khi chạy).
- `CONTROL_GUI_CS/run_gripper_static_fp.bat`: launcher chạy `dotnet run -- --gripper-static-fp`.
- `CONTROL_GUI_CS/ControlGui.Tests/GripperStaticFpRunnerTests.cs`: 7 unit test kiểm tra default tương thích ngược, fallback tốc độ/gia tốc, `AllowGripStall = false`, `ExperimentType`, `Cycles`, `MaxForceStopN`, `MoveTimeoutSec`.
- `CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m`:
  - Hỗ trợ `uigetfile` (`MultiSelect: 'on'`), truyền đường dẫn/cell array/folder, và tùy chọn `'mv_offset'`, `'mv_to_kpa'`, `'finger'` (`'auto'|'left'|'right'|'max'`), `'nbins'`.
  - Ánh xạ buồng khí theo Table III (`A: -Fx`, `B: Fz`, `C: +Fx`, `D: -Fy`, `E: +Fy`, `Auto` chọn kênh có biên độ ADC lớn nhất).
  - **Figure 1 (Time-Domain Tracking & Error)**: 3 subplot (lực & vị trí servo theo pha; lệnh van & lực chuẩn hóa `0–100%` so với ADC phản hồi chuẩn hóa; sai số bám kèm RMSE, MAE, Pearson `r`, lag trễ ms).
  - **Figure 2 (Static Force–Pressure Relation — Fig. 7)**: tách `(a) Tangential chambers (A, C, D, E)` và `(b) Normal chamber B` khi có đủ 2 nhóm; nhánh loading (`Closing`) vẽ `mean ± SD` + đường fit tuyến tính `P = a*F + b`, nhánh unloading (`Releasing`) vẽ đường chấm thể hiện độ trễ hysteresis.
  - In bảng **Table III** ra Console (`Chamber | Force | a | b | R^2 | Hysteresis (%FS) | Crosstalk (%) | Tracking RMSE (%)`).
- `.tmp/03_gripper_static_fp_gui.md` & `.tmp/03_edited_gripper_static_fp_gui.md`.

## 3. Lệnh kiểm tra & kết quả thực tế (4-Gate Verification)
- **Scope (`git status --short`)**: Chỉ chạm đúng danh sách Allowed Files + 1 dòng `MotorConstants.cs` đã duyệt. Không sửa `GripperTransitionWindow.*` hay script MATLAB cũ. Không thực hiện `git commit`/`push`/`reset`.
- **Build & Test** (`dotnet build CONTROL_GUI_CS/ControlGui.Wpf/ControlGui.Wpf.csproj --no-restore; dotnet test CONTROL_GUI_CS/ControlGui.Tests/ControlGui.Tests.csproj --no-build`):
  - Build: `Build succeeded. 0 Warning(s) 0 Error(s)` (15.70s).
  - Test: `Passed! - Failed: 0, Passed: 37, Skipped: 0, Total: 37` (26s).
- **MATLAB `checkcode`** (`matlab -batch "disp(checkcode('c:/Users/nguye/OneDrive/Desktop/Control/CONTROL_GUI_CS/matlab/plot_static_force_pressure_sqlite.m', '-string'))"`):
  - `Command exited with code 0` — không có lỗi cú pháp/logic (chỉ có 10 thông báo `#ok<...>` không còn cần thiết).

## 4. Hướng dẫn chạy & lưu ý
1. **Chạy GUI mới**: Mở [run_gripper_static_fp.bat](file:///c:/Users/nguye/OneDrive/Desktop/Control/CONTROL_GUI_CS/run_gripper_static_fp.bat) -> kết nối `STM32`, `PaXini L`, `PaXini R` -> `Scan ID`/`Ping` servo -> dùng `Go Open` / `Go Close` chỉnh `Partial close pos` sao cho ép đủ lực mà không đóng hết/stall quá tải -> chỉnh `Close speed` / `Open speed` (ví dụ `15–25 steps/s`) -> chọn `Chamber`, `Repeat #` -> nhấn `Start Experiment`.
2. **Plot đồ thị MATLAB**: Chạy `plot_static_force_pressure_sqlite` trong MATLAB (sẽ mở hộp thoại chọn 1 hoặc nhiều file `.db` ở `ControlGui.Wpf/recordings`). Nếu đã có hệ số hiệu chuẩn `mV -> kPa`, truyền thêm `'mv_offset', <val>, 'mv_to_kpa', <val>`.
3. **Lưu ý thực tế**:
   - Đã chạy test logic và `checkcode`, **chưa chạy thử trực tiếp trên phần cứng thật** (do không có kết nối thiết bị).
   - Ở tốc độ rất thấp (`10–20 steps/s`) trên STS3215, cần kiểm tra thực tế trên servo xem ma sát tĩnh có làm chuyển động bị giật cục hay không; nếu bị khựng, tăng nhẹ lên `30–50 steps/s`.
   - Chế độ `Cycles > 1` giúp thu nhiều lần lặp nạp–xả trong 1 file `.db` để tính thanh sai số `mean ± SD` mượt hơn cho Fig. 7.
