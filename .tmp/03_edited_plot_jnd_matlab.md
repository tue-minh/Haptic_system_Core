# Changelog: MATLAB JND Analysis & Plotting Script

## 1. Tóm tắt thay đổi & phân bổ theo mức độ ưu tiên

- **P1 (claude-code, Level 1):** Tạo mới `CONTROL_GUI_CS/matlab/plot_jnd_xlsx.m` — script phân tích JND từ workbook Excel (12 sheet P01–P12, 5 chambre A–E), tính JND/Weber fraction, chạy kiểm định phi tham số, in Table V và vẽ 3 figure publication-ready.
- **P2 (command-code, Level 1):** Chạy Git Pre-Flight và viết changelog này (`.tmp/03_edited_plot_jnd_matlab.md`).

## 2. File & hàm chính trong `plot_jnd_xlsx.m`

- `localParseArgs` — parse tham số (`'auto'`, đường dẫn, `'export'`, `'staircase'` + participant/chamber).
- `localPickFile` — mở hộp thoại chọn file `.xlsx`.
- `localParseJndWorkbook` — parse workbook, trích xuất block A50–E50 cho từng participant.
- `localComputeStats` — tính Base/Side-Wall, Friedman, Wilcoxon, Holm-Bonferroni.
- `localFriedman` — kiểm định Friedman có hiệu chỉnh tie.
- `localSignrank` — Wilcoxon signed-rank (exact enumeration n ≤ 16 + normal approx).
- `localHolmAdjust` — hiệu chỉnh Holm-Bonferroni.
- `localPrintTableV` / `localPrintProtocol` / `localPrintStats` / `localPrintPerParticipant` — in kết quả console.
- `localPlotFig1` / `localPlotFig2` / `localPlotFig3` — vẽ Fig. 1 (JND per chamber), Fig. 2 (staircase), Fig. 3 (Base vs Side-Wall).

## 3. Lệnh kiểm tra & kết quả thực tế

- Lệnh: `matlab -batch "set(0,'DefaultFigureVisible','off'); addpath('CONTROL_GUI_CS/matlab'); plot_jnd_xlsx('CONTROL_GUI_CS/ControlGui.Wpf/recordings/JND data_12 ppl.xlsx');"`
- Kết quả: exit code 0.
- Table V (JND [kPa]): A = 20.9 ± 0.5, B = 20.3 ± 0.5, C = 19.3 ± 1.2, D = 22.5 ± 1.1, E = 22.7 ± 0.9, Base = 20.2 ± 1.0, Side-wall = 22.6 ± 1.0, Overall = 21.2 ± 1.5.
- Friedman: χ²(4) = 40.0, p < 0.001.
- Base vs Side-Wall: Wilcoxon p < 0.001.
- Holm pairwise: p ≤ 0.039, trừ D vs E p = 0.686.

## 4. Đề xuất / lưu ý / bước tiếp theo

- Chạy `plot_jnd_xlsx('auto','export')` trong MATLAB để xuất PNG/PDF (300 DPI) vào `CONTROL_GUI_CS/matlab/exports/` phục vụ bài báo.
- Kiểm tra `git status --short` chỉ hiển thị các file cho phép.
- Không chạy `git commit`; không xóa `.tmp/`.