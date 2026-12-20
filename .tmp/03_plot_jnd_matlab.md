# Plan 03: MATLAB JND Analysis & Plotting Script (`plot_jnd_xlsx.m`)

## Objective
Read `CONTROL_GUI_CS/ControlGui.Wpf/recordings/JND data_12 ppl.xlsx` and create `CONTROL_GUI_CS/matlab/plot_jnd_xlsx.m` to compute JND and Weber fractions, run non-parametric statistical tests, print Table V, and plot publication-ready IEEE figures following `I01_paper_draft_v1.3.docx` and `I01_3 DOF Pneumatic Tactile Display_v01.docx`.

## Verified Context
- Excel workbook: `CONTROL_GUI_CS/ControlGui.Wpf/recordings/JND data_12 ppl.xlsx`
  - 12 sheets `P01`..`P12` (1 participant per sheet).
  - Row 1 headers: `A50`, `B50`, `C50`, `D50`, `E50`, each starting a 5-column block `[Trial, delta P, Result, Action, Switch]` (columns `B:F`, `H:L`, `N:R`, `T:X`, `Z:AD`).
  - `Result`: `'R'` (correct) or `'W'` (incorrect).
  - `Action`: `'-5'`, `'+5'`, `'-2.5'`, `'+2.5'`, `'2.5'`, or blank.
  - `Switch`: cumulative incorrect count `1..12` (step reduces from `5 kPa` to `2.5 kPa` after `Switch == 4`; stops at `Switch == 12`).
- Paper specification (`I01_paper_draft_v1.3.docx` Sections III-B-2, III-B-5, IV-D, Fig. 5(c), Fig. 9, Table V):
  - Task: 2-interval forced-choice (1-up-2-down staircase converging to 70.7% correct), `Pref = 50 kPa`, initial `ΔP = 20 kPa`, step `5 kPa` until 4th incorrect then `2.5 kPa` until 12th incorrect.
  - Reversals: sign changes in `diff(deltaP)` (9–19 reversals per staircase, 34–44 trials).
  - `JND = mean` of `ΔP` at the **last 8 reversals**; Weber fraction `k = JND / Pref`.
  - Verified summary values on `JND data_12 ppl.xlsx`:
    - `A`: `20.9 ± 0.5 kPa` (`k = 0.42 ± 0.01`)
    - `B`: `20.3 ± 0.6 kPa` (`k = 0.41 ± 0.01`)
    - `C`: `19.4 ± 1.2 kPa` (`k = 0.39 ± 0.02`)
    - `D`: `22.5 ± 1.1 kPa` (`k = 0.45 ± 0.02`)
    - `E`: `22.7 ± 0.9 kPa` (`k = 0.45 ± 0.02`)
    - Overall: `21.2 ± 1.6 kPa` (`k = 0.42 ± 0.03`)
    - Stats: Friedman `χ²(4) = 40.0, p < 0.001`; Base (A, B, C) vs Side-Wall (D, E) Wilcoxon signed-rank `p < 0.001`; Holm-Bonferroni pairwise tests.
- Existing MATLAB conventions in `CONTROL_GUI_CS/matlab/`:
  - `plot_bandwidth_sqlite.m`, `plot_static_calibration_sqlite.m`, `plot_gripper_transition_sqlite.m`: function entry with `varargin`, `uigetfile` when called with no args, `'auto'` / explicit path support, clean `local*` helpers.

## Allowed Files (Scope Lock)
- **Task 1 [P1: claude-code Level 1 (`--model sonnet --effort high`)]**:
  - `CONTROL_GUI_CS/matlab/plot_jnd_xlsx.m` (create)
- **Step 4 [P2: command-code Level 1 (`reflection/beam-contributor:free`)]**:
  - `.tmp/03_edited_plot_jnd_matlab.md` (create)
- **Orchestrator**:
  - `.tmp/03_plot_jnd_matlab.md`

## Constraints
- Zero hallucination: match exact Excel layout (`P01..P12`, `A50..E50` blocks) and exact paper definitions (`last 8 reversals` from `diff(deltaP)` sign changes).
- No Statistics Toolbox required: implement pure-MATLAB `localFriedman`, `localSignrank` (exact enumeration for `n <= 15` with tie/zero handling + normal approx fallback), and `localHolmAdjust`, plus custom boxplot drawing via `patch`/`line`.
- Flat, clean, well-commented MATLAB code. Never run `git commit`, never delete `.tmp/`.

## Atomic Tasks
- [ ] **Task 1 [P1: claude-code Level 1]**: Create `CONTROL_GUI_CS/matlab/plot_jnd_xlsx.m` with file picker / `'auto'` / path args + optional `'export'`, Excel parser (`P01..P12`), Table V + per-participant console printout, Friedman + Wilcoxon + Holm-Bonferroni tests, Fig. 1 (Paper Fig. 9 chamber JND + dual Weber axis), Fig. 2 (Paper Fig. 5(c) representative staircase), and Fig. 3 (Base vs Side-Wall paired comparison).

## Verification Checklist
1. Check `where.exe matlab` / run `matlab -batch "set(0,'DefaultFigureVisible','off'); addpath('CONTROL_GUI_CS/matlab'); plot_jnd_xlsx('CONTROL_GUI_CS/ControlGui.Wpf/recordings/JND data_12 ppl.xlsx');"` if MATLAB is installed, confirming exit code 0 and exact Table V values.
2. Verify `git status --short` shows only Allowed Files created.
