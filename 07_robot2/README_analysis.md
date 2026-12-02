# 06 - Robot 2: physical checkpoints and twin transfer (group report evidence)

| Folder | Content |
|---|---|
| `Path_Reproduction_Robot2/` | original controller (robot-1 firmware, robot-2 Wi-Fi), 3 s checkpoint pauses |
| `Path_Reproduction_Robot2_Kick/` | + start-kick (stalled commanded wheel raised to start threshold + 3 after 150 ms) |
| `Path_Reproduction_Robot2_Calibrated/` | start-kick firmware with robot-2 r = 16.10 mm, B = 87.72 mm in the controller (validation trials t16-t18) |
| `log_wifi_path.ps1`, `record_path*.bat` | Wi-Fi logger used to capture every trial (one .bat per firmware) |
| `logs/` | raw logs: `path_robot2kick_t9..t13` = 5 measured trials; `path_robot2_t3/t4` = original controller, stalled in segment 2; `failed_runs/t7` = log not saved (excluded); `path_robot2cal_t16..t18` = calibrated firmware (validation) |
| `checkpoints/` | measured pose at the 10 checkpoints, `run1..5_t*_measured.csv` (+ photos of the marks), validation runs `cal1..3_t*_measured.csv`; `video_frames/` = overhead camera image of every checkpoint |
| `deadband_data/` | start/stop thresholds of robot 2 from the individual deadband experiment (`deadband_untethered_floor.csv` = floor, `stopthreshold_lifted.csv` = wheels lifted); used for stiction and the start-kick values |
| `analysis/measurement/` | how the checkpoint poses were measured (pencil marks, photo, video) - see its README |
| `analysis/twin_robot2.py` | twin extension: start-kick, pauses, stiction, robot-specific r and B (uses `../05_path_reproduction/twin/twin.py` unchanged) |
| `analysis/twin_predict.py` | runs the twins (incl. the prediction for the calibrated firmware) -> `twin_runs/*.csv`, `analysis/results_twin.json` |
| `analysis/reint.py`, `analysis/figs.py` | r, B re-identification (leave-one-run-out) and Figures 3-5 -> `figures/`, `analysis/results_analysis.json` |
| `analysis/report_numbers.py` | prints Table 2 of the report and the measured/encoder turn ratio |

Reproduce: `cd analysis && python3 twin_predict.py && python3 figs.py && python3 report_numbers.py` (numpy, pandas, scipy, matplotlib).
Checked from a fresh copy of this folder: the JSON results and Figures 3-5 are reproduced exactly.

The raw phone videos (about 80 MB each) are not included because of their size; `checkpoints/video_frames/` holds the
frame of every checkpoint used for measurement, and `analysis/measurement/video/track_run*.json` every per-frame match.
