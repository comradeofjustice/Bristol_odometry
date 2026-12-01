# 06 — Gyroscope bias and heading (Odometry Exercise 5)

[← back to the overview](../README.md)

## Goal
Estimate the yaw-rate bias of the LSM6DS33 gyroscope from still data, keep it fixed, and compare gyro and encoder
heading changes against the measured turn on the printed angle marker.

## Method
`Gyro_bias/` (TEST_MODE = TURN): 15 s wait, **5 s still** (bias window), on-the-spot 90° turn (encoder closed loop,
`TURN_DIRECTION` −1 = CW, +1 = CCW), 3 s still. Every IMU sample (103.5 Hz) is stored in flash and read out over USB
with `read_runs.py` (no cable or Wi-Fi during the run). Heading: left-endpoint integration
θ[k+1] = θ[k] + (ω[k] − b)·Δt[k] with IMU timestamps. Fixed bias b = −5.2613 °/s from the still window of CW t2,
never refitted.

## Results (5 CW + 5 CCW)
| | measured | encoder | gyro (fixed b) | residual encoder | residual gyro |
|---|---|---|---|---|---|
| CW (t2–t6) | −88.6° | −91.0° | −89.5° | +2.4 ± 3.4° | +0.9 ± 3.8° |
| CCW (t3–t7) | +91.2° | +90.7° | +88.2° | +0.5 ± 1.2° | +3.0 ± 1.5° |

* Bias −5.26 °/s, s.d. 0.055 °/s within a record and 0.012 °/s between trials; uncorrected, 5 s still → −26°.
* Gyro/encoder ratio 0.978 in both directions → a scale difference, not a residual bias.
* CW turns physically smaller than the encoder reports, CCW slightly larger → direction-dependent (wheel asymmetry / slip).
* CCW t1, t2 excluded (disturbed during the still window); CW t1 excluded (auto-run after flashing). See `trials.csv`.

![Turns in both directions](analysis/results/turns_both_directions.png)

## Files
| Path | What it is |
|---|---|
| `Gyro_bias/` | Sketch (AXIS_CHECK / STATIONARY / TURN), `read_runs.py` |
| `data/clockwise/`, `data/anticlockwise/` | Raw records (one row per IMU sample) |
| `trials.csv` | Role, measured turn, notes per trial |
| `analysis/gyro_analysis.py` | Bias, integration, residuals; `analysis/results/` tables and figures |
