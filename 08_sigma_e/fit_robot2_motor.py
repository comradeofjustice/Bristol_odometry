"""Motor gains of robot 2, measured from robot 2's own logs (test of an explanation).

The robot-2 twin of the report keeps motor values fitted to robot 1. Here the
steady speed of each wheel of robot 2 is read from its logs wherever the PWM
of that wheel stayed constant for 200 ms, and a line
    speed = k * (|PWM| - deadband)
is fitted per wheel. Five earlier runs (t9-t13) are used for fitting; the three
runs of the report (t16-t18) are held out and only used to test the fit.

Run:  python3 fit_robot2_motor.py   (writes results/robot2_motor_fit.txt)
"""
import glob
import math
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
LOGS = HERE.parent / "07_robot2/logs"
MM_PER_COUNT = 2 * math.pi * 16.10 / 358.3
BORROWED = {"left": (3.992, 14.9), "right": (3.117, 14.9)}     # k, deadband fitted to robot 1
HALF_WINDOW = 5                                                # log rows (20 ms each) on each side


def read_log(path):
    df = pd.read_csv(path, comment="#")
    return df[pd.to_numeric(df.time_ms, errors="coerce").notna()].astype(float).reset_index(drop=True)


def steady_samples(df):
    """(|PWM|, speed mm/s) of each wheel over 200 ms with constant PWM inside one segment."""
    t, seg = df.time_ms.values, df.segment.values
    out = {"left": [], "right": []}
    wheels = {"left": (df.left_pwm.values, df.left_counts.values),
              "right": (df.right_pwm.values, df.right_counts.values)}
    for name, (u, counts) in wheels.items():
        for i in range(HALF_WINDOW, len(df) - HALF_WINDOW, HALF_WINDOW):
            a, b = i - HALF_WINDOW, i + HALF_WINDOW
            if seg[a] != seg[b] or abs(u[i]) < 1 or np.ptp(u[a:b + 1]) > 1.5:
                continue
            speed = (counts[b] - counts[a]) * MM_PER_COUNT / ((t[b] - t[a]) / 1000.0)
            if abs(speed) < 5:                       # wheel not turning
                continue
            out[name].append((abs(np.mean(u[a:b + 1])), abs(speed)))
    return out


def collect(pattern):
    acc = {"left": [], "right": []}
    for path in sorted(glob.glob(str(LOGS / pattern))):
        for name, rows in steady_samples(read_log(path)).items():
            acc[name] += rows
    return {name: np.array(rows) for name, rows in acc.items()}


def rms(u, v, k, deadband):
    return float(np.sqrt(np.mean((v - k * (u - deadband)) ** 2)))


fit_data = collect("path_robot2kick_t*.csv")      # t9-t13: fitting
test_data = collect("path_robot2cal_t*.csv")      # t16-t18: held out
lines = ["fitting runs t9-t13, held-out runs t16-t18; speed in mm/s, PWM in command units"]
for name in ("left", "right"):
    u, v = fit_data[name].T
    k, intercept = np.polyfit(u, v, 1)
    deadband = -intercept / k
    ut, vt = test_data[name].T
    kb, db = BORROWED[name]
    lines += [
        f"{name} wheel: {len(u)} fitting samples, PWM {u.min():.0f}-{u.max():.0f}, mean speed {v.mean():.0f}",
        f"  measured on robot 2: k = {k:.3f}, deadband = {deadband:.1f}   (borrowed from robot 1: k = {kb:.3f}, deadband = {db:.1f})",
        f"  speed error (RMS) on the fitting runs:  measured {rms(u, v, k, deadband):.1f}, borrowed {rms(u, v, kb, db):.1f}",
        f"  speed error (RMS) on the held-out runs: measured {rms(ut, vt, k, deadband):.1f}, borrowed {rms(ut, vt, kb, db):.1f}  ({len(ut)} samples, mean speed {vt.mean():.0f})",
    ]
(HERE / "results").mkdir(exist_ok=True)
(HERE / "results/robot2_motor_fit.txt").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
