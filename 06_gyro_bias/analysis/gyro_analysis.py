#!/usr/bin/env python3
"""Exercise 5 analysis: gyroscope bias, heading drift, and gyro vs encoder turns.

Usage (from the Gyro_bias folder):
    python3 analysis/gyro_analysis.py            # uses logs/ and trials.csv
    python3 analysis/gyro_analysis.py --logs other_logs --trials other_trials.csv

1. The first run writes trials.csv (one row per record found in logs/) if it does not
   exist yet. Fill it in BEFORE looking at the results:
     role             commissioning | calibration | evaluation | turn | excluded
     surface          e.g. "desk, paper sheet"
     turn_group       main | held_back          (turn records only)
     physical_start_deg, physical_final_deg     measured on the printed angle reference,
                      anticlockwise positive (turn records only)
     notes            handling / acquisition problems (keep disturbed trials, say why)
   Exactly the record(s) labelled "calibration" give the bias; it is then kept FIXED.
2. Run again: figures and tables are written to analysis/results/.

Raw columns are never modified: bias removal and integration happen here, after
acquisition. Integration is left-endpoint, theta[k+1] = theta[k] + (w[k] - b) * dt[k],
dt[k] = (t[k+1] - t[k]) * 1e-6 s, and it does not integrate across a sequence jump or a
time gap (> 2.5 x the median interval): that increment is skipped and reported.
"""
import argparse
import glob
import os
import re
import sys

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DPS_PER_COUNT = 0.00875
TRIAL_COLUMNS = ["file", "condition", "trial_num", "warmup_s", "role", "surface", "turn_group",
                 "physical_start_deg", "physical_final_deg", "notes"]


# ------------------------------------------------------------------ loading
def read_record(path):
    meta, lines = {}, []
    with open(path) as f:
        for ln in f:
            if ln.startswith("# START"):
                meta.update(re.findall(r"(\w+)=(\S+)", ln))
            elif ln.startswith("# STOP"):
                meta.update({"stop_" + k: v for k, v in re.findall(r"(\w+)=(\S+)", ln)})
            elif not ln.startswith("#"):
                lines.append(ln)
    from io import StringIO
    df = pd.read_csv(StringIO("".join(lines)))
    return meta, df


def check_and_integrate(df, bias):
    """Adds dt_s, gap flag and integrated headings (uncorrected and corrected), in degrees."""
    t = df["imu_time_us"].to_numpy(dtype=np.int64)
    seq = df["imu_sequence"].to_numpy(dtype=np.int64)
    w = df["yaw_rate_dps"].to_numpy(dtype=float)
    dt = np.diff(t) * 1e-6
    med = np.median(dt) if len(dt) else 0.01
    bad = (np.diff(seq) != 1) | (dt <= 0) | (dt > 2.5 * med)
    inc_raw = np.where(bad, 0.0, w[:-1] * dt)
    inc_cor = np.where(bad, 0.0, (w[:-1] - bias) * dt)
    out = df.copy()
    out["elapsed_s"] = (t - t[0]) * 1e-6
    out["dt_s"] = np.r_[np.nan, dt]
    out["gap_before"] = np.r_[False, bad]
    out["gyro_uncorrected_deg"] = np.r_[0.0, np.cumsum(inc_raw)]
    out["gyro_corrected_deg"] = np.r_[0.0, np.cumsum(inc_cor)]
    out["odometry_deg"] = np.degrees(out["odometry_theta_rad"] - out["odometry_theta_rad"].iloc[0])
    return out, int(bad.sum()), med


def wrap(a):
    return (np.asarray(a, dtype=float) + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", default=os.path.join(ROOT, "logs"))
    ap.add_argument("--trials", default=os.path.join(ROOT, "trials.csv"))
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.logs, "gyro_*.csv")))
    if args.logs == os.path.join(ROOT, "logs"):          # default: every per-condition folder too
        files = sorted(set(files) | set(glob.glob(os.path.join(ROOT, "logs_*", "gyro_*.csv"))),
                       key=os.path.basename)
    files = [f for f in files if os.path.getsize(f) > 0]
    if not files:
        sys.exit(f"No gyro_*.csv records in {args.logs} - run read_runs.py first.")
    records = {}
    for p in files:
        meta, df = read_record(p)
        records[os.path.basename(p)] = (meta, df)

    # ---- trials.csv: create / extend the template, never overwrite what was typed
    if os.path.exists(args.trials):
        trials = pd.read_csv(args.trials, dtype={"notes": str, "surface": str})
    else:
        trials = pd.DataFrame(columns=TRIAL_COLUMNS)
    new = [f for f in records if f not in set(trials["file"])]
    if new:
        add = []
        for f in new:
            meta, _ = records[f]
            add.append(dict(file=f, condition=meta.get("condition"), trial_num=meta.get("trial"),
                            warmup_s=meta.get("warmup_s"), role="", surface="", turn_group="",
                            physical_start_deg="", physical_final_deg="", notes=""))
        trials = pd.concat([trials, pd.DataFrame(add)], ignore_index=True)[TRIAL_COLUMNS]
        trials.to_csv(args.trials, index=False)
        print(f"Added {len(new)} record(s) to {os.path.relpath(args.trials, ROOT)} - fill in role "
              f"(and physical headings for turns), then run again.")
    trials["role"] = trials["role"].fillna("").astype(str).str.strip().str.lower()
    if not (trials["role"] == "calibration").any():
        print("No record has role = calibration yet - nothing more to do.")
        return
    os.makedirs(args.out, exist_ok=True)
    role = dict(zip(trials["file"], trials["role"]))

    # ---- 1. bias from the calibration record(s) only
    cal_files = [f for f in records if role.get(f) == "calibration"]
    cal_rates = np.concatenate([records[f][1]["yaw_rate_dps"].to_numpy() for f in cal_files])
    bias, spread = float(cal_rates.mean()), float(cal_rates.std(ddof=1))
    sem = spread / np.sqrt(len(cal_rates))
    print(f"\nBias estimate from {', '.join(cal_files)}: b = {bias:.4f} deg/s "
          f"(sample sd {spread:.4f} deg/s, n = {len(cal_rates)}, standard error {sem:.4f} deg/s)")

    # ---- hand checks on the first calibration record
    m0, d0 = records[cal_files[0]]
    axis = m0.get("yaw_axis", "z")
    r0, r1 = d0.iloc[0], d0.iloc[1]
    raw = int(r0[f"gyro_{axis}_raw"])
    sign = int(m0.get("yaw_sign", "+1"))
    dt01 = (r1["imu_time_us"] - r0["imu_time_us"]) * 1e-6
    print("Hand checks (first two samples of the calibration record):")
    print(f"  raw {axis} = {raw} counts x {DPS_PER_COUNT} x sign {sign:+d} = {sign * raw * DPS_PER_COUNT:.4f} deg/s "
          f"(logged yaw_rate_dps {r0['yaw_rate_dps']:.4f})")
    print(f"  dt = ({int(r1['imu_time_us'])} - {int(r0['imu_time_us'])}) x 1e-6 = {dt01:.6f} s")
    print(f"  increment = ({r0['yaw_rate_dps']:.4f} - {bias:.4f}) x {dt01:.6f} = {(r0['yaw_rate_dps'] - bias) * dt01:.6f} deg")

    # ---- 2. stationary records: rate plots, drift with / without the fixed bias
    stat_rows, stat = [], [f for f in records if records[f][0].get("condition") == "stationary"
                            and role.get(f) in ("calibration", "evaluation", "commissioning")]
    fig, axes = plt.subplots(len(stat), 2, figsize=(12, 2.8 * len(stat)), squeeze=False)
    for i, f in enumerate(stat):
        meta, df = records[f]
        d, n_gaps, med = check_and_integrate(df, bias)
        ax = axes[i, 0]
        ax.plot(d["elapsed_s"], d["yaw_rate_dps"], lw=0.5, color="0.6", label="yaw rate")
        ax.plot(d["elapsed_s"], d["yaw_rate_dps"].rolling(104, center=True).mean(), color="C0", label="1 s mean")
        ax.axhline(bias, color="C3", ls="--", label=f"fixed bias {bias:.3f}")
        ax.set(title=f"{f}  [{role.get(f)}]  warm-up {meta.get('warmup_s')} s", xlabel="elapsed (s)",
               ylabel="deg/s")
        ax.legend(fontsize=7, loc="upper right")
        ax = axes[i, 1]
        ax.plot(d["elapsed_s"], d["gyro_uncorrected_deg"], label="uncorrected")
        ax.plot(d["elapsed_s"], d["gyro_corrected_deg"], label="bias removed")
        ax.axhline(0, color="k", lw=0.8)
        ax.set(title="integrated heading (stationary reference = 0)", xlabel="elapsed (s)", ylabel="deg")
        ax.legend(fontsize=7)
        dur = d["elapsed_s"].iloc[-1]
        stat_rows.append(dict(
            file=f, role=role.get(f), warmup_s=float(meta.get("warmup_s", "nan")), samples=len(d),
            duration_s=round(dur, 2), median_dt_s=round(med, 5), gaps=n_gaps,
            mean_rate_dps=round(d["yaw_rate_dps"].mean(), 4), sd_rate_dps=round(d["yaw_rate_dps"].std(ddof=1), 4),
            final_uncorrected_deg=round(d["gyro_uncorrected_deg"].iloc[-1], 3),
            final_corrected_deg=round(d["gyro_corrected_deg"].iloc[-1], 3),
            corrected_drift_deg_per_min=round(d["gyro_corrected_deg"].iloc[-1] / dur * 60, 3)))
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "stationary_records.png"), dpi=120)
    stat_tab = pd.DataFrame(stat_rows)
    stat_tab.to_csv(os.path.join(args.out, "stationary_summary.csv"), index=False)
    print("\nStationary records (the calibration record's corrected drift is ~0 by construction;"
          " judge the bias on the evaluation records):")
    print(stat_tab.to_string(index=False))

    # ---- 3. turns: physical vs encoder vs gyro
    turn_files = [f for f in records if role.get(f) == "turn"]
    if not turn_files:
        print("\nNo turn records labelled yet.")
        return
    tinfo = trials.set_index("file")
    rows = []
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5))
    for f in turn_files:
        meta, df = records[f]
        d, n_gaps, _ = check_and_integrate(df, bias)
        ps, pf = tinfo.at[f, "physical_start_deg"], tinfo.at[f, "physical_final_deg"]
        phys = float(wrap(float(pf) - float(ps))) if pd.notna(ps) and pd.notna(pf) and str(ps) != "" else np.nan
        odom, gyro = d["odometry_deg"].iloc[-1], d["gyro_corrected_deg"].iloc[-1]
        # alternative: this trial's own bias from its still_before window (first 0.5 s skipped)
        pre = d[(d["phase"] == "still_before") & (d["controller_time_ms"] >= 500)]["yaw_rate_dps"]
        pre_bias = float(pre.mean()) if len(pre) else np.nan
        k0 = int(np.argmax(d["phase"].to_numpy() != "still_before"))
        w, dts, gap = d["yaw_rate_dps"].to_numpy(), d["dt_s"].to_numpy(), d["gap_before"].to_numpy()
        gyro_pre = float(sum((w[i - 1] - pre_bias) * dts[i] for i in range(max(k0, 1), len(d)) if not gap[i]))
        cond = meta.get("condition")
        rows.append(dict(file=f, direction=cond, turn_deg=float(meta.get("turn_deg", "nan")),
                         group=tinfo.at[f, "turn_group"], warmup_s=float(meta.get("warmup_s", "nan")), gaps=n_gaps,
                         reason=meta.get("stop_reason"), physical_change_deg=phys,
                         encoder_change_deg=round(odom, 2), gyro_change_deg=round(gyro, 2),
                         gyro_uncorrected_deg=round(d["gyro_uncorrected_deg"].iloc[-1], 2),
                         pre_bias_dps=round(pre_bias, 4), gyro_prebias_change_deg=round(gyro_pre, 2),
                         encoder_residual_deg=round(phys - odom, 2) if pd.notna(phys) else np.nan,
                         gyro_residual_deg=round(phys - gyro, 2) if pd.notna(phys) else np.nan,
                         gyro_prebias_residual_deg=round(phys - gyro_pre, 2) if pd.notna(phys) else np.nan))
        c = "C0" if cond == "anticlockwise" else "C3"
        axes[0].plot(d["elapsed_s"], d["gyro_corrected_deg"], color=c, lw=1, alpha=0.8)
        axes[0].plot(d["elapsed_s"], d["odometry_deg"], color=c, lw=1, ls="--", alpha=0.8)
        if pd.notna(phys):
            axes[0].plot(d["elapsed_s"].iloc[-1], phys, "k_", ms=14, mew=2)
    axes[0].set(title="Turns: gyro (solid) and encoder (dashed);\n black bar = measured final heading change",
                xlabel="elapsed (s)", ylabel="heading change (deg)")
    tab = pd.DataFrame(rows)
    tab.to_csv(os.path.join(args.out, "turn_summary.csv"), index=False)
    ok = tab.dropna(subset=["physical_change_deg"])
    for j, (key, mk) in enumerate([("encoder_residual_deg", "o"), ("gyro_residual_deg", "s")]):
        for k, (lab, g) in enumerate(ok.groupby(["direction", "group"])):
            axes[1].scatter(np.full(len(g), k + 0.15 * j), g[key], marker=mk,
                            color="C0" if lab[0] == "anticlockwise" else "C3",
                            label=f"{key.split('_')[0]}" if k == 0 else None)
    groups = [f"{a}\n{b}" for a, b in ok.groupby(["direction", "group"]).groups]
    axes[1].set_xticks(range(len(groups)))
    axes[1].set_xticklabels(groups, fontsize=8)
    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].set(title="Endpoint residual = physical - estimate", ylabel="deg")
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "turns.png"), dpi=120)
    print("\nTurns:")
    print(tab.to_string(index=False))
    if len(ok):
        print("\nResidual mean / sd by direction and turn group:")
        print(ok.groupby(["direction", "group"])[["encoder_residual_deg", "gyro_residual_deg", "gyro_prebias_residual_deg"]]
              .agg(["mean", "std", "count"]).round(2).to_string())
    print(f"\nFigures and tables in {os.path.relpath(args.out, ROOT)}/")


if __name__ == "__main__":
    main()
