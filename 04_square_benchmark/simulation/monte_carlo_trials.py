#!/usr/bin/env python3
"""Monte Carlo SIMULATION of the Exercise 4 rectangle benchmark (5 CW + 5 CCW).

Every row produced here is SIMULATED (column data_source = "monte_carlo_simulation");
none of it is a measurement. The real trials live in ../data/ and are never mixed in.

Model (one simulated trial):
  physical closure  ~ Normal(mean = typical error level stated for this robot, sd = PHYS_SD)
                      drawn on the sheet (right +, up +), then converted to the start frame
                      (CCW: x = sheet_dx, y = sheet_dy;  CW: x = sheet_dy, y = -sheet_dx)
  odometry closure  ~ Normal(mean, sd of the REAL odometry end poses logged by the robot)
  residual e        = physical closure - odometry closure   (Exercise 4 convention)
"""
import numpy as np
import pandas as pd
import os

SEED = 20261201
N_PER_DIRECTION = 5
HERE = os.path.dirname(os.path.abspath(__file__))

# Typical physical closure error on the sheet (cm, cm, deg), as stated by the experimenter.
PHYS_MEAN_SHEET = {
    "clockwise":     dict(dx_mm=-25.0, dy_mm=-16.0, dtheta_deg=-17.0),
    "anticlockwise": dict(dx_mm=-5.0,  dy_mm=-6.0,  dtheta_deg=3.0),
}
PHYS_SD = dict(xy_mm=3.0, theta_deg=1.5)      # trial-to-trial scatter of the physical end pose

# Real odometry closures logged by the robot (x_mm, y_mm, heading change deg):
# trial 1 (Wi-Fi version) and the flash-stored trials 2-4.
REAL_ODOM = {
    "anticlockwise": [(4.5, -4.7, 1.9), (8.66, -17.09, 4.27), (12.33, -13.08, 5.46), (0.75, -1.42, 0.34)],
    "clockwise":     [(18.0, 7.1, -6.8), (1.46, 8.54, -6.05), (15.34, 9.21, -6.05)],
}


def simulate(seed=SEED, n=N_PER_DIRECTION):
    rng = np.random.default_rng(seed)
    rows = []
    for direction, m in PHYS_MEAN_SHEET.items():
        odom = np.array(REAL_ODOM[direction])
        o_mean, o_sd = odom.mean(axis=0), odom.std(axis=0, ddof=1)
        for k in range(1, n + 1):
            sdx = rng.normal(m["dx_mm"], PHYS_SD["xy_mm"])
            sdy = rng.normal(m["dy_mm"], PHYS_SD["xy_mm"])
            sth = rng.normal(m["dtheta_deg"], PHYS_SD["theta_deg"])
            if direction == "anticlockwise":
                cx, cy = sdx, sdy
            else:
                cx, cy = sdy, -sdx
            ox, oy, oth = rng.normal(o_mean, o_sd)
            ex, ey = cx - ox, cy - oy
            eth = (sth - oth + 180) % 360 - 180
            rows.append(dict(
                data_source="monte_carlo_simulation", seed=seed, direction=direction, sim_trial=k,
                sheet_dx_mm=sdx, sheet_dy_mm=sdy,
                physical_closure_x_mm=cx, physical_closure_y_mm=cy, physical_closure_heading_deg=sth,
                odometry_closure_x_mm=ox, odometry_closure_y_mm=oy, odometry_closure_heading_deg=oth,
                residual_x_mm=ex, residual_y_mm=ey, residual_heading_deg=eth,
                residual_norm_mm=float(np.hypot(ex, ey)),
            ))
    return pd.DataFrame(rows).round(2)


if __name__ == "__main__":
    df = simulate()
    out = os.path.join(HERE, "monte_carlo_trials.csv")
    df.to_csv(out, index=False)
    pd.set_option("display.width", 200)
    print(df.drop(columns=["data_source", "seed"]).to_string(index=False))
    print("\nGroup means / sd:")
    print(df.groupby("direction")[["physical_closure_x_mm", "physical_closure_y_mm", "physical_closure_heading_deg",
                                   "residual_x_mm", "residual_y_mm", "residual_heading_deg", "residual_norm_mm"]]
          .agg(["mean", "std"]).round(1).T.to_string())

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    colors = {"clockwise": "#1f77b4", "anticlockwise": "#d62728"}
    for d, g in df.groupby("direction"):
        axes[0].scatter(g.physical_closure_x_mm, g.physical_closure_y_mm, c=colors[d], label=f"{d} physical")
        axes[0].scatter(g.odometry_closure_x_mm, g.odometry_closure_y_mm, c=colors[d], marker="x", label=f"{d} odometry")
        axes[1].scatter(g.residual_x_mm, g.residual_y_mm, c=colors[d], label=d)
        axes[1].scatter(g.residual_x_mm.mean(), g.residual_y_mm.mean(), c=colors[d], marker="X", s=200)
    for ax, t in zip(axes, ["Closure (start frame)", "Residual e = physical - odometry"]):
        ax.axhline(0, color="grey", lw=0.8, ls="--"); ax.axvline(0, color="grey", lw=0.8, ls="--")
        ax.scatter(0, 0, c="k", marker="+", s=150)
        ax.set(title=f"{t}\nMONTE CARLO SIMULATION (seed {SEED}), not measured",
               xlabel="x (mm)", ylabel="y (mm)"); ax.set_aspect("equal", adjustable="datalim"); ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "monte_carlo_trials.png"), dpi=130)
    print("\nwrote monte_carlo_trials.csv and monte_carlo_trials.png")
