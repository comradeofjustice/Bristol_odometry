"""Motor-model error (sigma) and odometry error (e) of the path-reproduction runs.

For every run and every checkpoint k (end of segment k):
    sigma_k = g(n_ac) - g(n_tw)   real odometry pose minus twin odometry pose
    e_k     = P_measured - g(n_ac) measured pose minus real odometry pose
g(n) is the odometry of the control code applied to the encoder-count series;
the robot logs it (x_mm, y_mm, theta_rad) and the Processing twin writes the
same columns. Robot 1: end pose measured by hand (5 runs). Robot 2: ten
checkpoints measured from marks/video (3 runs, calibrated firmware).

Run:  python3 sigma_e.py      (writes results/ and figures/ next to this file)
"""
import glob
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "results"
FIG = HERE / "figures"
OUT.mkdir(exist_ok=True)
FIG.mkdir(exist_ok=True)
TWIN = ROOT / "05_path_reproduction/DigitalTwin_PathReproduction/twin_runs"
R1 = ROOT / "05_path_reproduction/data/e1_robot1"
R2 = ROOT / "07_robot2"

C1, C2, CM = "#1f77b4", "#7b3fa0", "#d95f02"   # twin robot 1, twin robot 2, measured
plt.rcParams.update({
    "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "savefig.bbox": "tight",
    "savefig.dpi": 400, "pdf.fonttype": 42, "xtick.direction": "out", "ytick.direction": "out",
})


def wrap(a):
    return (np.asarray(a, float) + 180.0) % 360.0 - 180.0


def read_log(path):
    df = pd.read_csv(path, comment="#")
    df = df[pd.to_numeric(df.time_ms, errors="coerce").notna()].astype(float)
    return df


COLS = ["x_mm", "y_mm", "theta_rad", "left_counts", "right_counts", "time_ms"]


def seg_end(df):
    """Row at the end of each of the 10 segments (pose when the segment has finished)."""
    return np.array([df[df.segment == s].iloc[-1][COLS].values for s in range(1, 11)], float)


def sigma_table(logs, twin, robot):
    T = seg_end(twin)
    t0_twin = twin[twin.segment == 1].time_ms.iloc[0]
    rows = []
    for trial, df in logs.items():
        A = seg_end(df)
        t0 = df[df.segment == 1].time_ms.iloc[0]      # start of the first segment
        for k in range(10):
            rows.append(dict(
                robot=robot, trial=trial, checkpoint=k + 1,
                odom_x=A[k, 0], odom_y=A[k, 1], odom_th=np.degrees(A[k, 2]),
                twin_x=T[k, 0], twin_y=T[k, 1], twin_th=np.degrees(T[k, 2]),
                sig_x=A[k, 0] - T[k, 0], sig_y=A[k, 1] - T[k, 1],
                sig_th=float(wrap(np.degrees(A[k, 2] - T[k, 2]))),
                dnL=A[k, 3] - T[k, 3], dnR=A[k, 4] - T[k, 4],
                t_real_s=(A[k, 5] - t0) / 1000.0, t_twin_s=(T[k, 5] - t0_twin) / 1000.0))
    return pd.DataFrame(rows)


# ------------------------------------------------------------------ data
meas1 = pd.read_csv(R1 / "trials_measured.csv")
meas1 = meas1[meas1.status == "ok"]                     # t13 did not finish the path
logs1 = {int(t): read_log(R1 / f"path_t{int(t)}.csv") for t in meas1.trial}
tw1 = pd.read_csv(TWIN / "e1_robot1.csv")

logs2 = {}
for p in sorted(glob.glob(str(R2 / "logs/path_robot2cal_t*.csv"))):
    logs2[int(re.search(r"_t(\d+)_", p).group(1))] = read_log(p)
meas2 = pd.concat([pd.read_csv(p) for p in sorted(glob.glob(str(R2 / "checkpoints/cal*_measured.csv")))])
tw2 = pd.read_csv(TWIN / "e3_robot2.csv")

tw2fit = pd.read_csv(TWIN / "e3_robot2_fit.csv")       # twin with motor gains measured on robot 2
S = pd.concat([sigma_table(logs1, tw1, 1), sigma_table(logs2, tw2, 2)])
S["sig_mm"] = np.hypot(S.sig_x, S.sig_y)

m1 = pd.DataFrame(dict(
    robot=1, trial=meas1.trial.astype(int), checkpoint=10,
    meas_x=meas1.measured_dx_mm, meas_y=meas1.measured_dy_mm, meas_th=meas1.measured_dtheta_deg))
m2 = pd.DataFrame(dict(
    robot=2, trial=meas2.trial, checkpoint=meas2.segment,
    meas_x=meas2.real_x_mm, meas_y=meas2.real_y_mm, meas_th=meas2.real_heading_deg))
D = S.merge(pd.concat([m1, m2]), on=["robot", "trial", "checkpoint"], how="left")
D["e_x"] = D.meas_x - D.odom_x
D["e_y"] = D.meas_y - D.odom_y
D["e_th"] = wrap(D.meas_th - D.odom_th)
D["e_mm"] = np.hypot(D.e_x, D.e_y)
D["tot_x"] = D.meas_x - D.twin_x
D["tot_y"] = D.meas_y - D.twin_y
D["tot_th"] = wrap(D.meas_th - D.twin_th)
D["tot_mm"] = np.hypot(D.tot_x, D.tot_y)
D.round(3).to_csv(OUT / "sigma_e_checkpoints.csv", index=False)

g = D.groupby(["robot", "checkpoint"])
summ = pd.DataFrame(dict(
    runs=g.trial.count(), sigma_mm=g.sig_mm.mean(), sigma_min=g.sig_mm.min(), sigma_max=g.sig_mm.max(),
    sigma_th_deg=g.sig_th.mean(), dn_left=g.dnL.mean(), dn_right=g.dnR.mean(),
    e_mm=g.e_mm.mean(), e_mean_x=g.e_x.mean(), e_mean_y=g.e_y.mean(),
    e_systematic_mm=np.hypot(g.e_x.mean(), g.e_y.mean()),
    e_random_sd_mm=np.sqrt(g.e_x.var() + g.e_y.var()),
    e_th_deg=g.e_th.mean(), e_th_sd=g.e_th.std(), total_mm=g.tot_mm.mean(),
    t_real_s=g.t_real_s.mean(), t_twin_s=g.t_twin_s.mean())).round(2)
summ.to_csv(OUT / "sigma_e_summary.csv")

# ------------------------------------------------------------------ numbers quoted in the report
lines = []
for r in (1, 2):
    d = D[D.robot == r]
    end = d[d.checkpoint == 10]
    m = d[d.e_mm.notna()]
    gg = m.groupby("checkpoint")
    lines += [
        f"ROBOT {r}: {d.trial.nunique()} runs",
        f"  sigma, all checkpoints: mean {d.sig_mm.mean():.1f} mm, max {d.sig_mm.max():.1f} mm, mean |heading| {d.sig_th.abs().mean():.1f} deg",
        f"  sigma, checkpoint 1: {d[d.checkpoint == 1].sig_mm.mean():.1f} mm; checkpoint 9: {d[d.checkpoint == 9].sig_mm.mean():.1f} mm; checkpoint 10: {end.sig_mm.mean():.1f} mm ({end.sig_mm.min():.1f}-{end.sig_mm.max():.1f}), heading {end.sig_th.mean():+.1f} deg",
        f"  count difference real-twin: mean |dn| left {d.dnL.abs().mean():.1f}, right {d.dnR.abs().mean():.1f}, max {max(d.dnL.abs().max(), d.dnR.abs().max()):.0f}",
        f"  sigma, checkpoint 10 mean vector ({end.sig_x.mean():+.1f}, {end.sig_y.mean():+.1f}) mm; between-run SD x {end.sig_x.std():.1f}, y {end.sig_y.std():.1f} mm",
        f"  path time: real {end.t_real_s.mean():.1f} s ({end.t_real_s.min():.1f}-{end.t_real_s.max():.1f}), twin {end.t_twin_s.mean():.1f} s",
        f"  e, measured points: n {len(m)}, mean {m.e_mm.mean():.1f} mm, max {m.e_mm.max():.1f} mm, heading mean {m.e_th.mean():+.1f} deg, mean |heading| {m.e_th.abs().mean():.1f} deg",
        f"  e, checkpoint 10: mean {end.e_mm.mean():.1f} mm ({end.e_mm.min():.1f}-{end.e_mm.max():.1f}); mean vector ({end.e_x.mean():+.1f}, {end.e_y.mean():+.1f}) mm = {np.hypot(end.e_x.mean(), end.e_y.mean()):.1f} mm; SD x {end.e_x.std():.1f}, y {end.e_y.std():.1f} mm; heading {end.e_th.mean():+.1f} +- {end.e_th.std():.1f} deg",
        f"  e split per checkpoint: systematic |mean| {np.hypot(gg.e_x.mean(), gg.e_y.mean()).mean():.1f} mm, random SD {np.sqrt(gg.e_x.var() + gg.e_y.var()).mean():.1f} mm",
        f"  measured - twin: checkpoint 10 mean {end.tot_mm.mean():.1f} mm ({end.tot_mm.min():.1f}-{end.tot_mm.max():.1f}), heading {end.tot_th.mean():+.1f} deg; all measured points mean {m.tot_mm.mean():.1f} mm, max {m.tot_mm.max():.1f} mm",
        f"  measured end pose: mean ({end.meas_x.mean():+.1f}, {end.meas_y.mean():+.1f}) mm, distance from start {np.hypot(end.meas_x, end.meas_y).mean():.1f} mm, heading {wrap(end.meas_th).mean():+.1f} deg",
        f"  twin end pose: ({end.twin_x.iloc[0]:+.1f}, {end.twin_y.iloc[0]:+.1f}) mm, heading {float(wrap(end.twin_th.iloc[0])):+.1f} deg",
        "",
    ]
F = sigma_table(logs2, tw2fit, 2)
F["sig_mm"] = np.hypot(F.sig_x, F.sig_y)
fe = F[F.checkpoint == 10]
be = D[(D.robot == 2) & (D.checkpoint == 10)]
b2 = D[D.robot == 2]
F.round(3).to_csv(OUT / "sigma_robot2_refitted_twin.csv", index=False)
lines += [
    "ROBOT 2, twin with motor gains measured on robot 2 (runs t9-t13) instead of robot-1 values",
    f"  sigma, all checkpoints: mean {F.sig_mm.mean():.1f} mm (was {b2.sig_mm.mean():.1f}), max {F.sig_mm.max():.1f} (was {b2.sig_mm.max():.1f}), mean |heading| {F.sig_th.abs().mean():.1f} deg (was {b2.sig_th.abs().mean():.1f})",
    f"  sigma, checkpoint 10: {fe.sig_mm.mean():.1f} mm (was {be.sig_mm.mean():.1f}); mean vector ({fe.sig_x.mean():+.1f}, {fe.sig_y.mean():+.1f}) = {np.hypot(fe.sig_x.mean(), fe.sig_y.mean()):.1f} mm (was {np.hypot(be.sig_x.mean(), be.sig_y.mean()):.1f})",
    f"  per checkpoint (mean): {F.groupby('checkpoint').sig_mm.mean().round(1).tolist()}",
    f"  count difference real-twin: mean |dn| left {F.dnL.abs().mean():.1f} (was {b2.dnL.abs().mean():.1f}), right {F.dnR.abs().mean():.1f} (was {b2.dnR.abs().mean():.1f})",
    f"  path time: real {fe.t_real_s.mean():.1f} s, twin {fe.t_twin_s.mean():.1f} s (was {be.t_twin_s.mean():.1f})",
    "",
]
(OUT / "numbers.txt").write_text("\n".join(lines))
print("\n".join(lines))

# ------------------------------------------------------------------ figures
t = np.linspace(-np.pi / 2, np.pi / 2, 60)
t2 = np.linspace(np.pi / 2, np.pi, 40)
PX = np.r_[0, 200, 200 + 80 * np.cos(t), 100, 100, 100, 0, 60 * np.cos(t2), 0]
PY = np.r_[0, 0, 80 + 80 * np.sin(t), 160, 160, 60, 60, 60 * np.sin(t2), 0]


def base_path(ax, logs, twin, colour):
    ax.plot(PX, PY, "--", color="0.35", lw=0.8, label="designed path", zorder=1)
    for i, df in enumerate(logs.values()):
        ax.plot(df.x_mm, df.y_mm, color="0.62", lw=0.5, zorder=2,
                label="real odometry $g(n^{ac})$, each run" if i == 0 else None)
    ax.plot(twin.x_mm, twin.y_mm, color=colour, lw=1.1, label="twin $g(n^{tw})$", zorder=3)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_xlim(-85, 305)
    ax.set_ylim(-32, 182)


def save(fig, name):
    fig.savefig(FIG / f"{name}.pdf")
    plt.close(fig)


# Figure: robot 1, end pose only
fig, ax = plt.subplots(figsize=(3.5, 2.5))
base_path(ax, logs1, tw1, C1)
e1 = D[(D.robot == 1) & (D.checkpoint == 10)]
ax.plot(e1.meas_x, e1.meas_y, "o", ms=2.5, mfc="none", mec=CM, mew=0.8, zorder=5, label="measured end pose")
ins = ax.inset_axes([0.515, 0.27, 0.30, 0.44])
ins.plot(PX, PY, "--", color="0.35", lw=0.8)
ins.plot(tw1.x_mm, tw1.y_mm, color=C1, lw=1.0)
ins.plot(e1.odom_x, e1.odom_y, "x", ms=4, color="0.35", mew=0.9)
ins.plot(e1.twin_x.iloc[0], e1.twin_y.iloc[0], "s", ms=4, color=C1)
ins.plot(e1.meas_x, e1.meas_y, "o", ms=4, mfc="none", mec=CM, mew=1.0)
ax.plot([], [], "x", ms=4, color="0.35", mew=0.9, label="odometry end pose")
ax.plot([], [], "s", ms=3.5, color=C1, label="twin end pose")
ins.quiver(e1.meas_x, e1.meas_y, np.cos(np.radians(e1.meas_th)), np.sin(np.radians(e1.meas_th)),
           color=CM, scale=7, width=0.012, zorder=4)
ins.quiver([e1.twin_x.iloc[0]], [e1.twin_y.iloc[0]], [np.cos(np.radians(e1.twin_th.iloc[0]))],
           [np.sin(np.radians(e1.twin_th.iloc[0]))], color=C1, scale=7, width=0.012, zorder=4)
ins.set_xlim(-11, 11)
ins.set_ylim(-9, 11)
ins.set_aspect("equal")
ins.set_xticks([-10, 0, 10])
ins.set_yticks([-5, 0, 5, 10])
ins.yaxis.tick_right()
ins.tick_params(labelsize=6, length=2)
for s in ("top", "right"):
    ins.spines[s].set_visible(True)
ins.set_title("end of path (mm)", fontsize=7, pad=2)
ax.indicate_inset_zoom(ins, edgecolor="0.4", lw=0.6)
ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.22), ncol=2, columnspacing=1.0, handlelength=1.6)
save(fig, "fig3_robot1")

# Figure: robot 2, ten checkpoints
fig, ax = plt.subplots(figsize=(3.5, 2.5))
base_path(ax, logs2, tw2, C2)
d2 = D[D.robot == 2]
ax.plot(d2.meas_x, d2.meas_y, "o", ms=2.8, mfc="none", mec=CM, mew=0.8, zorder=5,
        label="measured pose (arrow: heading)")
ax.quiver(d2.meas_x, d2.meas_y, np.cos(np.radians(d2.meas_th)), np.sin(np.radians(d2.meas_th)),
          color=CM, scale=17, width=0.005, zorder=4)
for text, (x, y) in {"1": (200, -22), "2": (200, 172), "3,4": (118, 142), "5,6": (120, 44),
                     "7": (2, 72), "8,9": (-30, -20), "10": (16, 12)}.items():
    ax.text(x, y, text, fontsize=7, ha="center", va="center", color="0.15")
ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.22), ncol=2, columnspacing=1.0, handlelength=1.6)
save(fig, "fig4_robot2")

# Figure: sigma and e at the checkpoints, distance (top) and heading (bottom)
fig, axs = plt.subplots(2, 2, figsize=(3.5, 2.9), sharex=True, sharey="row")
k = np.arange(1, 11)


def bars(ax, grp, dx, fmt, colour, label):
    mean = grp.mean()
    ax.errorbar(mean.index + dx, mean, yerr=[mean - grp.min(), grp.max() - mean], fmt=fmt,
                ms=2.8, lw=0.9, color=colour, capsize=1.5, elinewidth=0.7, label=label)


for col, (r, c, title) in enumerate(((1, C1, "Robot 1 (5 runs)"), (2, C2, "Robot 2 (3 runs)"))):
    d = D[D.robot == r]
    m = d[d.e_mm.notna()]
    line = "-" if r == 2 else ""
    top, bot = axs[0, col], axs[1, col]
    bars(top, d.groupby("checkpoint").sig_mm, -0.14, "s-", c, r"$\sigma$ (motor model)")
    bars(top, m.groupby("checkpoint").e_mm, 0.14, "o" + line, CM, "$e$ (odometry)")
    if r == 2:      # same runs against the twin with motor gains measured on robot 2
        gf = F.groupby("checkpoint").sig_mm.mean()
        top.plot(gf.index, gf.values, "--", color="0.35", lw=0.9, label=r"$\sigma$, measured gains")
    top.set_title(title, loc="left")
    top.set_ylim(0, 17)
    top.set_yticks([0, 5, 10, 15])
    top.legend(loc="upper left", handlelength=1.4, borderpad=0.1)
    bot.axhline(0, color="0.6", lw=0.6)
    bars(bot, d.groupby("checkpoint").sig_th, -0.14, "s-", c, r"$\sigma_\theta$")
    bars(bot, m.groupby("checkpoint").e_th, 0.14, "o" + line, CM, r"$e_\theta$")
    bot.set_ylim(-6, 4)
    bot.set_xticks(k)
    bot.set_xlabel("checkpoint")
    bot.legend(loc="lower left", handlelength=1.4, borderpad=0.1, ncol=2, columnspacing=0.8)
axs[0, 0].set_ylabel("distance (mm)")
axs[1, 0].set_ylabel("heading error (°)")
fig.align_ylabels(axs[:, 0])
fig.subplots_adjust(wspace=0.08, hspace=0.12)
save(fig, "fig5_sigma_e")
print("figures written to", FIG.name)
