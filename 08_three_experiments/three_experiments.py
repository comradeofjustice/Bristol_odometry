#!/usr/bin/env python3
"""Three experiments of the group report: numbers (results_three.json) and Figures 3-6.
All twin data come from the Processing Digital Twin: run
../05_path_reproduction/DigitalTwin_PathReproduction in Processing and press E (or start it
with TWIN_BATCH=1); it writes twin_runs/*.csv, which this script reads.
E1: robot 1, its own r,B     (end pose, 5 runs, ruler)   - ../05_path_reproduction/data/e1_robot1/
E2: robot 2, robot-1 r,B     (10 checkpoints, 5 runs)    - ../07_robot2/
E3: robot 2, robot-2 r,B     (10 checkpoints, 3 runs)    - ../07_robot2/
Run: python3 three_experiments.py   (numpy, pandas, matplotlib)
"""
import sys, os, json, math
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
E1 = os.path.join(ROOT, "05_path_reproduction", "data", "e1_robot1"); R2 = os.path.join(ROOT, "07_robot2")
sys.path.insert(0, os.path.join(ROOT, "05_path_reproduction", "twin"))
import twin   # only for the designed path (nominal_path)
PDE = os.path.join(ROOT, "05_path_reproduction", "DigitalTwin_PathReproduction", "twin_runs")
import glob

plt.rcParams.update({"font.size": 7, "axes.labelsize": 7, "legend.fontsize": 6, "xtick.labelsize": 6.5,
                     "ytick.labelsize": 6.5, "axes.titlesize": 7.5})
wrap = lambda a: (np.asarray(a, float) + 180) % 360 - 180
C_DES, C_TWIN, C_REAL = "0.45", "#d95f02", "#1f77b4"

design = np.array(twin.nominal_path(step_mm=2.0))[:, :2] if not isinstance(twin.nominal_path(), pd.DataFrame) else twin.nominal_path()[["x_mm","y_mm"]].to_numpy()

def checkpoints(df):
    P = np.array([[df[df.segment == s].iloc[-1][k] for k in ["x_true_mm", "y_true_mm", "theta_true_rad"]] for s in range(1, 11)])
    P[:, 2] = np.degrees(P[:, 2]); return P

R = {}
# ---------------------------------------------------------------- Exp 1
t1 = pd.read_csv(os.path.join(PDE, "e1_robot1.csv"))
m = pd.read_csv(os.path.join(E1, "trials_measured.csv")); ok = m[m.status == "ok"].copy()
e_tw = t1.iloc[-1]; tw_end = np.array([e_tw.x_true_mm, e_tw.y_true_mm, float(wrap(math.degrees(e_tw.theta_true_rad)))])
ok["e_twin"] = np.hypot(tw_end[0] - ok.measured_dx_mm, tw_end[1] - ok.measured_dy_mm)
ok["e_design"] = np.hypot(ok.measured_dx_mm, ok.measured_dy_mm)
ok["e_odom"] = np.hypot(ok.odom_x_mm - ok.measured_dx_mm, ok.odom_y_mm - ok.measured_dy_mm)
R["exp1"] = dict(n=len(ok), twin_end=tw_end.round(2).tolist(),
    real_end_mean=[ok.measured_dx_mm.mean(), ok.measured_dy_mm.mean(), ok.measured_dtheta_deg.mean()],
    real_end_sd=[ok.measured_dx_mm.std(), ok.measured_dy_mm.std(), ok.measured_dtheta_deg.std()],
    e_twin_mean=ok.e_twin.mean(), e_twin_min=ok.e_twin.min(), e_twin_max=ok.e_twin.max(),
    e_design_mean=ok.e_design.mean(), e_design_max=ok.e_design.max(),
    e_odom_mean=ok.e_odom.mean(), e_odom_max=ok.e_odom.max(),
    dtheta_twin_minus_real=float(tw_end[2] - ok.measured_dtheta_deg.mean()),
    dtheta_odom_minus_real=float((ok.odom_dtheta_deg - ok.measured_dtheta_deg).mean()),
    motion_s=[float(pd.read_csv(os.path.join(E1, f), comment="#").query("segment>=1 and segment<=10").time_ms.agg(lambda s: (s.max()-s.min())/1000)) for f in ok.log_file],
    twin_motion_s=float((t1.query("segment>=1 and segment<=10").time_ms.max() - t1.query("segment>=1 and segment<=10").time_ms.min())/1000))

# ---------------------------------------------------------------- Exp 2 / 3
A = pd.read_csv(os.path.join(R2, "robot2_checkpoints_measured_all.csv"))
e2 = A[A.firmware.str.startswith("robot-1")]; e3 = A[A.firmware.str.startswith("robot-2")]
tw_r1 = pd.read_csv(os.path.join(PDE, "e2_robot1_model.csv"))   # model keeps robot-1 r,B
tw_r2 = pd.read_csv(os.path.join(PDE, "e2_robot2.csv"))         # robot-2 physical r,B, robot-1 r,B in control code
tw_r2c = pd.read_csv(os.path.join(PDE, "e3_robot2.csv"))        # robot-2 r,B in control code and model
def errs(E, T):
    P = checkpoints(T); out = []
    for _, g in E.groupby("trial"):
        g = g.sort_values("segment")
        out.append(np.c_[np.hypot(P[:, 0] - g.real_x_mm, P[:, 1] - g.real_y_mm), wrap(P[:, 2] - g.real_heading_deg)])
    return np.array(out)        # run x checkpoint x (pos, heading)
def summ(E, T):
    e = errs(E, T); return dict(n=int(e.shape[0]), mean=float(e[:, :, 0].mean()), max=float(e[:, :, 0].max()),
        final=float(e[:, 9, 0].mean()), final_dtheta=float(e[:, 9, 1].mean()), per_cp=e[:, :, 0].mean(0).round(1).tolist())
R["exp2_twin_r1"] = summ(e2, tw_r1)
R["exp2_twin_r2_reidentified"] = summ(e2, tw_r2)
R["exp3_twin_r2_cal"] = summ(e3, tw_r2c)
def vs_design(E):
    d = np.hypot(E.real_x_mm - E.design_x_mm, E.real_y_mm - E.design_y_mm); f = E[E.segment == 10]
    return dict(mean=float(d.mean()), max=float(d.max()), final=float(np.hypot(f.real_x_mm, f.real_y_mm).mean()),
                final_heading=float(wrap(f.real_heading_deg).mean()),
                odom_gap_mean=float(np.hypot(E.real_x_mm - E.odom_x_mm, E.real_y_mm - E.odom_y_mm).mean()))
R["exp2_real_vs_design"] = vs_design(e2); R["exp3_real_vs_design"] = vs_design(e3)

def motion_s(df):
    """Sum over the 10 segments of the time from segment start to the last encoder change."""
    tot = 0.0
    for sg in range(1, 11):
        x = df[df.segment == sg]; c = x.left_counts.values + 1j * x.right_counts.values
        ch = np.where(np.diff(c) != 0)[0]
        if len(ch): tot += (x.time_ms.values[ch[-1] + 1] - x.time_ms.values[0]) / 1000
    return float(tot)
def seg_counts(df):
    return np.array([[df[df.segment == sg][k].iloc[-1] - df[df.segment == sg][k].iloc[0] for k in ("left_counts", "right_counts")] for sg in range(1, 11)])
e1_logs = [pd.read_csv(os.path.join(E1, f), comment="#") for f in ok.log_file]
k2_logs = [pd.read_csv(f, comment="#") for f in sorted(glob.glob(os.path.join(R2, "logs", "path_robot2kick_t*.csv")))]
tw_r2g = pd.read_csv(os.path.join(PDE, "e2_robot2_refit_gains.csv"))
R["timing"] = dict(e1_real_motion_s=[round(motion_s(d), 2) for d in e1_logs], e1_twin_motion_s=round(motion_s(t1), 2),
                   robot2_real_motion_s=[round(motion_s(d), 2) for d in k2_logs], robot2_twin_refit_gains_motion_s=round(motion_s(tw_r2g), 2),
                   robot2_twin_motion_s=round(motion_s(tw_r2), 2))
R["exp1"]["count_diff_twin_minus_real_max_abs_per_run"] = [int(np.abs(seg_counts(t1) - seg_counts(d)).max()) for d in e1_logs]
R["exp1"]["count_diff_mean_abs"] = float(np.mean([np.abs(seg_counts(t1) - seg_counts(d)).mean() for d in e1_logs]))
st = pd.read_csv(os.path.join(PDE, "e2_robot2_original_controller.csv")); od = pd.read_csv(os.path.join(PDE, "e2_robot2_original_controller_one_deadband.csv"))
R["stall_twin"] = dict(stiction_last_segment_reached=int(st[st.segment <= 10].segment.max()), one_deadband_last_segment_reached=int(od[od.segment <= 10].segment.max()))
json.dump(R, open(os.path.join(HERE, "results_three.json"), "w"), indent=1)
print(json.dumps(R, indent=1))

# ---------------------------------------------------------------- figures
def base(ax, tw, lab_tw, col=None):
    col = col or C_TWIN
    ax.plot(design[:, 0], design[:, 1], "--", color=C_DES, lw=1.0, label="Designed", zorder=1)
    d = tw[(tw.segment >= 1) & (tw.segment <= 10)]
    ax.plot(d.x_true_mm, d.y_true_mm, color=col, lw=1.2, label=lab_tw, zorder=2)
    ax.plot(0, 0, "k+", ms=7, mew=1, zorder=5)
    ax.set_aspect("equal"); ax.set_xlabel("x (mm), start heading"); ax.set_ylabel("y (mm)")
    ax.set_xlim(-105, 292); ax.set_ylim(-30, 212); ax.grid(True, lw=0.3, alpha=0.5)
def arrows(ax, x, y, th, L, **kw):
    th = np.radians(th); ax.quiver(x, y, L*np.cos(th), L*np.sin(th), angles="xy", scale_units="xy", scale=1, zorder=4, **kw)

# Fig 3: Exp 1
fig, ax = plt.subplots(figsize=(3.4, 2.3)); base(ax, t1, "Twin (robot-1 $r,B$)")
ax.scatter(ok.measured_dx_mm, ok.measured_dy_mm, s=10, color=C_REAL, zorder=3, label="Measured end pose (5 runs)")
ax.legend(loc="lower left", frameon=False, bbox_to_anchor=(-0.02, 1.0), ncol=3, columnspacing=0.9, handlelength=1.5, handletextpad=0.4, borderpad=0.1)
ins = ax.inset_axes([0.565, 0.385, 0.33, 0.31])
ins.plot(design[:, 0], design[:, 1], "--", color=C_DES, lw=0.9)
d = t1[(t1.segment >= 1) & (t1.segment <= 10)]; ins.plot(d.x_true_mm, d.y_true_mm, color=C_TWIN, lw=1.0)
ins.plot(0, 0, "k+", ms=8, mew=1); ins.plot(tw_end[0], tw_end[1], "o", color=C_TWIN, ms=3.5)
arrows(ins, [tw_end[0]], [tw_end[1]], [tw_end[2]], 4.5, color=C_TWIN, width=0.03, headwidth=3.5, headlength=4)
ins.scatter(ok.measured_dx_mm, ok.measured_dy_mm, s=12, color=C_REAL, zorder=3)
arrows(ins, ok.measured_dx_mm, ok.measured_dy_mm, ok.measured_dtheta_deg, 4.5, color=C_REAL, width=0.03, headwidth=3.5, headlength=4)
ins.set_xlim(-9, 9); ins.set_ylim(-6.5, 7.5); ins.set_aspect("equal"); ins.tick_params(labelsize=5.5, length=2)
ins.text(0.03, 0.95, "end (mm)", transform=ins.transAxes, fontsize=5.5, va="top"); ins.grid(True, lw=0.3, alpha=0.5)
ax.indicate_inset_zoom(ins, edgecolor="0.3", lw=0.6)
fig.tight_layout(pad=0.3); fig.savefig(os.path.join(HERE, "figures", "fig3_e1.pdf")); plt.close(fig)

def cp_fig(E, tw, lab_tw, lab_real, fname, labels, col=None):
    fig, ax = plt.subplots(figsize=(3.4, 2.3)); base(ax, tw, lab_tw, col)
    ax.scatter(E.real_x_mm, E.real_y_mm, s=7, color=C_REAL, zorder=3, label=lab_real, linewidths=0)
    mth = E.groupby("segment").apply(lambda g: np.degrees(np.arctan2(np.sin(np.radians(g.real_heading_deg)).mean(), np.cos(np.radians(g.real_heading_deg)).mean())))
    mx = E.groupby("segment")[["real_x_mm", "real_y_mm"]].mean()
    arrows(ax, mx.real_x_mm, mx.real_y_mm, mth.values, 22, color=C_REAL, width=0.006, headwidth=4, headlength=5)
    for txt, (dx, dy), segs in labels:
        p = mx.loc[segs[0]]; ax.annotate(txt, (p.real_x_mm, p.real_y_mm), xytext=(dx, dy), textcoords="offset points", fontsize=5.5, color="0.2")
    ax.legend(loc="lower left", frameon=False, bbox_to_anchor=(-0.02, 1.0), ncol=3, columnspacing=0.9, handlelength=1.5, handletextpad=0.4, borderpad=0.1)
    fig.tight_layout(pad=0.3); fig.savefig(fname); plt.close(fig)

lab2 = [("1", (2, -8), [1]), ("2", (4, 3), [2]), ("3,4", (-14, 5), [3]), ("5,6", (5, -7), [5]), ("7", (-3, 6), [7]), ("8,9", (-14, -9), [8]), ("10", (-11, 5), [10])]
# E2: same control code (robot-1 r,B) on a model with robot 2's physical r,B (purple)
cp_fig(e2, tw_r2, "Twin (robot-2 physical $r,B$)", "Measured (5 runs)", os.path.join(HERE, "figures", "fig4_e2.pdf"), lab2, col="#7b3294")
lab3 = [("1", (2, -8), [1]), ("2", (4, 3), [2]), ("3,4", (-12, 5), [3]), ("5,6", (5, -6), [5]), ("7", (-3, 6), [7]), ("8,9", (-14, -9), [8]), ("10", (-4, 6), [10])]
cp_fig(e3, tw_r2c, "Twin (robot-2 $r,B$)", "Measured (3 runs)", os.path.join(HERE, "figures", "fig5_e3.pdf"), lab3)

# Fig 6: stall in the 180 deg arc (segment 2), robot 2
fig, ax = plt.subplots(figsize=(3.4, 1.7))
def seg2(d):
    x = d[d.segment == 2]; return (x.time_ms - x.time_ms.iloc[0]) / 1000, x.left_counts - x.left_counts.iloc[0]
for i, d in enumerate(k2_logs):
    ax.plot(*seg2(d), color="#1b9e77", lw=1.0, label="Real, start-kick (5 runs)" if i == 0 else None)
for i, f in enumerate(sorted(glob.glob(os.path.join(R2, "logs", "path_robot2_t[34]_*.csv")))):
    ax.plot(*seg2(pd.read_csv(f, comment="#")), color="k", lw=1.6, label="Real, original controller (2 runs)" if i == 0 else None)
ax.plot(*seg2(od), color=C_TWIN, lw=1.2, ls=(0, (4, 2)), label="Twin, one deadband")
ax.plot(*seg2(st), color="#7b3294", lw=1.2, ls=(0, (1.5, 1.5)), label="Twin + stiction")
ax.set_xlabel("Time since start of segment 2 (s)"); ax.set_ylabel("Left (inner) wheel\ncounts"); ax.set_xlim(0, 10.2); ax.grid(True, lw=0.3, alpha=0.5)
ax.legend(fontsize=5.8, loc="lower right", bbox_to_anchor=(1.0, 0.07), handlelength=1.8)
fig.tight_layout(pad=0.3); fig.savefig(os.path.join(HERE, "figures", "fig6_stall.pdf")); plt.close(fig)
print("figures written")
