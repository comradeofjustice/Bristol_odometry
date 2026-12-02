#!/usr/bin/env python3
"""Three experiments of the group report: numbers (results_three.json) and Figures 3-5.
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
import twin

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
t1 = twin.run("refit_t6", checkpoint_pause_ms=0)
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
tw_r1 = pd.read_csv(os.path.join(R2, "twin_runs", "twin_r1_calibrated.csv"))          # robot-1 twin, kick + pauses
tw_r2 = pd.read_csv(os.path.join(R2, "twin_runs", "twin_r2_twin.csv"))                # re-identified robot 2, robot-1 firmware
tw_r2c = pd.read_csv(os.path.join(R2, "twin_runs", "twin_r2_twin_calibrated_fw.csv")) # re-identified robot 2, calibrated firmware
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
fig.tight_layout(pad=0.3); fig.savefig(os.path.join(HERE, "figures", "fig3_exp1.pdf")); plt.close(fig)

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
cp_fig(e2, tw_r2, "Twin (robot-2 physical $r,B$)", "Measured (5 runs)", os.path.join(HERE, "figures", "fig4_exp2_r2twin.pdf"), lab2, col="#7b3294")
lab3 = [("1", (2, -8), [1]), ("2", (4, 3), [2]), ("3,4", (-12, 5), [3]), ("5,6", (5, -6), [5]), ("7", (-3, 6), [7]), ("8,9", (-14, -9), [8]), ("10", (-4, 6), [10])]
cp_fig(e3, tw_r2c, "Twin (robot-2 $r,B$)", "Measured (3 runs)", os.path.join(HERE, "figures", "fig5_exp3.pdf"), lab3)
print("figures written")
