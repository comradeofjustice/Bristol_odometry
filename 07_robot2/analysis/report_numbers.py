"""Report numbers: turn ratio (Section 4) and Table 2 of the group report: twin (or odometry) minus measured pose at the 10 checkpoints.

Columns: mean position error over runs and checkpoints, position error at checkpoint 10,
final heading error (mean over runs). Rows 1-4 are scored against runs 1-5 (robot-1 r,B in the
firmware); row 5 against the calibrated-firmware runs cal1-3 (robot-2 r,B in the firmware).
Run after twin_predict.py and figs.py:  python3 report_numbers.py
"""
import os, sys, glob
import numpy as np, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '05_path_reproduction', 'twin'))
sys.path.insert(0, HERE)
import json
import twin as T, twin_robot2 as R

CK = os.path.join(HERE, '..', 'checkpoints')
TW = os.path.join(HERE, '..', 'twin_runs')
wrap = lambda a: (a + 180.0) % 360.0 - 180.0

def load(pattern):
    return np.array([pd.read_csv(f)[['real_x_mm', 'real_y_mm', 'real_heading_deg']].values
                     for f in sorted(glob.glob(os.path.join(CK, pattern)))])

def stops(df):
    P = np.array([[df[df.segment == s].iloc[-1][k] for k in ('x_true_mm', 'y_true_mm', 'theta_true_rad')]
                  for s in range(1, 11)])
    P[:, 2] = np.degrees(P[:, 2]); return P

def score(P, real):
    e = np.hypot(P[None, :, 0] - real[:, :, 0], P[None, :, 1] - real[:, :, 1])
    return e.mean(), e[:, -1].mean(), wrap(P[-1, 2] - real[:, -1, 2]).mean()

runs, cal = load('run*_measured.csv'), load('cal*_measured.csv')
course, _ = R.run(T.MODELS['course'], kick=True, stiction=False)   # supplied twin: B=90, r=16
A = json.load(open(os.path.join(HERE, 'results_analysis.json')))
rows = [
    ('Supplied twin (90, 16.00)', score(stops(course), runs)),
    ('Robot-1 twin (83.48, 16.36)', score(stops(pd.read_csv(os.path.join(TW, 'twin_r1_calibrated.csv'))), runs)),
    ('Robot odometry (83.48, 16.36)', (A['odo_err_mean'], A['odo_err_end'], A['odo_head_end'])),
    ('Robot-2 twin + stiction (87.72, 16.10)', score(stops(pd.read_csv(os.path.join(TW, 'twin_r2_twin.csv'))), runs)),
    ('Robot-2 twin, calibrated firmware', score(stops(pd.read_csv(os.path.join(TW, 'twin_r2_twin_calibrated_fw.csv'))), cal)),
]
print(f"{'Prediction (B, r in mm)':40s} {'mean e':>7s} {'final e':>8s} {'final dθ':>9s}")
for name, (m, f, h) in rows:
    print(f"{name:40s} {m:7.1f} {f:8.1f} {h:+8.1f}°")

# Turn ratio (Section 4): measured heading change / encoder-odometry heading change, turning segments only
DESIGN_TURN = [0, 180, 0, -90, 0, 90, 0, 90, 90, 0]       # deg per segment (twin.PATH)
ratios = {}
for f in sorted(glob.glob(os.path.join(CK, 'run*_measured.csv'))):
    d = pd.read_csv(f)
    rh = np.r_[0.0, d.real_heading_deg.values]; oh = np.r_[0.0, d.odom_heading_deg.values]
    for s, t in enumerate(DESIGN_TURN):
        if t == 0: continue
        do = t + wrap(oh[s + 1] - oh[s] - t); dr = t + wrap(rh[s + 1] - rh[s] - t)
        ratios.setdefault(s + 1, []).append((dr / do, do, dr))
seg_mean = [np.mean([x[0] for x in v]) for v in ratios.values()]
print(f"\nTurn ratio over {len(ratios)} turning segments x 5 runs: mean {np.mean(seg_mean):.3f}, "
      f"SD between segments {np.std(seg_mean, ddof=1):.3f}")
for s, v in ratios.items():
    print(f"  segment {s}: odometry {np.mean([x[1] for x in v]):6.1f} deg, measured {np.mean([x[2] for x in v]):6.1f} deg")

# Timing (Section 4b): total motion time per real run vs twin predictions (results_twin.json)
import twin_predict as TP
tot = [float(np.nansum(TP.motion_durations(lg))) for _, _, _, lg in TP.load()]
Tj = json.load(open(os.path.join(HERE, 'results_twin.json')))
print(f"\nMotion time, real runs 1-5: {', '.join(f'{t:.2f}' for t in tot)} s, median {np.median(tot):.1f} s")
for k in ('r1_refit_t6', 'r1_calibrated'):
    p = float(np.nansum(Tj[k]['durations'])); print(f"  twin {k}: {p:.1f} s ({100 * (p / np.median(tot) - 1):+.0f} %)")
