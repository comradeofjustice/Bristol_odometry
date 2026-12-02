# Physical checkpoint measurement (robot 2)

The robot pauses 3 s after every segment (`CHECKPOINT_PAUSE_MS = 3000`). Its pose at each pause was measured
in the start frame (x = start heading, y = left, heading anticlockwise, mm / deg). Results: `../../checkpoints/run<k>_t<trial>_measured.csv`.

| Run (log trial) | Ground truth | Scripts |
|---|---|---|
| 1 (t9)  | pencil marks at the outer tyre edges, photographed; homography from the 4 sheet corners + seams | `run1_photo/` |
| 3 (t11) | pencil marks (photo) **and** overhead video; the marks calibrate the video method | `run3_pencil/`, `video/fit_calibration.py` |
| 2, 4, 5 (t10, t12, t13) | overhead video only (phone fixed above the sheet) | `video/` |
| validation 1-3 (t16-t18), calibrated firmware | overhead video only; offsets 14.38 / 14.02 / 13.81 s, k = 0.041 | `video/`, `../../checkpoints/video_frames/track_frames.py` |

Pose from two wheel marks: midpoint = axle centre, heading = wheel-axis direction + 90 deg (sign chosen nearest the
design heading). Check: mark spacing 93.7-96.7 mm against the 94 mm outer tyre width.

Video: sheet homography from its 4 corners (`corners.py`); video-log time offset from the robot's motion in
segment 1 (run2 14.82 s, run3 13.21 s, run4 13.20 s, run5 13.33 s); every frame inside each pause is matched with a
rotated edge-gradient template of the robot top taken at the start pose (`stops2.py`, `runstops.py`; results
`track_run*.json`); parallax of the robot top p = nadir + (p_img - nadir)(1 - k), nadir = image centre,
k = 0.041 (runs 3-5) and 0.037 (run 2, camera 10 % further away, scaled by sheet size in pixels) (`posevid.py`, `mkcsv.py`).
Leave-one-stop-out accuracy against the run-3 pencil marks: 3.0 mm mean / 5.2 mm max, 1.2 deg mean / 2.3 deg max.

The scripts in `video/` were run on the original videos in a scratch folder (paths at the top of each script).
The camera image of every checkpoint, contact sheets and a script that re-measures the poses from those
images are in `../../checkpoints/video_frames/` (see its README).
`track_run*.json` keep every per-frame match of the original tracking.
