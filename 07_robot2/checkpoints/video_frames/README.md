# Overhead camera images at the checkpoints

For every camera-measured run this folder holds the overhead image of the robot at each checkpoint
(full resolution, 1080 x 1920), from which the poses were measured:

| Folder | Run (log trial) | Video | video time - log time |
|---|---|---|---|
| `run2_t10/` | 2 (t10) | IMG_5599.mov | 14.82 s |
| `run3_t11/` | 3 (t11) | IMG_5600.mov | 13.21 s (run 3 also has pencil marks: `../run3_t11_photo.png`) |
| `run4_t12/` | 4 (t12) | IMG_5606.mov | 13.20 s |
| `run5_t13/` | 5 (t13) | IMG_5607.mov | 13.33 s |
| `cal1_t16/` | validation 1 (t16), calibrated firmware | IMG_5614.mov | 14.38 s |
| `cal2_t17/` | validation 2 (t17), calibrated firmware | IMG_5615.mov | 14.02 s |
| `cal3_t18/` | validation 3 (t18), calibrated firmware | IMG_5616.mov | 13.81 s |

* `stop00_t<..>s.jpg` = robot at the start pose (0, 0, 0 deg); `stopNN_t<..>s.jpg` = robot paused after segment NN
  (file name = video time). Each is the best-matching frame of that 3 s pause.
* `contact_sheet_*.jpg` = all 11 poses side by side, red dot = tracked robot centre, arrow = heading (towards the front sensors).
* `video_params.json` = sheet-corner pixels (for sheet points (0,0), (420,0), (0,594), (420,594) mm) and the time offset. `frames_index.json` = per frame: video and log
  time, match score, tracked pixel position and angle.
* `track_frames.py <folder>` re-measures the 10 checkpoint poses from these frames only .
  Checked: it reproduces the submitted `*_measured.csv` within 0.5 mm / 1 deg for runs 2, 4, 5 and t16-t18
  (the CSVs used the median over every frame of each pause). For run 3 it gives the video estimate,
  which differs from the pencil-mark CSV by 3.0 mm mean (5.4 mm max) - the video-method accuracy.
