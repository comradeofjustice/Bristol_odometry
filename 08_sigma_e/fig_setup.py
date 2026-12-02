"""Setup photo for the report: start frame of robot-2 run t16 (overhead video),
turned so that x (start heading) points right and y points up, as in the path figures.

Run:  python3 fig_setup.py   (writes figures/fig2_setup.pdf)
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
RUN = HERE.parent / "07_robot2/checkpoints/video_frames/cal1_t16"
plt.rcParams.update({"font.size": 8, "savefig.bbox": "tight", "savefig.dpi": 400, "pdf.fonttype": 42})

im = Image.open(RUN / "stop00_t10.00s.jpg")
W, H = im.size
corners = np.array(json.loads((RUN / "video_params.json").read_text())["sheet_corners_px"])
# sheet points (0,0),(420,0),(0,594),(420,594) mm -> pixels; start pose at (111.33, 150.34) mm on the sheet
ORIGIN_MM = np.array([111.33, 150.34])
(u00, v00), (u10, v10), (u01, v01), (u11, v11) = corners
sx = ((u10 - u00) + (u11 - u01)) / 2 / 420.0        # px per mm across the sheet
sy = ((v01 - v00) + (v11 - v10)) / 2 / 594.0        # px per mm along the sheet
u0 = u00 + ORIGIN_MM[0] * sx
v0 = v00 + ORIGIN_MM[1] * sy

# in the video frame x (start heading) points down and y points right;
# a 90 deg anticlockwise turn puts x to the right and y up
rot = im.rotate(90, expand=True)


def to_px(x_mm, y_mm):
    """Start-frame mm -> pixel of the rotated picture."""
    u = u0 + np.asarray(y_mm) * sx
    v = v0 + np.asarray(x_mm) * sy
    return v, (W - 1) - u


t = np.linspace(-np.pi / 2, np.pi / 2, 60)
t2 = np.linspace(np.pi / 2, np.pi, 40)
PX = np.r_[0, 200, 200 + 80 * np.cos(t), 100, 100, 100, 0, 60 * np.cos(t2), 0]
PY = np.r_[0, 0, 80 + 80 * np.sin(t), 160, 160, 60, 60, 60 * np.sin(t2), 0]

fig, ax = plt.subplots(figsize=(3.5, 2.2))
ax.imshow(rot)
ax.plot(*to_px(PX, PY), "--", color="0.15", lw=0.8)
ox, oy = to_px(0, 0)
for (dx, dy), label, off in (((100, 0), "+x", (-2, -9)), ((0, 100), "+y", (-12, -2))):
    ex, ey = to_px(dx, dy)
    ax.annotate("", xy=(ex, ey), xytext=(ox, oy), arrowprops=dict(arrowstyle="-|>", color="#c8102e", lw=1.2))
    ax.annotate(label, (ex, ey), xytext=off, textcoords="offset points", color="#c8102e", fontsize=8,
                ha="center", va="center")
ax.annotate("start (0, 0, 0°)", (ox, oy), xytext=(34, -17), textcoords="offset points", fontsize=7,
            ha="left", va="top")
ax.annotate("designed path", to_px(240, 158), xytext=(4, 4), textcoords="offset points", fontsize=7)
ax.annotate("594 × 420 mm sheet", to_px(-135, 292), fontsize=7, va="top")
ax.set_xlim(200, 1750)
ax.set_ylim(1079, 0)
ax.axis("off")
(HERE / "figures").mkdir(exist_ok=True)
fig.savefig(HERE / "figures/fig2_setup.pdf")
plt.close(fig)
print("origin px in the video frame:", round(u0, 1), round(v0, 1), "| px/mm:", round(sx, 3), round(sy, 3))
