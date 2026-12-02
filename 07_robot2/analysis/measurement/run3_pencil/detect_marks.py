"""Rectify the run-3 sheet photo (4 sheet corners -> 2 px/mm) and list pencil-mark centroids in the start frame.
Usage: python3 detect_marks.py run3_t11_photo.png   (photo is in ../../../checkpoints/)
Corner pixels were read from the photo; mapping: bottom-right = sheet (0,0) (photo rotated 180 deg)."""
import sys, cv2, numpy as np
im = cv2.imread(sys.argv[1]); s = 4; O = (110.46, 151.34)          # origin on sheet (col, row) mm
src = np.float32([[1140, 2025], [63, 2025], [1145, 486], [57, 488]])
dst = np.float32([[0, 0], [420 * s, 0], [0, 594 * s], [420 * s, 594 * s]])
H = cv2.getPerspectiveTransform(src, dst)
g = cv2.cvtColor(cv2.warpPerspective(im, H, (420 * s, 594 * s)), cv2.COLOR_BGR2GRAY).astype(np.float32)
n = np.clip((g / cv2.GaussianBlur(g, (0, 0), 25) - 0.6) / 0.45 * 255, 0, 255).astype(np.uint8)
k, lab, st, cen = cv2.connectedComponentsWithStats((n < 120).astype(np.uint8), 8)
for i in range(1, k):
    x, y, w, h, a = st[i]
    if a < 15 or max(w, h) > 120: continue                          # drop specks and drawn axes
    X, Y = cen[i][1] / s - O[1], cen[i][0] / s - O[0]
    if -140 < X < 240 and -70 < Y < 250: print(round(X, 1), round(Y, 1), a)
