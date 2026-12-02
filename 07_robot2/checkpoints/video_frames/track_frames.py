"""Re-measure the checkpoint poses of a video run from the saved frames (no video needed).
Usage: python3 track_frames.py run4_t12 [k]     (k = parallax factor: 0.037 run 2, 0.041 runs 3-5)
The submitted CSVs used the median over every frame of each 3 s pause; one frame per stop
reproduces them to about 1-2 mm / 1 deg."""
import sys, os, glob, json, math, cv2, numpy as np
d = sys.argv[1]; k = float(sys.argv[2]) if len(sys.argv) > 2 else (0.037 if d.startswith('run2') else 0.041)
P = json.load(open(os.path.join(d, 'video_params.json')))
img = np.float64(P['sheet_corners_px']); pap = np.float64([[0, 0], [420, 0], [0, 594], [420, 594]])
Hip, _ = cv2.findHomography(img, pap); O = np.array([111.33, 150.34])          # start origin on the sheet (mm)
def i2w(u, v):
    p = cv2.perspectiveTransform(np.float64([[[u, v]]]), Hip)[0, 0] - O; return np.array([p[1], p[0]])
def grad(g):
    g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), 1.5)
    m = np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)); return m / (cv2.GaussianBlur(m, (0, 0), 20) + 1)
R, C = 100, 72; mask = np.zeros((2 * C, 2 * C), np.uint8); cv2.circle(mask, (C, C), C, 255, -1)
files = sorted(glob.glob(os.path.join(d, 'stop*_t*.jpg')))
G0 = grad(cv2.imread(files[0], 0))
# robot centre in the start frame = image point of the start origin (+ small offset found by matching around it)
c0 = cv2.perspectiveTransform(np.float64([[[O[0], O[1]]]]), np.linalg.inv(Hip))[0, 0]
def match(G, pred, angs, win):
    x0, y0 = max(int(pred[0]) - win, 0), max(int(pred[1]) - win, 0); W = G[y0:y0 + 2 * win, x0:x0 + 2 * win]; best = None
    for a in angs:
        Tr = cv2.warpAffine(T, cv2.getRotationMatrix2D((R, R), a, 1.0), (2 * R, 2 * R))[R - C:R + C, R - C:R + C]
        res = cv2.matchTemplate(W, Tr, cv2.TM_CCORR_NORMED, mask=mask); _, mv, _, ml = cv2.minMaxLoc(res)
        if best is None or mv > best[0]: best = (mv, a, x0 + ml[0] + C, y0 + ml[1] + C)
    return best
# template centred on the robot at the start: locate the robot by its top-plate edges near the origin
u0, v0 = int(round(c0[0])), int(round(c0[1]))
T = G0[v0 - R:v0 + R, u0 - R:u0 + R]
nad = i2w(540, 960); corr = lambda p: nad + (p - nad) * (1 - k)
off = corr(i2w(u0, v0))
idx = json.load(open('frames_index.json')) if os.path.exists('frames_index.json') else []
print('stop,x_mm,y_mm,heading_deg,score')
for f in files[1:]:
    s = int(os.path.basename(f)[4:6])
    hint = [e for e in idx if e['file'].startswith(d) and e['stop'] == s]
    pred, a0 = ((hint[0]['u_px'], hint[0]['v_px']), hint[0]['angle_deg']) if hint else ((u0, v0), 0)
    b = match(grad(cv2.imread(f, 0)), pred, np.arange(a0 - 4, a0 + 4.01, 0.5), 110)
    th = math.radians(b[1]); p = corr(i2w(b[2], b[3])) - np.array([math.cos(th) * off[0] - math.sin(th) * off[1], math.sin(th) * off[0] + math.cos(th) * off[1]])
    print(f'{s},{p[0]:.1f},{p[1]:.1f},{b[1]:.1f},{b[0]:.2f}')
