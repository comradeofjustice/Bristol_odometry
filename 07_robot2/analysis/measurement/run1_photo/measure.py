import numpy as np, cv2, json, sys
rect=cv2.imread("rect.png"); g=cv2.cvtColor(rect,cv2.COLOR_BGR2GRAY).astype(float)
# local background normalisation (shadows)
bg=cv2.GaussianBlur(g,(0,0),15); n=g/bg
est=json.load(open(sys.argv[1]))
O=np.array(json.load(open("origin.json")))
out={}; vis=rect.copy()
for seg,pair in est.items():
    res=[]
    for (cx,cy) in pair:
        r=12; win=n[cy-r:cy+r+1,cx-r:cx+r+1]
        thr=np.percentile(win,4)
        ys,xs=np.nonzero(win<=thr)
        w=(thr-win[ys,xs]+1e-3)
        px=cx-r+np.sum(xs*w)/w.sum(); py=cy-r+np.sum(ys*w)/w.sum()
        res.append((px,py)); cv2.circle(vis,(int(round(px)),int(round(py))),5,(0,0,255),1)
    out[seg]=res
cv2.imwrite("vis.png",vis)
S=2.0
rows=[]
for seg,((ax,ay),(bx,by)) in out.items():
    # world: x=(row-O_row)/S, y=(col-O_col)/S
    pa=np.array([(ay-O[1])/S,(ax-O[0])/S]); pb=np.array([(by-O[1])/S,(bx-O[0])/S])
    rows.append((int(seg),pa,pb))
json.dump({k:[list(map(float,p)) for p in v] for k,v in out.items()},open("dots_px.json","w"))
for seg,pa,pb in sorted(rows,key=lambda r:r[0]):
    print(seg, np.round(pa,1), np.round(pb,1), "sep %.1f"%np.linalg.norm(pa-pb))
