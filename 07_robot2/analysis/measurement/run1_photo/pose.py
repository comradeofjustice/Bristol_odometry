import json, numpy as np, csv, sys, math
dots=json.load(open(sys.argv[1])); O=json.load(open("origin.json")); S=2.0
log=sys.argv[2]
design={1:(200,0,0),2:(200,160,180),3:(100,160,180),4:(100,160,90),5:(100,60,90),6:(100,60,180),7:(0,60,180),8:(-60,0,270),9:(-60,0,360),10:(0,0,360)}
def world(p): return np.array([(p[1]-O[1])/S,(p[0]-O[0])/S])
def wrap(a): return (a+180)%360-180
r=list(csv.DictReader(open(log)))
odo={}
for x in r:
    s=int(x['segment'])
    if 1<=s<=10: odo[s]=(float(x['x_mm']),float(x['y_mm']),math.degrees(float(x['theta_rad'])))
rows=[]
for k,(a,b) in dots.items():
    s=int(k); A=world(a); B=world(b); dth=design[s][2]
    best=None
    for PL,PR in [(A,B),(B,A)]:
        v=PL-PR; th=math.degrees(math.atan2(v[1],v[0]))-90
        if best is None or abs(wrap(th-dth))<abs(wrap(best[2]-dth)): best=(PL,PR,th)
    PL,PR,th=best; c=(PL+PR)/2
    ox,oy,oth=odo[s]
    rows.append(dict(seg=s,x=c[0],y=c[1],th=th,ox=ox,oy=oy,oth=oth,dx=design[s][0],dy=design[s][1],dth=dth))
    print(f"{s:2d} real ({c[0]:7.1f},{c[1]:7.1f}) {wrap(th):6.1f}° | odometry ({ox:7.1f},{oy:7.1f}) {wrap(oth):6.1f}° | real-odo dist {np.hypot(c[0]-ox,c[1]-oy):5.1f} mm, dθ {wrap(th-oth):6.1f}°")
json.dump(rows,open(sys.argv[3],"w"))
