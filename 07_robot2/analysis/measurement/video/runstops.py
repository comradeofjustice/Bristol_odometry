import sys,os;sys.path.insert(0,os.getcwd())
from stops2 import *
LOG=sys.argv[1]; OFFv=float(sys.argv[2]); SEED=json.load(open(sys.argv[3])) if len(sys.argv)>3 else None
r=list(csv.DictReader(open(LOG)))
end={};lm={};prev=None;odo={}
for x in r:
    s=int(x['segment']);c=(x['left_counts'],x['right_counts'])
    if prev and c!=prev: lm[s]=int(x['time_ms'])
    prev=c; end[s]=int(x['time_ms']); odo[s]=(float(x['x_mm']),float(x['y_mm']),math.degrees(float(x['theta_rad'])))
out={}
b0=match(frame(T0),C0,0,4,win=100); out['0']=[dict(t=-1,score=float(b0[0]),ang=0.0,u=float(b0[2]),v=float(b0[3]))]
prevpos=(b0[2],b0[3]); prevang=0
for s in range(1,11):
    ts=np.arange(lm[s]/1000+0.3,end[s]/1000-0.25+1e-6,0.25)
    ox,oy,oth=odo[s]
    if SEED: pred=(SEED[str(s)]['u'],SEED[str(s)]['v']); ac=SEED[str(s)]['img_ang']
    else: pred=w2i(ox,oy); ac=oth
    # coarse at middle frame
    tm=ts[len(ts)//2]; b=match(frame(tm+OFFv),pred,ac,35,win=200)
    L=[]
    for t in ts:
        bb=match(frame(t+OFFv),(b[2],b[3]),b[1],6,win=80)
        L.append(dict(t=float(t),score=float(bb[0]),ang=float(bb[1]),u=float(bb[2]),v=float(bb[3])))
    out[str(s)]=L
    print(s,[(round(l['score'],2),round(l['ang'],1),l['u'],l['v']) for l in L][::3],flush=True)
json.dump(out,open(sys.argv[4] if len(sys.argv)>4 else 'stopsg.json','w'))
