import sys;sys.path.insert(0,'/tmp/v3');from trk import *
import json,csv
from scipy.optimize import least_squares
G=json.load(open('stops3g.json'))
truth={int(r['segment']):(float(r['real_x']),float(r['real_y']),float(r['real_heading'])) for r in csv.DictReader(open('/tmp/p3/run3_t11_measured.csv'))}
def best(s):
    L=G[str(s)]; m=max(l['score'] for l in L); good=[l for l in L if l['score']>m-0.03]
    return np.median([l['u'] for l in good]),np.median([l['v'] for l in good]),np.median([l['ang'] for l in good])
obs={s:best(s) for s in range(0,11)}
W={s:i2w(*obs[s][:2]) for s in obs}
w=lambda a:(a+180)%360-180
def poses(par):
    k,nx,ny=par; nad=np.array([nx,ny])
    corr=lambda p: nad+(p-nad)*(1-k)
    off=corr(W[0])  # start pose (0,0,0)
    out={}
    for s in range(1,11):
        th=math.radians(obs[s][2]); c,sn=math.cos(th),math.sin(th)
        p=corr(W[s])-np.array([c*off[0]-sn*off[1],sn*off[0]+c*off[1]])
        out[s]=(p[0],p[1],obs[s][2])
    return out
def res(par):
    P=poses(par); return np.concatenate([[P[s][0]-truth[s][0],P[s][1]-truth[s][1]] for s in range(1,11)])
nad0=i2w(540,960)
for k in [0.0,0.06]:
    r=res([k,*nad0]); print('k',k,'nadir=centre rms %.1f'%np.sqrt((r**2).mean()))
f=least_squares(res,[0.06,*nad0]); r=f.fun
print('fit k=%.3f nadir=(%.0f,%.0f) img centre=%s rms %.1f mm'%(f.x[0],f.x[1],f.x[2],np.round(nad0),np.sqrt((r**2).mean())))
f2=least_squares(lambda q:res([q[0],*nad0]),[0.06]); r2=f2.fun
print('fit k only=%.3f rms %.1f'%(f2.x[0],np.sqrt((r2**2).mean())))
P=poses([f2.x[0],*nad0])
for s in range(1,11):
    t=truth[s]; print(s,'video (%.1f,%.1f,%.1f)'%(P[s][0],P[s][1],w(P[s][2])),'pencil (%.1f,%.1f,%.1f)'%(t[0],t[1],w(t[2])),'err %.1f mm %.1f deg'%(np.hypot(P[s][0]-t[0],P[s][1]-t[1]),w(P[s][2]-t[2])))
json.dump(dict(k=float(f2.x[0]),nadir=list(map(float,nad0))),open('calib.json','w'))
