import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '05_path_reproduction', 'twin'))
import numpy as np, pandas as pd, glob, math
CPR=358.3; R0=16.36; B0=83.48
def wrap(a): return (a+180)%360-180
def load():
    runs=[]
    for f in sorted(glob.glob(os.path.join(HERE,'..','checkpoints','run*_measured.csv')), key=lambda p:int(p.split('run')[-1][0])):
        c=pd.read_csv(f); t=int(c.trial[0]); lg=pd.read_csv(glob.glob(os.path.join(HERE,'..','logs',f'path_robot2kick_t{t}_*.csv'))[0],comment='#')
        runs.append((int(c.run[0]),t,c,lg))
    return runs
def integrate(lg,r,B):
    mmc=2*math.pi*r/CPR
    L=lg.left_counts.values.astype(float); Rr=lg.right_counts.values.astype(float)
    dl=np.diff(L,prepend=0)*mmc; dr=np.diff(Rr,prepend=0)*mmc
    ds=(dl+dr)/2; dth=(dr-dl)/B
    th=np.cumsum(dth); thm=th-dth/2
    x=np.cumsum(ds*np.cos(thm)); y=np.cumsum(ds*np.sin(thm))
    return x,y,th
def at_stops(lg,r,B):
    x,y,th=integrate(lg,r,B); out=[]
    for s in range(1,11):
        i=np.where(lg.segment.values==s)[0][-1]; out.append((x[i],y[i],math.degrees(th[i])))
    return np.array(out)
def errors(c,P):
    real=c[['real_x_mm','real_y_mm']].values; hd=c.real_heading_deg.values
    pos=np.hypot(*(P[:,:2]-real).T); h=wrap(P[:,2]-hd); return pos,h
