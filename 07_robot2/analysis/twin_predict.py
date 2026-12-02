import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '05_path_reproduction', 'twin'))
import json, math, numpy as np, pandas as pd
from dataclasses import replace
import twin as T, twin_robot2 as R
from reint import *
def stops_true(df):
    o=[]
    for s in range(1,11):
        x=df[df.segment==s].iloc[-1]; o.append((x.x_true_mm,x.y_true_mm,math.degrees(x.theta_true_rad)))
    return np.array(o)
def motion_durations(df):
    d=[]
    for s in range(1,11):
        x=df[df.segment==s]; c=x.left_counts.values+1j*x.right_counts.values
        ch=np.where(np.diff(c)!=0)[0]
        d.append((x.time_ms.values[ch[-1]+1]-x.time_ms.values[0])/1000 if len(ch) else np.nan)
    return d
if __name__=="__main__":
    runs=load(); out={}
    cal=T.MODELS['calibrated']; ref=T.MODELS['refit_t6']
    sims={}
    sims['r1_calibrated'],_=R.run(cal,kick=True,stiction=False)
    sims['r1_refit_t6'],_=R.run(ref,kick=True,stiction=False)
    r2=replace(cal,name='robot2',B=87.72,r=16.10)
    sims['r2_twin'],_=R.run(r2,kick=True,stiction=True)
    sims['r2_twin_refitgains'],_=R.run(replace(ref,name='robot2r',B=87.72,r=16.10),kick=True,stiction=True)
    # prediction for the calibrated firmware (robot-2 r, B also in the controller)
    sims['r2_twin_calibrated_fw'],_=R.run(r2,kick=True,stiction=True,ctrl_r=16.10,ctrl_B=87.72)
    for k,v in sims.items(): v.to_csv(os.path.join(HERE,'..','twin_runs',f'twin_{k}.csv'),index=False)
    real=np.array([c[['real_x_mm','real_y_mm','real_heading_deg']].values for _,_,c,_ in runs])
    for k,v in sims.items():
        P=stops_true(v); e=np.hypot(*(P[None,:,:2]-real[:,:,:2]).transpose(2,0,1)); h=wrap(P[None,:,2]-real[:,:,2])
        out[k]=dict(stops=P.round(1).tolist(),err_mean_per_stop=e.mean(0).round(1).tolist(),err_mean=float(e.mean()),err_max=float(e.max()),
                   head_err_mean_per_stop=h.mean(0).round(1).tolist(),durations=motion_durations(v))
        print(k,'mean err %.1f max %.1f end %.1f; head end %.1f'%(e.mean(),e.max(),e[:,-1].mean(),h[:,-1].mean()))
    # real durations
    rd=np.array([motion_durations(lg) for _,_,_,lg in runs])
    out['real_durations_mean']=rd.mean(0).round(2).tolist(); out['real_durations_sd']=rd.std(0,ddof=1).round(2).tolist()
    print('real dur',rd.mean(0).round(2),rd.sum(1).round(2))
    for k in sims: print(k,'dur',np.round(out[k]['durations'],2),round(np.nansum(out[k]['durations']),2))
    json.dump(out,open(os.path.join(HERE,'results_twin.json'),'w'),indent=1)
