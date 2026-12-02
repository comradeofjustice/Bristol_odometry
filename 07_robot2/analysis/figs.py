import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '05_path_reproduction', 'twin'))
import json, math, glob, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from scipy.optimize import least_squares
import twin as T, twin_robot2 as R
from reint import *
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8,'axes.linewidth':0.6,'axes.edgecolor':'#666666',
  'xtick.color':'#444444','ytick.color':'#444444','axes.labelcolor':'#191919','legend.frameon':False,
  'axes.spines.top':False,'axes.spines.right':False,'grid.color':'#e6e6e6','grid.linewidth':0.5})
ORANGE,BLUE,AQUA,GREY,INK='#f47230','#257de0','#00b894','#9c9c9c','#191919'
W=3.35  # column width in inches (~85 mm)
runs=load(); res={}
real=np.array([c[['real_x_mm','real_y_mm','real_heading_deg']].values for _,_,c,_ in runs])
sim={k:pd.read_csv(os.path.join(HERE,'..','twin_runs',f'twin_{k}.csv')) for k in ['r1_calibrated','r2_twin','r2_twin_calibrated_fw']}
# validation runs with robot-2 r, B in the firmware (Path_Reproduction_Robot2_Calibrated, trials t16-t18)
cal=[pd.read_csv(f) for f in sorted(glob.glob(os.path.join(HERE,'..','checkpoints','cal*_measured.csv')))]
realc=np.array([c[['real_x_mm','real_y_mm','real_heading_deg']].values for c in cal])
DES=np.array([(200,0,0),(200,160,180),(100,160,180),(100,160,90),(100,60,90),(100,60,180),(0,60,180),(-60,0,270),(-60,0,360),(0,0,360)],float)
# ---------- LOO re-identification ----------
def rr(p,sub):
    return np.concatenate([(at_stops(lg,*p)[:,:2]-c[['real_x_mm','real_y_mm']].values).ravel() for _,_,c,lg in sub])
loo_pos=[];loo_h=[];loo_par=[]
for k,t,c,lg in runs:
    p=least_squares(rr,[16.36,85],args=([q for q in runs if q[0]!=k],)).x; loo_par.append(p)
    pe,he=errors(c,at_stops(lg,*p)); loo_pos.append(pe); loo_h.append(he)
loo_pos=np.array(loo_pos); loo_h=np.array(loo_h)
odo_pos=np.array([errors(c,at_stops(lg,R0,B0))[0] for _,_,c,lg in runs]); odo_h=np.array([errors(c,at_stops(lg,R0,B0))[1] for _,_,c,lg in runs])
pall=least_squares(rr,[16.36,85],args=(runs,)).x
def twin_err(df):
    P=np.array([[df[df.segment==s].iloc[-1][k] for k in ['x_true_mm','y_true_mm','theta_true_rad']] for s in range(1,11)]); P[:,2]=np.degrees(P[:,2])
    return np.hypot(*(P[None,:,:2]-real[:,:,:2]).transpose(2,0,1)), wrap(P[None,:,2]-real[:,:,2])
e1,h1=twin_err(sim['r1_calibrated']); e2,h2=twin_err(sim['r2_twin'])
res.update(loo_params=np.array(loo_par).round(3).tolist(), all_fit=pall.round(3).tolist(),
  odo_err_mean=float(odo_pos.mean()), odo_err_end=float(odo_pos[:,-1].mean()), odo_err_max=float(odo_pos.max()),
  odo_head_end=float(odo_h[:,-1].mean()),
  loo_err_mean=float(loo_pos.mean()), loo_err_max=float(loo_pos.max()), loo_err_end=float(loo_pos[:,-1].mean()), loo_head_absmean=float(abs(loo_h).mean()),
  twin1_err_mean=float(e1.mean()), twin1_err_max=float(e1.max()), twin1_err_end=float(e1[:,-1].mean()), twin1_head_end=float(h1[:,-1].mean()),
  twin2_err_mean=float(e2.mean()), twin2_err_max=float(e2.max()), twin2_err_end=float(e2[:,-1].mean()), twin2_head_absmean=float(abs(h2).mean()),
  real_end_sd_mm=float(np.sqrt(real[:,-1,0].var(ddof=1)+real[:,-1,1].var(ddof=1))),
  real_stop_spread_mean=float(np.mean([np.sqrt(real[:,s,0].var(ddof=1)+real[:,s,1].var(ddof=1)) for s in range(10)])),
  odo_per_stop=odo_pos.mean(0).round(1).tolist(), loo_per_stop=loo_pos.mean(0).round(1).tolist(),
  twin1_per_stop=e1.mean(0).round(1).tolist(), twin2_per_stop=e2.mean(0).round(1).tolist())
def vs_design(A):
    return np.hypot(*(A[:,:,:2]-DES[None,:,:2]).transpose(2,0,1)), wrap(A[:,:,2]-DES[None,:,2])
eb,hb=vs_design(real); ea,ha=vs_design(realc)
tw=sim['r2_twin_calibrated_fw']; PT=np.array([[tw[tw.segment==s].iloc[-1][k] for k in ['x_true_mm','y_true_mm','theta_true_rad']] for s in range(1,11)]); PT[:,2]=np.degrees(PT[:,2])
et=np.hypot(*(PT[:,:2]-DES[:,:2]).T)
odoc=np.array([np.hypot(*(c[['real_x_mm','real_y_mm']].values-c[['odom_x_mm','odom_y_mm']].values).T) for c in cal])
res.update(design_err_before_mean=float(eb.mean()), design_err_before_end=float(eb[:,-1].mean()), head_before_end=float(hb[:,-1].mean()),
  design_err_after_mean=float(ea.mean()), design_err_after_max=float(ea.max()), design_err_after_end=float(ea[:,-1].mean()), head_after_end=float(ha[:,-1].mean()),
  design_err_after_per_run_mean=ea.mean(1).round(1).tolist(), design_err_after_per_run_end=ea[:,-1].round(1).tolist(),
  twin_pred_after_mean=float(et.mean()), twin_pred_after_end=float(et[-1]),
  odo_gap_after_mean=float(odoc.mean()), odo_gap_after_max=float(odoc.max()),
  twin_pred_vs_real_after_mean=float(np.hypot(*(PT[None,:,:2]-realc[:,:,:2]).transpose(2,0,1)).mean()))
# ---------- Fig 3: trajectories (top view: x to the right = start heading, y up) ----------
fig,ax=plt.subplots(figsize=(W,2.75))
nom=T.nominal_path()
ax.plot(nom.x_mm,nom.y_mm,color=GREY,lw=1.0,ls=(0,(4,2)),label='Designed path',zorder=1)
for k,col,lab in [('r1_calibrated',ORANGE,'Twin, robot-1 $r,B$'),('r2_twin',BLUE,'Twin, robot-2 $r,B$ (robot-1 $r,B$ in firmware)')]:
    d=sim[k]; d=d[(d.segment>=1)&(d.segment<=10)]; ax.plot(d.x_true_mm,d.y_true_mm,color=col,lw=1.2,label=lab,zorder=2)
for i in range(5):
    ax.scatter(real[i,:,0],real[i,:,1],s=9,facecolor='white',edgecolor=INK,lw=0.7,zorder=4,label='Real, robot-1 $r,B$ in firmware (5 runs)' if i==0 else None)
for i in range(len(cal)):
    ax.scatter(realc[i,:,0],realc[i,:,1],s=11,marker='D',color=AQUA,edgecolor='white',lw=0.4,zorder=6,label='Real, robot-2 $r,B$ in firmware (3 runs)' if i==0 else None)
m=real.mean(0); m[:,2]=DES[:,2]+wrap(real[:,:,2]-DES[None,:,2]).mean(0)
for s_ in range(10):
    th=math.radians(m[s_,2]); ax.annotate('',xy=(m[s_,0]+20*math.cos(th),m[s_,1]+20*math.sin(th)),xytext=(m[s_,0],m[s_,1]),arrowprops=dict(arrowstyle='-|>',lw=0.6,color=INK,mutation_scale=6),zorder=5)
offs={1:(6,-14),2:(-8,12),3:(-14,10),5:(-8,-14),7:(-6,12),8:(-16,10),10:(-14,-10)}
lab={1:'1',2:'2',3:'3,4',5:'5,6',7:'7',8:'8,9',10:'10'}
for s_ in lab: ax.text(m[s_-1,0]+offs[s_][0],m[s_-1,1]+offs[s_][1],lab[s_],fontsize=7,color=INK,ha='center',va='center')
ax.plot(0,0,marker='s',ms=4,color=INK,zorder=3); ax.text(8,-24,'start',fontsize=7,ha='left')
ax.set_xlabel('x (mm), start heading'); ax.set_ylabel('y (mm)'); ax.set_aspect('equal'); ax.grid(True)
ax.legend(loc='lower center',bbox_to_anchor=(0.5,1.0),handlelength=1.6,ncol=2,borderaxespad=0.2,columnspacing=0.8,fontsize=5.8)
ax.set_xlim(-135,295); ax.set_ylim(-45,235)
fig.savefig(os.path.join(HERE,'..','figures','fig3_paths.pdf'),bbox_inches='tight',pad_inches=0.02); plt.close(fig)
# ---------- Fig 4: error per stop ----------
fig,(a1,a2)=plt.subplots(2,1,figsize=(W,2.9),sharex=True,gridspec_kw=dict(height_ratios=[1.6,1]))
x=np.arange(1,11)
for E,H,col,lab,dx in [(e1,h1,ORANGE,'Twin, robot-1 $r,B$',-0.2),(e2,h2,BLUE,'Twin, robot-2 $r,B$ + stiction',0.0),(loo_pos,loo_h,AQUA,'Odometry, robot-2 $r,B$ (LOO)',0.2)]:
    for i in range(5): a1.scatter(x+dx,E[i],s=4,color=col,alpha=0.55,lw=0); a2.scatter(x+dx,H[i],s=4,color=col,alpha=0.55,lw=0)
    a1.plot(x+dx,E.mean(0),color=col,lw=1.2,marker='o',ms=2.5,label=lab); a2.plot(x+dx,H.mean(0),color=col,lw=1.2,marker='o',ms=2.5)
a1.set_ylabel('Position error (mm)'); a2.set_ylabel('Heading err. (°)'); a2.set_xlabel('Checkpoint (end of segment)')
a2.axhline(0,color='#bbbbbb',lw=0.6); a1.grid(True,axis='y'); a2.grid(True,axis='y'); a2.set_xticks(x)
kinds=['S','A','S','R','B','R','S','A','R','S']
for s,kd in zip(x,kinds): a1.text(s,88,kd,ha='center',fontsize=6.5,color='#666666')
a1.set_ylim(0,93); a1.legend(loc='upper left',fontsize=6.3,handlelength=1.5,bbox_to_anchor=(0,0.93))
fig.tight_layout(pad=0.3,h_pad=0.3); fig.savefig(os.path.join(HERE,'..','figures','fig4_errors.pdf')); plt.close(fig)
# ---------- Fig 5: stall ----------
fig,ax=plt.subplots(figsize=(W,1.85))
def seg2(d):
    s=d[d.segment==2]; return (s.time_ms-s.time_ms.iloc[0])/1000, s.left_counts-s.left_counts.iloc[0]
for i,f in enumerate(sorted(glob.glob(os.path.join(HERE,'..','logs','path_robot2kick_t*.csv')))):
    t,l=seg2(pd.read_csv(f,comment='#')); ax.plot(t,l,color=AQUA,lw=1.0,label='Real, start-kick (5 runs)' if i==0 else None)
for i,f in enumerate(sorted(glob.glob(os.path.join(HERE,'..','logs','path_robot2_t[34]_*.csv')))):
    t,l=seg2(pd.read_csv(f)); ax.plot(t,l,color=INK,lw=1.6,label='Real, original controller (2 runs)' if i==0 else None)
d1,_=R.run(T.MODELS['calibrated'],kick=False,stiction=False,pause_ms=0); t,l=seg2(d1); ax.plot(t,l,color=ORANGE,lw=1.2,ls=(0,(4,2)),label='Twin, one deadband (14.9)')
d2,_=R.run(T.MODELS['calibrated'],kick=False,stiction=True,pause_ms=0); t,l=seg2(d2); ax.plot(t,l,color=BLUE,lw=1.2,ls=(0,(1.5,1.5)),label='Twin + stiction, original ctrl.')
ax.set_xlabel('Time since start of segment 2 (s)'); ax.set_ylabel('Left (inner) wheel\ncounts'); ax.set_xlim(0,10.2); ax.grid(True)
ax.legend(fontsize=6.3,loc='lower right',bbox_to_anchor=(1.0,0.07),handlelength=1.8)
fig.tight_layout(pad=0.3); fig.savefig(os.path.join(HERE,'..','figures','fig5_stall.pdf')); plt.close(fig)
json.dump(res,open(os.path.join(HERE,'results_analysis.json'),'w'),indent=1); print(json.dumps(res,indent=1))
