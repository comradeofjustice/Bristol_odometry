import sys;sys.path.insert(0,'/tmp');from posevid import *
corners=json.loads(sys.argv[1]); G=sys.argv[2]; LOG=sys.argv[3]; k=float(sys.argv[4]); run=int(sys.argv[5]); trial=int(sys.argv[6]); OUT=sys.argv[7]
i2w=make(corners); obs=obs_from(json.load(open(G))); nad=i2w(540,960)
P=poses(obs,i2w,k,nad); odo={}
for x in csv.DictReader(open(LOG)):
    s=int(x['segment'])
    if 1<=s<=10: odo[s]=(float(x['x_mm']),float(x['y_mm']),math.degrees(float(x['theta_rad'])))
D={1:(200,0,0),2:(200,160,180),3:(100,160,180),4:(100,160,90),5:(100,60,90),6:(100,60,180),7:(0,60,180),8:(-60,0,270),9:(-60,0,360),10:(0,0,360)}
rows=[]
for s in range(1,11):
    x,y,th,sc=P[s]; o=odo[s]; hd=D[s][2]+w(th-D[s][2])
    rows.append([run,trial,s,round(x,1),round(y,1),round(hd,1),*[round(v,2) for v in o],*D[s]])
    print(s,'real (%.1f,%.1f,%.1f) odo (%.1f,%.1f,%.1f) gap %.1f dθ %.1f score %.2f'%(x,y,hd,*o,np.hypot(x-o[0],y-o[1]),w(hd-o[2]),sc))
with open(OUT,'w',newline='') as f:
    W=csv.writer(f); W.writerow('run,trial,segment,real_x,real_y,real_heading,odom_x,odom_y,odom_heading,design_x,design_y,design_heading'.split(',')); W.writerows(rows)
