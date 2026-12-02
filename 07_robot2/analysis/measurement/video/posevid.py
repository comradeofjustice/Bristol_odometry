import numpy as np, cv2, math, json, csv
w=lambda a:(a+180)%360-180
def make(corners):
    img=np.float64(corners); pap=np.float64([[0,0],[420,0],[0,594],[420,594]])
    Hip,_=cv2.findHomography(img,pap); O=np.array([111.33,150.34])
    def i2w(u,v):
        p=cv2.perspectiveTransform(np.float64([[[u,v]]]),Hip)[0,0]; d=p-O; return np.array([d[1],d[0]])
    return i2w
def obs_from(G):
    o={}
    for s,L in G.items():
        m=max(l['score'] for l in L); good=[l for l in L if l['score']>m-0.03]
        o[int(s)]=(np.median([l['u'] for l in good]),np.median([l['v'] for l in good]),np.median([l['ang'] for l in good]),m)
    return o
def poses(obs,i2w,k,nad):
    corr=lambda p: nad+(p-nad)*(1-k)
    off=corr(i2w(*obs[0][:2])); out={}
    for s in range(1,11):
        th=math.radians(obs[s][2]); c,sn=math.cos(th),math.sin(th)
        p=corr(i2w(*obs[s][:2]))-np.array([c*off[0]-sn*off[1],sn*off[0]+c*off[1]])
        out[s]=(float(p[0]),float(p[1]),float(obs[s][2]),float(obs[s][3]))
    return out
