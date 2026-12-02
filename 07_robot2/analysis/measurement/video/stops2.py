import os
import sys;sys.path.insert(0,'/tmp/v2b');from trk import *
T0=float(os.environ.get('T0','9'));C0=tuple(map(int,os.environ.get('C0','744,1271').split(',')))
import json,csv
OFF=13.21
S=None
def grad(g):
    g=cv2.GaussianBlur(g.astype(np.float32),(0,0),1.5)
    gx=cv2.Sobel(g,cv2.CV_32F,1,0);gy=cv2.Sobel(g,cv2.CV_32F,0,1)
    m=np.sqrt(gx**2+gy**2); return m/(cv2.GaussianBlur(m,(0,0),20)+1)
R=100;C=72
G0=grad(frame(T0)); c0=C0; TT=G0[c0[1]-R:c0[1]+R,c0[0]-R:c0[0]+R]
mask=np.zeros((2*C,2*C),np.uint8); cv2.circle(mask,(C,C),C,255,-1)
def match(g,pred,ac,span,win=170):
    n=grad(g); x0,y0=max(int(pred[0])-win,0),max(int(pred[1])-win,0)
    W=n[y0:y0+2*win,x0:x0+2*win]; best=None
    for ang in np.arange(ac-span,ac+span+.01,1.0):
        M=cv2.getRotationMatrix2D((R,R),ang,1.0)
        Tr=cv2.warpAffine(TT,M,(2*R,2*R),flags=cv2.INTER_LINEAR)[R-C:R+C,R-C:R+C]
        res=cv2.matchTemplate(W,Tr,cv2.TM_CCORR_NORMED,mask=mask); _,mv,_,ml=cv2.minMaxLoc(res)
        if best is None or mv>best[0]: best=(mv,ang,x0+ml[0]+C,y0+ml[1]+C)
    return best
if __name__=="__main__":
    out={}
    b0=match(frame(11.8),c0,0,3); print('start',b0)
    out[0]=[dict(t=-1,score=b0[0],ang=b0[1],u=b0[2],v=b0[3])]
    for s in range(1,11):
        L=[]
        for c in S[str(s)]:
            b=match(frame(c['t']+OFF),(c['u'],c['v']),c['ang'],25)
            L.append(dict(t=c['t'],score=float(b[0]),ang=float(b[1]),u=float(b[2]),v=float(b[3])))
        out[s]=L
        print(s,[ (round(l['score'],2),l['ang'],l['u'],l['v']) for l in L][:6])
    json.dump(out,open('stops3g.json','w'),default=float)
