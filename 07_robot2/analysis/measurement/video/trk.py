import numpy as np, cv2, math, subprocess, os
V="/mnt/user-data/uploads/IMG_5600.mov"
img=np.float64([[1037.8,1643.7],[58.4,1642.2],[1048.4,234.0],[50.6,235.7]])  # BR,BL,TR,TL
pap=np.float64([[0,0],[420,0],[0,594],[420,594]])
Hpi,_=cv2.findHomography(pap,img); Hip,_=cv2.findHomography(img,pap)
O=np.array([111.33,150.34])
def w2i(x,y): return cv2.perspectiveTransform(np.float64([[[O[0]+y,O[1]+x]]]),Hpi)[0,0]
def i2w(u,v):
    p=cv2.perspectiveTransform(np.float64([[[u,v]]]),Hip)[0,0]; d=p-O; return np.array([d[1],d[0]])
def frame(t):
    fn=f"cache/{t:.2f}.png"
    if not os.path.exists(fn):
        os.makedirs("cache",exist_ok=True)
        subprocess.run(["ffmpeg","-loglevel","error","-y","-ss",f"{t:.2f}","-i",V,"-frames:v","1",fn])
    return cv2.cvtColor(cv2.imread(fn),cv2.COLOR_BGR2GRAY)
def norm(g):
    g=g.astype(np.float32); m=cv2.GaussianBlur(g,(0,0),12); s=np.sqrt(cv2.GaussianBlur((g-m)**2,(0,0),12))+5
    return (g-m)/s
R=90; C=60
class T:
    def __init__(s,t0,c0):
        s.T=norm(frame(t0))[c0[1]-R:c0[1]+R,c0[0]-R:c0[0]+R]; s.c0=c0
    def match(s,g,pred,dang_center,span=40,step=1.0,win=220):
        n=norm(g); best=None
        x0,y0=int(pred[0])-win,int(pred[1])-win
        W=n[max(y0,0):y0+2*win,max(x0,0):x0+2*win]
        for ang in np.arange(dang_center-span,dang_center+span+.01,step):
            M=cv2.getRotationMatrix2D((R,R),ang,1.0)
            Tr=cv2.warpAffine(s.T,M,(2*R,2*R),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)[R-C:R+C,R-C:R+C]
            res=cv2.matchTemplate(W,Tr,cv2.TM_CCOEFF_NORMED); _,mv,_,ml=cv2.minMaxLoc(res)
            if best is None or mv>best[0]: best=(mv,ang,max(x0,0)+ml[0]+C,max(y0,0)+ml[1]+C)
        return best
