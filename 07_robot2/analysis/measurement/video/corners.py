import cv2,numpy as np,sys
im=cv2.imread(sys.argv[1]); g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
b=(g>int(sys.argv[2]) if len(sys.argv)>2 else g>190).astype(np.uint8)*255
b=cv2.morphologyEx(b,cv2.MORPH_OPEN,np.ones((9,9),np.uint8))
cs,_=cv2.findContours(b,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE); c=max(cs,key=cv2.contourArea)
pts=c[:,0,:].astype(float)
x0,y0,x1,y1=pts[:,0].min(),pts[:,1].min(),pts[:,0].max(),pts[:,1].max(); print('bbox',x0,y0,x1,y1)
m=80
def fit(sel,vert):
    p=pts[sel]
    return np.polyfit(p[:,1],p[:,0],1) if vert else np.polyfit(p[:,0],p[:,1],1)
L=fit((abs(pts[:,0]-x0)<8)&(pts[:,1]>y0+m)&(pts[:,1]<y1-m),1)
R=fit((abs(pts[:,0]-x1)<8)&(pts[:,1]>y0+m)&(pts[:,1]<y1-m),1)
T=fit((abs(pts[:,1]-y0)<8)&(pts[:,0]>x0+m)&(pts[:,0]<x1-m),0)
B=fit((abs(pts[:,1]-y1)<8)&(pts[:,0]>x0+m)&(pts[:,0]<x1-m),0)
def inter(v,h):
    av,bv=v;ah,bh=h; y=(ah*bv+bh)/(1-ah*av); return av*y+bv,y
r={n:inter(v,h) for n,(v,h) in dict(TL=(L,T),TR=(R,T),BL=(L,B),BR=(R,B)).items()}
for n in r: print(n,np.round(r[n],1))
