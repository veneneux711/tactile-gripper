import cv2,numpy as np,sys
n=sys.argv[1]; led=int(sys.argv[2]); ty,tx=(int(sys.argv[3]),int(sys.argv[4])) if len(sys.argv)>4 else (665,230); b1,b2=(int(sys.argv[5]),int(sys.argv[6])) if len(sys.argv)>6 else (420,500)
c=cv2.VideoCapture('/home/jetson/do_an/tactile/chay_mode_c/ket_qua/lan_21/video/'+n+'.mp4')
a=led-700; c.set(cv2.CAP_PROP_POS_FRAMES,a)
fx=[];fy=[];tm=None;prof=[]
for k in range(a,led+300):
    ok,f=c.read(); g=cv2.cvtColor(cv2.rotate(f,cv2.ROTATE_90_CLOCKWISE),cv2.COLOR_BGR2GRAY).astype(np.float32)
    if tm is None: tm=g[ty:ty+70,tx:tx+170].copy()
    m=cv2.matchTemplate(g[ty-65:ty+135,tx-130:tx+310],tm,cv2.TM_CCOEFF_NORMED); _,mv,_,p=cv2.minMaxLoc(m)
    # subpixel
    x,y=p
    if 0<x<m.shape[1]-1:
        l,cc,r=m[y,x-1],m[y,x],m[y,x+1]; x=x+0.5*(l-r)/(l-2*cc+r)
    fx.append(x-130); fy.append(y-65)
    prof.append(g[b1:b2,:].mean(0))
np.savez(f'f21_{n}.npz',fx=np.array(fx),fy=np.array(fy),prof=np.array(prof),a=a,led=led)
print(n,'fx',np.percentile(fx,[0,50,100]),'fy',np.percentile(fy,[0,50,100]))
