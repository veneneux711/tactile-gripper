import cv2, numpy as np, sys
f=sys.argv[1]; x1,x2,y1,y2=[int(a) for a in sys.argv[2:6]]; ts=[float(a) for a in sys.argv[6:]]
cap=cv2.VideoCapture(f); out=[]
for s in ts:
    cap.set(1,int(round(s*240))); ok,fr=cap.read(); fr=cv2.rotate(fr,cv2.ROTATE_90_CLOCKWISE)
    c=fr[y1:y2,x1:x2].copy(); cv2.putText(c,f'{s:.3f}',(5,20),0,0.55,(0,0,255),2); out.append(c)
cv2.imwrite('strip.jpg',np.hstack(out))
