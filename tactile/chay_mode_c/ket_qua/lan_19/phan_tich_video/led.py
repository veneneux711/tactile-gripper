import cv2, sys, numpy as np
f=sys.argv[1]; x,y,r=int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4])
cap=cv2.VideoCapture(f); fps=cap.get(cv2.CAP_PROP_FPS); n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
vals=[]; i=0
while True:
    ok,fr=cap.read()
    if not ok: break
    if fr.shape[0]<fr.shape[1]: fr=cv2.rotate(fr,cv2.ROTATE_90_CLOCKWISE)
    roi=fr[y-r:y+r,x-r:x+r]
    vals.append(roi.mean())
    i+=1
v=np.array(vals); np.save(f.split('/')[-1]+'.led.npy',v)
print(f, len(v), fps, 'min',v.min().round(1),'max',v.max().round(1))
