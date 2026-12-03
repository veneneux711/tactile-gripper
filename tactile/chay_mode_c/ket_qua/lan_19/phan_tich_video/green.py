import cv2, numpy as np, sys
f,t0,dur,x0,y0=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5])
cap=cv2.VideoCapture(f); cap.set(1,int(t0*240)); vals=[]
for i in range(int(dur*240)):
    ok,fr=cap.read()
    if not ok: break
    fr=cv2.rotate(fr,cv2.ROTATE_90_CLOCKWISE)
    c=fr[y0-45:y0+45,x0-50:x0+50].astype(int); g=c[:,:,1]-np.maximum(c[:,:,0],c[:,:,2])
    vals.append(np.percentile(g,99))
v=np.array(vals); np.save('g.npy',v)
sys.stdout.write(' | '.join(f'{t0+k/240:.1f}:{int(v[k:k+24].mean())}' for k in range(0,len(v),24))+'\n')
