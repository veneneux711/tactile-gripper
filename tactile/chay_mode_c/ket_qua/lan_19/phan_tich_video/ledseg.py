import cv2, numpy as np, sys, json
f=sys.argv[1]; X,Y=int(sys.argv[2]),int(sys.argv[3]); last=float(sys.argv[4])
cap=cv2.VideoCapture(f); n=int(cap.get(7)); s0=max(0,n-int(last*240)); cap.set(1,s0); v=[]
for i in range(s0,n):
    ok,fr=cap.read()
    if not ok: break
    fr=cv2.rotate(fr,cv2.ROTATE_90_CLOCKWISE); c=fr[Y-25:Y+25,X-25:X+25].astype(int)
    v.append(np.percentile(c[:,:,1]-np.maximum(c[:,:,0],c[:,:,2]),99))
v=np.array(v); np.save(f[-24:-4]+'.g.npy',np.vstack([np.arange(s0,s0+len(v)),v]))
lo,hi=np.percentile(v,5),v.max(); thr=(lo+hi)/2; on=np.flatnonzero(v>thr); segs=[]
for s in np.split(on,np.flatnonzero(np.diff(on)>3)+1):
    if len(s)>20: segs.append([s0+int(s[0]), round((s[-1]-s[0]+1)/240.25,3)])
print(json.dumps({"f":f[-24:-4],"lo":round(float(lo)),"hi":round(float(hi)),"segs_frame_dur":segs}))
