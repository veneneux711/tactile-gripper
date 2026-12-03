import cv2, numpy as np, sys, json
V='/home/jetson/do_an/tactile/chay_mode_c/ket_qua/lan_19/video/V_20261203_'
def sub(r):
    _,_,_,(x,y)=cv2.minMaxLoc(r); dx=dy=0.0
    if 0<x<r.shape[1]-1:
        a,b,c=r[y,x-1],r[y,x],r[y,x+1]; d=a-2*b+c; dx=0.5*(a-c)/d if d else 0
    if 0<y<r.shape[0]-1:
        a,b,c=r[y-1,x],r[y,x],r[y+1,x]; d=a-2*b+c; dy=0.5*(a-c)/d if d else 0
    return x+dx,y+dy
def run(name,led,cup,fin,pre=1.2,post=0.1,S=40):
    cap=cv2.VideoCapture(V+name+'_N4.mp4'); f0=led-int(pre*240); cap.set(1,f0)
    tpl=None; res=[]
    for i in range(f0,led+int(post*240)):
        ok,fr=cap.read()
        if not ok: break
        g=cv2.cvtColor(cv2.rotate(fr,cv2.ROTATE_90_CLOCKWISE),cv2.COLOR_BGR2GRAY)
        out=[]
        for (x1,y1,x2,y2) in (cup,fin):
            if tpl is None or len(tpl)<2:
                pass
            out.append(g)
        if tpl is None:
            tpl=[g[cup[1]:cup[3],cup[0]:cup[2]].copy(), g[fin[1]:fin[3],fin[0]:fin[2]].copy()]
        d=[]
        for t,(x1,y1,x2,y2) in zip(tpl,(cup,fin)):
            w=g[y1-S:y2+S,x1-S:x2+S]; r=cv2.matchTemplate(w,t,cv2.TM_CCOEFF_NORMED); x,y=sub(r); d.append((x-S,y-S))
        res.append((i,d[0][0]-d[1][0],d[0][1]-d[1][1],d[1][0],d[1][1]))
    return np.array(res)
if __name__=='__main__':
    a=json.loads(sys.argv[1]); r=run(a['n'],a['led'],a['cup'],a['fin'],a.get('pre',1.2))
    np.save(f"tr_{a['n']}_{a['led']}.npy",r)
    m=np.hypot(r[:,1],r[:,2]); led=a['led']
    sys.stdout.write(' '.join(f"{(int(r[k,0])-led)/240.25*1000:.0f}:{m[k]:.1f}" for k in range(0,len(r),6))+'\n')
