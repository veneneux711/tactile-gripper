import numpy as np,sys
def edges(p,T):
    p=np.convolve(p,np.ones(5)/5,'same'); d=p<T
    # largest run
    best=(0,0,0);i=0;n=len(d)
    while i<n:
        if d[i]:
            j=i
            while j<n and d[j]: j+=1
            if j-i>best[0]: best=(j-i,i,j)
            i=j
        else: i+=1
    _,i,j=best
    L=i-1+(p[i-1]-T)/(p[i-1]-p[i]); R=j-1+(T-p[j-1])/(p[j]-p[j-1])
    return L,R
Ts={'lan_1':80,'lan_2':105,'lan_3':100}
BASE={'lan_1':(-450,-400),'lan_2':(-500,-420),'lan_3':(-400,-250)}
for n in ['lan_1','lan_2','lan_3']:
    d=np.load(f'f21_{n}.npz'); T=Ts[n]
    LR=np.array([edges(p,T) for p in d['prof']]); fx=d['fx']
    c=(LR[:,0]+LR[:,1])/2-fx; w=LR[:,1]-LR[:,0]
    k=np.ones(9)/9; cs=np.convolve(c,k,'same')
    t=np.arange(len(c))-700   # frames rel LED
    base=cs[(t>=BASE[n][0])&(t<=BASE[n][1])]; b0=base.mean(); sd=base.std()
    print(n,'width',w[:5].round(1),'base',round(b0,2),'sd',round(sd,2))
    for tt in range(-500,101,25): print(f'  {tt:5d} {cs[tt+700]-b0:7.2f}')
    np.save(f'c21_{n}.npy',np.c_[t,c,cs,LR,fx])
    x=cs-b0; i0=700
    for th in [1,2,3,5]:
        i=i0
        while i>0 and x[i]>th: i-=1
        print(f'  nguong {th}px: {int(t[i+1])} khung = {-t[i+1]/240.25*1000:.0f} ms truoc LED')
