import glob
from shape import F,D
import numpy as np
from collections import defaultdict
la0,lo0,al0=np.radians(42.293227),np.radians(-83.709657),270.
A,B_=6378135.,6356750.; q=(A*np.cos(la0))**2+(B_*np.sin(la0))**2; rns=(A*B_)**2/q**1.5; rew=A*A/np.sqrt(q)*np.cos(la0)
C=10.
cell=lambda P:[tuple(c) for c in np.floor(P[:,:2]/C).astype(int)]
gps=defaultdict(list); nd=0
for f in sorted(glob.glob('gps/*/gps_rtk.csv')):
    d=f.split('/')[1]; G=np.genfromtxt(f,delimiter=',')
    if G.ndim<2: continue
    G=G[(G[:,1]==3)&(G[:,2]>=7)]; t=G[:,0]*1e-6; g=np.load(f'gt/{d}.npy'); g=g[np.isfinite(g).all(1)]; s=(t>g[0,0]*1e-6)&(t<g[-1,0]*1e-6); G=G[s];t=t[s]
    N=np.c_[np.sin(G[:,3]-la0)*rns,np.sin(G[:,4]-lo0)*rew,al0-G[:,5]]; P=np.stack([np.interp(t,g[:,0]*1e-6,g[:,k]) for k in(1,2,3)],1); nd+=1
    e=N-P; e-=np.median(e,0); by=defaultdict(list)
    for c,x in zip(cell(P),e): by[c].append(x)
    for c,x in by.items(): gps[c].append(np.median(x,0))
est={a:defaultdict(list) for a in 'AB'}
for a in 'AB':
    for d in D:
        P,e=F[a,d]; by=defaultdict(list)
        for c,x in zip(cell(P),e): by[c].append(x)
        for c,x in by.items(): est[a][c].append(x and np.mean(x,0))
print('GPS days',nd)
rng=np.random.default_rng(0)
for a in 'AB':
    ks=[c for c in est[a] if len(est[a][c])>=4 and len(gps.get(c,[]))>=5]
    X=np.array([np.mean(est[a][c],0) for c in ks]); Y=np.array([np.median(gps[c],0) for c in ks]); K=np.array(ks)
    sd=np.array([np.std(gps[c],0)/np.sqrt(len(gps[c])) for c in ks])
    blk=[tuple(b) for b in K//5]; ub=sorted(set(blk)); idx={b:[i for i,x in enumerate(blk) if x==b] for b in ub}
    def beta(ii,c):
        M=np.c_[np.ones(len(ii)),K[ii]*C]; # rigid leftover: offset and tilt/yaw
        x=X[ii,c];y=Y[ii,c]; x=x-M@np.linalg.lstsq(M,x,rcond=None)[0]; y=y-M@np.linalg.lstsq(M,y,rcond=None)[0]; return (x@y)/(x@x)
    al=np.arange(len(ks))
    print(a,'cells',len(ks),'blocks 50 m',len(ub),'common est-GT rms',np.sqrt(((X-X.mean(0))**2).mean(0)).round(2),'GPS-GT rms',np.sqrt(((Y-Y.mean(0))**2).mean(0)).round(2),'GPS se',np.median(sd,0).round(2))
    for c in range(3):
        bs=[beta(np.concatenate([idx[ub[k]] for k in rng.integers(0,len(ub),len(ub))]).astype(int),c) for _ in range(500)]
        print('   ','xyz'[c],'slope %.2f  95%% [%.2f, %.2f]'%(beta(al,c),*np.percentile(bs,[2.5,97.5])))
