from shape import F,D
from scipy.spatial import cKDTree
from regraph import *
from between_days import fit
for d in D:
    g=np.load(f'gt/{d}.npy'); g=g[np.isfinite(g).all(1)]; o=[]
    for a in 'AB':
        t=np.loadtxt(f'full/c_{d}_{a}/trajectory_causal.tum')[::10]; t=t[(t[:,0]>g[0,0]*1e-6)&(t[:,0]<g[-1,0]*1e-6)]
        P=np.stack([np.interp(t[:,0],g[:,0]*1e-6,g[:,k]) for k in(1,2,3)],1); e=ate(t[:,1:4],P); v=[]
        for j in D:
            if j==d: continue
            Q,f=F['B',j]; dd,k=cKDTree(Q[:,:2]).query(P[:,:2]); m=dd<3; v.append(rms(fit(P[m]+e[m],P[m]+f[k[m]])))
        o.append('%s to GT %.2f, to other days (finished, B) %.2f'%(a,rms(e),np.median(v)))
    print('live',d,' | '.join(o))
