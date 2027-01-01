from shape import F,D
import numpy as np
from scipy.spatial import cKDTree
def fit(x,y):
    a,b=x-x.mean(0),y-y.mean(0);u,_,v=np.linalg.svd(b.T@a);r=u@np.diag([1,1,np.linalg.det(u@v)])@v;return a@r.T-b
print('distance between maps of two days, same place, after a rigid fit: median over the 5 other days of rms, by arm')
for d in D:
    o=[]
    for a in 'AB':
      for other in 'AB':
        v=[]
        for j in D:
            if j==d: continue
            P,e=F[a,d];Q,f=F[other,j]; dd,k=cKDTree(Q[:,:2]).query(P[:,:2]); m=dd<3
            # estimated positions, moved to the same true place
            x=P[m]+e[m]; y=P[m]+f[k[m]]; v.append(np.sqrt((fit(x,y)**2).sum(1).mean()))
        o.append('%s vs others %s %.2f'%(a,other,np.median(v)))
    print(d,' | '.join(o))
