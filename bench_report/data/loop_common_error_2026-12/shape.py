from regraph import *
from scipy.spatial import cKDTree
D=['2012-01-22','2012-01-08','2012-02-02','2012-05-26','2012-03-31','2012-08-20']
F={}
for a in 'AB':
    for d in D:
        g=np.load(f'gt/{d}.npy'); g=g[np.isfinite(g).all(1)]; o=np.loadtxt(f'full/c_{d}_{a}/trajectory_optimized.tum'); P=np.stack([np.interp(o[:,0],g[:,0]*1e-6,g[:,k]) for k in(1,2,3)],1)
        e=ate(o[:,1:4],P); Pc=P-P.mean(0); est=Pc+e
        s=(est*Pc).sum()/(est*est).sum()
        X=np.c_[np.ones(len(P)),est]; af=est.copy(); 
        lin=X@np.linalg.lstsq(X,Pc,rcond=None)[0]
        q=np.c_[X,est[:,0]**2,est[:,1]**2,est[:,0]*est[:,1]]; qz=Pc.copy(); qz=q@np.linalg.lstsq(q,Pc,rcond=None)[0]
        F[a,d]=(P,e); print(a,d,'3D %.2f | with scale %.2f (scale %+.3f%%) | affine %.2f | quadratic %.2f | extent %.0f m'%(rms(e),rms(est*s-Pc),100*(s-1),rms(lin-Pc),rms(qz-Pc),np.ptp(P[:,0])))
print('same place (<3 m), error of two days: rms day i, rms day j, rms difference, corr xy, z')
for a in 'AB':
  for i in range(6):
    for j in range(i):
        P,e=F[a,D[i]];Q,f=F[a,D[j]]; d,k=cKDTree(Q[:,:2]).query(P[:,:2]); m=d<3; x=e[m];y=f[k[m]]; x=x-x.mean(0);y=y-y.mean(0)
        if a=='B': print(D[i],D[j],'%.2f %.2f diff %.2f corr x %.2f y %.2f z %.2f'%(rms(x),rms(y),rms(x-y),*[np.corrcoef(x[:,c],y[:,c])[0,1] for c in range(3)]))
