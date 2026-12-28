import sys,numpy as np
s=sys.argv[1];g=np.loadtxt(f'{s}/gt.tum');
_,i=np.unique(np.floor(g[:,0]),return_index=True);g=g[i]
for f in sys.argv[2:]:
    e=np.loadtxt(f);t=g[(g[:,0]>=e[0,0])&(g[:,0]<=e[-1,0])];A=np.stack([np.interp(t[:,0],e[:,0],e[:,k]) for k in (1,2)],1);B=t[:,1:3]
    a=A-A.mean(0);b=B-B.mean(0);U,_,V=np.linalg.svd(a.T@b);R=V.T@np.diag([1,np.sign(np.linalg.det(V.T@U.T))])@U.T;err=np.linalg.norm(a@R.T-b,axis=1)
    sg=np.linalg.norm(np.diff(B,axis=0),axis=1);se=np.linalg.norm(np.diff(A,axis=0),axis=1);dt=np.diff(t[:,0])
    print(f"{f:22s} 2D ATE {np.sqrt((err**2).mean()):7.1f} m, path {sg.sum():.0f}/{se.sum():.0f}; chunks t(+dur) true/est m/s:",' '.join(f"{int(t[k,0]-t[0,0])}{'(+%d)'%dt[k] if dt[k]>2 else ''}:{sg[k]/dt[k]:.1f}/{se[k]/dt[k]:.1f}" for k in range(len(sg)) if dt[k]>2 or k%15==0))
