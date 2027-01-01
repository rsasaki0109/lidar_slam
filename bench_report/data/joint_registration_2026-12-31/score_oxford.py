"""Score on Oxford: gt then trajectories in the IMU frame."""
import sys,numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
def load(p):
    a=np.loadtxt(p); return a[np.unique(a[:,0],return_index=True)[1]]
def M(q,t): m=np.eye(4); m[:3,:3]=R.from_quat(q).as_matrix(); m[:3,3]=t; return m
IL=M([-0.000644947,0.001879371,0.712962475,0.701199373],[-0.000651709,-0.015510343,0.084632658])
IB=IL@np.linalg.inv(M([0,0,1,0],[0,0,.124]))
def score(gt,p):
    e=load(p); ts=gt[(gt[:,0]>=e[0,0])&(gt[:,0]<=e[-1,0])]
    k=np.searchsorted(e[:,0],ts[:,0]).clip(1,len(e)-1); ts=ts[(e[k,0]-e[k-1,0])<.35]
    q=Slerp(e[:,0],R.from_quat(e[:,4:8]))(ts[:,0])
    x=np.stack([np.interp(ts[:,0],e[:,0],e[:,i]) for i in (1,2,3)],1)+q.apply(IB[:3,3]); y=ts[:,1:4]
    a,b=x-x.mean(0),y-y.mean(0); u,_,v=np.linalg.svd(a.T@b); Q=v.T@np.diag([1,1,np.sign(np.linalg.det(v.T@u.T))])@u.T
    d=a@Q.T-b; n=np.linalg.norm(d,axis=1)
    return dict(n=len(ts),rmse=np.sqrt((n**2).mean()),max=n.max(),z=np.sqrt((d[:,2]**2).mean()),len=np.linalg.norm(np.diff(y,axis=0),axis=1).sum(),err=n,t=ts[:,0])
if __name__=='__main__':
    gt=load(sys.argv[1])
    for p in sys.argv[2:]:
        s=score(gt,p); print(f"{'/'.join(p.split('/')[-3:]):50s} n={s['n']}/{len(gt)} rmse={s['rmse']:.4f} max={s['max']:.3f} z={s['z']:.3f} len={s['len']:.0f}m")
