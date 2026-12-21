"""2D (x, y, yaw) re-optimization of a run's pose_graph.g2o, used by run_b.py."""
import sys,math,json,csv,glob
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
sys.path.insert(0,'/home/user/lidar_slam/tools/rne_active_slam_env')
import diagnose_map_error as dm
def ray(boxes,x,y,dx,dy,maxd=300):
    best=maxd
    for (x0,y0),(x1,y1) in boxes:
        tmin,tmax=0,maxd;ok=True
        for o,d,lo,hi in ((x,dx,x0,x1),(y,dy,y0,y1)):
            if abs(d)<1e-9:
                if not lo<=o<=hi: ok=False;break
            else:
                a,b=sorted(((lo-o)/d,(hi-o)/d));tmin=max(tmin,a);tmax=min(tmax,b)
        if ok and tmin<=tmax and tmin>1e-6: best=min(best,tmin)
    return best
def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi
def load(run):
    V={};E=[]
    for l in open(run+'/slam/pose_graph.g2o'):
        p=l.split()
        if p[0]=='VERTEX_SE3:QUAT':
            i=int(p[1]);q=np.array(list(map(float,p[5:9])));V[i]=[float(p[2]),float(p[3]),dm.yaw_of(q)]
        elif p[0]=='EDGE_SE3:QUAT':
            a,b=int(p[1]),int(p[2]);t=list(map(float,p[3:6]));q=np.array(list(map(float,p[6:10])))
            up=iter(map(float,p[10:31]));I=np.zeros((6,6))
            for i in range(6):
                for j in range(i,6): I[i,j]=I[j,i]=next(up)
            E.append([a,b,np.array([t[0],t[1],dm.yaw_of(q)]),I[np.ix_([0,1,5],[0,1,5])]])
    return V,E
def optimize(V,E):
    ids=sorted(V);idx={v:k for k,v in enumerate(ids)};n=len(ids)
    x0=np.array([V[i] for i in ids]).ravel()
    L=[np.linalg.cholesky(e[3]).T for e in E]
    A=np.array([idx[e[0]] for e in E]);B=np.array([idx[e[1]] for e in E])
    M=np.array([e[2] for e in E]);LL=np.array(L)
    def res(x):
        X=x.reshape(n,3);X=np.vstack([X]); pa,pb=X[A],X[B]
        c,s=np.cos(pa[:,2]),np.sin(pa[:,2]);dx,dy=pb[:,0]-pa[:,0],pb[:,1]-pa[:,1]
        r=np.stack([c*dx+s*dy-M[:,0],-s*dx+c*dy-M[:,1],wrap(pb[:,2]-pa[:,2]-M[:,2])],1)
        out=np.einsum('kij,kj->ki',LL,r).ravel()
        return np.concatenate([out,1e3*(X[0]-x0[:3])])
    S=lil_matrix((3*len(E)+3,3*n),dtype=int)
    for k in range(len(E)):
        for v in (A[k],B[k]): S[3*k:3*k+3,3*v:3*v+3]=1
    S[3*len(E):,0:3]=1
    r=least_squares(res,x0,jac_sparsity=S,method='trf',x_scale='jac',max_nfev=200)
    return dict(zip(ids,r.x.reshape(n,3)))
def ate(run,P):
    raw=np.loadtxt(run+'/slam/trajectory_raw.tum',ndmin=2)
    fr=np.genfromtxt(run+'/frames.csv',delimiter=',',names=True,dtype=None,encoding=None)
    ts=fr['t'].astype(float)+dm.FRAME_S
    ids=[i for i in sorted(P) if i<len(raw)];s=raw[ids,0]-dm.STAMP0
    ref=np.stack([np.interp(s,ts,fr['truth_x'].astype(float)),np.interp(s,ts,fr['truth_y'].astype(float))],1)
    est=np.array([P[i][:2] for i in ids])
    return dm.rmse(dm.align(est,ref)[0],ref)
