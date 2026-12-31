"""Re-solve a run's pose graph outside the pipeline; compare with GT."""
import sys,csv,numpy as np,scipy.sparse as sp
from scipy.sparse.linalg import splu
from scipy.spatial.transform import Rotation as R
def readg(p):
    V=[];E=[]
    for l in open(p):
        w=l.split()
        if w[0]=='VERTEX_SE3:QUAT': V.append([float(x) for x in w[2:9]])
        elif w[0]=='EDGE_SE3:QUAT': E.append([int(w[1]),int(w[2])]+[float(x) for x in w[3:10]]+[float(w[10]),float(w[-1])])
    return np.array(V),np.array(E)
class G:
    def __init__(s,E,nloops,delta=1.0):
        s.i=E[:,0].astype(int); s.j=E[:,1].astype(int); s.t=E[:,2:5]; s.q=R.from_quat(E[:,5:9]); s.w=E[:,9:11]
        s.loop=np.zeros(len(E),bool); s.loop[len(E)-nloops:]=True; s.d=delta
    def res(s,T,Q):
        Ri=Q[s.i]; dt=Ri.inv().apply(T[s.j]-T[s.i]); rel=Ri.inv()*Q[s.j]
        et=s.q.inv().apply(dt-s.t); er=(s.q.inv()*rel)
        qv=er.as_quat(); qv=qv[:,:3]*np.sign(qv[:,3:]+1e-300)   # g2o: vector part of the quaternion
        return et,qv,Ri,rel,dt
    def chi(s,T,Q):
        et,er,*_=s.res(T,Q); return s.w[:,0]*(et**2).sum(1)+s.w[:,1]*(er**2).sum(1)
    def rho(s,c): 
        c=c.copy(); m=s.loop&(c>s.d**2); c[m]=2*s.d*np.sqrt(c[m])-s.d**2; return c
    def solve(s,T,Q,n=30,mask=None,verbose=False,wmul=None):
        N=len(T); act=np.ones(len(s.i),bool) if mask is None else mask
        lam=1e-9; c0=None
        for k in range(n):
            et,er,Ri,rel,dt=s.res(T,Q); c=s.w[:,0]*(et**2).sum(1)+s.w[:,1]*(er**2).sum(1)
            k_w=np.where(s.loop&(c>s.d**2),s.d/np.sqrt(np.maximum(c,1e-12)),1.)*act
            if wmul is not None:k_w=k_w*wmul
            # right perturbation: T+=R*dt, Q*=exp(dw)
            m=len(s.i); I=np.eye(3); q=s.q.inv().as_matrix(); Rr=rel.as_matrix()
            def sk(v): 
                o=np.zeros((len(v),3,3)); o[:,0,1]=-v[:,2];o[:,0,2]=v[:,1];o[:,1,0]=v[:,2];o[:,1,2]=-v[:,0];o[:,2,0]=-v[:,1];o[:,2,1]=v[:,0]; return o
            Ji=np.zeros((m,6,6)); Jj=np.zeros((m,6,6))
            Ji[:,:3,:3]=-q; Ji[:,:3,3:]=q@sk(dt); Jj[:,:3,:3]=q@Rr
            Jj[:,3:,3:]=.5*np.eye(3); Ji[:,3:,3:]=-.5*np.transpose(Rr,(0,2,1))
            r=np.concatenate([et,er],1); W=np.concatenate([np.repeat(s.w[:,:1],3,1),np.repeat(s.w[:,1:],3,1)],1)*k_w[:,None]
            row=np.repeat(np.arange(m*6).reshape(m,6,1),6,2)
            ci=(s.i[:,None,None]*6+np.arange(6)[None,None,:])*np.ones((1,6,1),int); cj=(s.j[:,None,None]*6+np.arange(6)[None,None,:])*np.ones((1,6,1),int)
            J=sp.csr_matrix((np.concatenate([Ji.ravel(),Jj.ravel()]),(np.concatenate([row.ravel()]*2),np.concatenate([ci.ravel(),cj.ravel()]))),shape=(m*6,N*6))
            H=(J.T@sp.diags(W.ravel())@J).tocsc()[6:,6:]; b=J.T@(W.ravel()*r.ravel())
            dx=np.r_[np.zeros(6),splu(H+sp.identity(H.shape[0])*1e-9).solve(-b[6:])].reshape(-1,6)
            T=T+Q.apply(dx[:,:3]); Q=Q*R.from_rotvec(dx[:,3:])
            f=s.rho(s.chi(T,Q))[act].sum()
            if verbose: print(k,f,np.abs(dx[:,:3]).max())
            if np.abs(dx[:,:3]).max()<1e-4: break
        return T,Q
def ate(T,P):
    a,b=T-T.mean(0),P-P.mean(0);u,_,v=np.linalg.svd(b.T@a);r=u@np.diag([1,1,np.linalg.det(u@v)])@v;e=a@r.T-b
    return e
def load(day,run):
    g=np.load(f'gt/{day}.npy'); g=g[np.isfinite(g).all(1)]; V,E=readg(f'full/{run}/pose_graph.g2o'); raw=np.loadtxt(f'full/{run}/trajectory_raw.tum')
    n=sum(1 for _ in open(f'full/{run}/loop_edges.csv'))-1
    P=np.stack([np.interp(raw[:,0],g[:,0]*1e-6,g[:,k]) for k in(1,2,3)],1)
    from scipy.spatial.transform import Slerp
    A=np.unwrap(g[:,4:7],axis=0); ang=np.stack([np.interp(raw[:,0],g[:,0]*1e-6,A[:,k]) for k in range(3)],1)
    return V,E,n,P,R.from_euler('xyz',ang),raw
rms=lambda e:np.sqrt((e**2).sum(1).mean())
if __name__=='__main__':
    for a in sys.argv[1:]:
        day,arm=a.split(':'); V,E,n,P,GR,raw=load(day,f'c_{day}_{arm}'); g=G(E,n)
        T,Q=V[:,:3],R.from_quat(V[:,3:]); opt=np.loadtxt(f'full/c_{day}_{arm}/trajectory_optimized.tum')
        print(a,'nodes',len(V),'edges',len(E),'loops',n,'g2o-vertex=opt',np.abs(T-opt[:,1:4]).max(),'cost',g.rho(g.chi(T,Q)).sum())
        T2,Q2=g.solve(T,Q); e0,e1=ate(T,P),ate(T2,P)
        print('  as run 3D %.3f (x %.2f y %.2f z %.2f) -> converged %.3f (x %.2f y %.2f z %.2f) cost %.2f moved max %.3f'%(rms(e0),*np.sqrt((e0**2).mean(0)),rms(e1),*np.sqrt((e1**2).mean(0)),g.rho(g.chi(T2,Q2)).sum(),np.linalg.norm(T2-T,axis=1).max()))
        c=g.chi(T2,Q2)[g.loop]; print('  loops chi>1:',(c>1).sum(),'median %.2f max %.1f'%(np.median(c),c.max()),'adjacent cost %.2f'%g.chi(T2,Q2)[~g.loop].sum())
