"""Site C: the ground of ground_c.py with the soil moved by soil_c.py (delta.npz) in four stages."""
import numpy as np, numba as nb, os
REGION={'pit':(-32,-2,-8,18),'mound':(6,-21,30,1)}
STAGES=4
MH=(0.,1.0,2.3,3.5)
PD=(0.,1.0,1.6,2.3)
@nb.njit(fastmath=True,cache=True)
def natural(x,y): return .18*np.sin(x*.08-.9)*np.cos(y*.13+.6)+.04*np.sin(x*.45+2.)*np.sin(y*.27)-.006*y
from scipy.ndimage import gaussian_filter, zoom
CELL=.05; X0,Y0=-46.,-34.; NX,NY=1840,1360
def fbm(rng,scales,amps):
    z=np.zeros((NX,NY))
    for sc,am in zip(scales,amps):
        n=rng.standard_normal((int(NX*CELL/sc)+4,int(NY*CELL/sc)+4)); f=zoom(n,sc/CELL,order=3)[:NX,:NY]; z+=am*f/f.std()
    return z
def build():
    """The bare site of simsite3 plus what the soil simulation (soil.py) moved."""
    from scipy.ndimage import map_coordinates
    d=np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)),'delta.npz')); base=np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)),'ground.npy')).astype(float); H=[]
    x=X0+(np.arange(NX)+.5)*CELL; y=Y0+(np.arange(NY)+.5)*CELL
    for k in range(STAGES):
        h=base.copy()
        for n,(x0,y0,x1,y1) in REGION.items():
            i=np.where((x>x0)&(x<x1))[0]; j=np.where((y>y0)&(y<y1))[0]; I,J=np.meshgrid((x[i]-x0)/.08-.5,(y[j]-y0)/.08-.5,indexing='ij'); h[np.ix_(i,j)]+=map_coordinates(d[f'{n}{k}'],[I,J],order=1,mode='nearest')
        H.append(h)
    return np.stack(H).astype(np.float32)
@nb.njit(cache=True)
def _nat(x,y):
    g=np.empty((len(x),len(y)))
    for i in range(len(x)):
        for j in range(len(y)): g[i,j]=natural(x[i],y[j])
    return g
import os
_f=os.path.join(os.path.dirname(os.path.abspath(__file__)),'height.npy')
if not os.path.exists(_f): np.save(_f,build())
HM=np.load(_f); MH=(0,1,2,3); PD=(0,1,2,3)
@nb.njit(fastmath=True,cache=True)
def look(M,x,y):
    a=min(max((x+46.)/.05-.5,0.),1838.); b=min(max((y+34.)/.05-.5,0.),1358.); i=int(a); j=int(b); f=a-i; g=b-j
    return M[i,j]*(1-f)*(1-g)+M[i+1,j]*f*(1-g)+M[i,j+1]*(1-f)*g+M[i+1,j+1]*f*g
def ground(x,y,s,_): return look(HM[int(s)],x,y)
def boxes(stage):
    B=[]; a=lambda x0,y0,z0,x1,y1,z1:B.append((x0,y0,z0,x1,y1,z1))
    for x in np.arange(-44,44,4.): a(x+.05,-32.1,-1,x+3.95,-32,2.4+.3*(int(x/4)%2)); a(x+.05,32,-1,x+3.95,32.1,2.4+.3*(int(x/4)%3==0))
    for y in np.arange(-32,32,4.): a(-44.1,y+.05,-1,-44,y+3.95,2.6); a(44,y+.05,-1,44.1,y+3.95,2.6)
    a(-30,-29,-1,-24,-26.5,2.6); a(-42,-20,-1,-39.5,-14,2.6); a(-22,-29,-1,-16,-26.5,2.6); a(36,24,-1,42,26.5,2.6); a(38,-28,-1,40.5,-22,2.6); a(-41,24,-1,-38.5,30,2.6)
    a(-14,-28,-1,-9.5,-25.8,1.5); a(-13,-28,1.5,-10.8,-25.8,3.1); a(-9.5,-27.3,1.,-6.,-26.8,1.5)
    for x,y in ((-43,0),(43,-6),(0,-31),(-4,30.5),(43,12),(-22,30.5),(22,30.8)): a(x-.12,y-.12,-1,x+.12,y+.12,8.)
    a(-30,27,-1,-24,29,1.3); a(-12,28,-1,-9,30,.8); a(37,-8,-1,40,-3,1.6); a(-42,8,-1,-40,14,1.2); a(12,-30,-1,18,-28,1.)
    # the building: x 9..23, y 9..19, a storey per stage
    a(8.6,8.6,-1,23.4,19.4,.35); F=3.1
    for s in range(stage):
        z=.35+F*s
        for x in (9.,13.5,18.3,22.6):
            for y in (9.,13.8,18.6): a(x,y,z,x+.4,y+.4,z+F-.28)
        a(8.8,8.8,z+F-.28,23.2,19.2,z+F); a(14.5,12.5,z,17.5,15.5,z+F-.28)
        if s<stage-1:
            a(9.,18.85,z,23.,19.,z+F-.28); a(9.,9.,z,9.15,19.,z+F-.28); a(9.,9.,z,23.,9.15,z+1.1); a(22.85,9.,z,23.,19.,z+1.1)
    if stage>0:  # a tower crane
        for z in np.arange(-1,14.,1.5): a(27.2,20.2,z,28.2,21.2,z+1.42)
        a(8.,20.5,14.,34.,20.9,14.6)
    return np.array(B,float)
@nb.njit(fastmath=True,cache=True)
def cast(ox,oy,oz,dx,dy,dz,B,M,far):
    best=far
    for k in range(B.shape[0]):
        t0=0.; t1=best
        for o,d,lo,hi in ((ox,dx,B[k,0],B[k,3]),(oy,dy,B[k,1],B[k,4]),(oz,dz,B[k,2],B[k,5])):
            if abs(d)<1e-9:
                if o<lo or o>hi: t0=1e9
            else:
                a=(lo-o)/d; b=(hi-o)/d
                if a>b: a,b=b,a
                t0=max(t0,a); t1=min(t1,b)
        if t0<t1 and t0>0: best=t0
    dh=np.sqrt(dx*dx+dy*dy); t=.3; L=1.0*dh-dz
    if L<=0 and oz+best*dz>5: return best
    for _ in range(220):
        g=oz+t*dz-look(M,ox+t*dx,oy+t*dy)
        if g<.004: break
        t+=max(g/max(L,.05),.004)
        if t>=best: return best
    return min(t,best)
@nb.njit(parallel=False,fastmath=True,cache=True)
def _scan(P,R,D,B,M,far,out):
    for i in range(D.shape[0]):
        d=D[i]; r=R[i]; x=r[0,0]*d[0]+r[0,1]*d[1]+r[0,2]*d[2]; y=r[1,0]*d[0]+r[1,1]*d[1]+r[1,2]*d[2]; z=r[2,0]*d[0]+r[2,1]*d[1]+r[2,2]*d[2]
        out[i]=cast(P[i,0],P[i,1],P[i,2],x,y,z,B,M,far)
def scan(P,R,D,B,mh,pd,far,out): _scan(P,R,D,B,HM[int(mh)],far,out)
def truth():
    x=X0+(np.arange(NX)+.5)*CELL; y=Y0+(np.arange(NY)+.5)*CELL; r={}
    for n,(x0,y0,x1,y1) in REGION.items():
        m=np.ix_((x>x0)&(x<x1),(y>y0)&(y<y1)); r[n]=[float((HM[s][m].astype(float)-HM[0][m]).sum()*CELL**2) for s in range(STAGES)]
    return r
if __name__=='__main__': print({k:np.round(v,1).tolist() for k,v in truth().items()})
