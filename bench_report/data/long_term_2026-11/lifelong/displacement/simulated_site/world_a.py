"""A simulated construction site in four stages: a stockpile that grows, a pit that is dug, a building that rises."""
import numpy as np, numba as nb
STAGES=4
MOUND=dict(c=(-20.,8.),half=4.,slope=np.tan(np.radians(29))); MH=(0.,1.3,2.5,3.6)
PIT=dict(c=(18.,-10.),hx=4.5,hy=2.5,slope=np.tan(np.radians(30))); PD=(0.,.9,1.7,2.4)
@nb.njit(fastmath=True,cache=True)
def natural(x,y): return .12*np.sin(x*.11+.4)*np.cos(y*.09)+.05*np.sin(x*.37)*np.sin(y*.31+1.)+.004*x
@nb.njit(fastmath=True,cache=True)
def ground(x,y,mh,pd):
    z=natural(x,y); rough=.025*np.sin(2.1*x)*np.sin(1.7*y+.5)
    dx=max(abs(x+20.)-4.,0.); r=np.sqrt(dx*dx+(y-8.)**2); h=mh-.5543*r
    if h>0: z+=h+rough*min(1.,h)
    ex=max(abs(x-18.)-4.5,0.); ey=max(abs(y+10.)-2.5,0.); q=np.sqrt(ex*ex+ey*ey); k=pd-.5774*q
    if k>0: z-=k+rough*min(1.,k)
    return z
def boxes(stage):
    B=[]; a=lambda x0,y0,z0,x1,y1,z1:B.append((x0,y0,z0,x1,y1,z1))
    for x in np.arange(-44,44,4.): a(x+.05,-32.1,-1,x+3.95,-32,2.4+.3*(int(x/4)%2)); a(x+.05,32,-1,x+3.95,32.1,2.4+.3*(int(x/4)%3==0))
    for y in np.arange(-32,32,4.): a(-44.1,y+.05,-1,-44,y+3.95,2.6); a(44,y+.05,-1,44.1,y+3.95,2.6)
    a(-42,-29,-1,-36,-26.5,2.6); a(-34.5,-29.5,-1,-28.5,-27,2.6); a(-42,-29,2.6,-36,-26.5,5.2); a(36,24,-1,42,26.5,2.6); a(38,-28,-1,40.5,-22,2.6); a(-41,24,-1,-38.5,30,2.6)
    a(-14,-28,-1,-9.5,-25.8,1.5); a(-13,-28,1.5,-10.8,-25.8,3.1); a(-9.5,-27.3,1.,-6.,-26.8,1.5)
    for x,y in ((-43,0),(43,-6),(0,-31),(-4,30.5),(43,12),(-22,30.5),(22,30.8)): a(x-.12,y-.12,-1,x+.12,y+.12,8.)
    a(-8,26,-1,-3,29,.9); a(0,27,-1,4,29,1.4); a(36,2,-1,38,6,1.1); a(-42,8,-1,-40,14,1.2); a(12,-30,-1,18,-28,1.)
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
def cast(ox,oy,oz,dx,dy,dz,B,mh,pd,far):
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
    dh=np.sqrt(dx*dx+dy*dy); t=.3; L=.75*dh-dz
    if L<=0 and oz+best*dz>5: return best
    for _ in range(140):
        g=oz+t*dz-ground(ox+t*dx,oy+t*dy,mh,pd)
        if g<.004: break
        t+=max(g/max(L,.05),.004)
        if t>=best: return best
    return min(t,best)
@nb.njit(parallel=False,fastmath=True,cache=True)
def scan(P,R,D,B,mh,pd,far,out):
    for i in range(D.shape[0]):
        d=D[i]; r=R[i]; x=r[0,0]*d[0]+r[0,1]*d[1]+r[0,2]*d[2]; y=r[1,0]*d[0]+r[1,1]*d[1]+r[1,2]*d[2]; z=r[2,0]*d[0]+r[2,1]*d[1]+r[2,2]*d[2]
        out[i]=cast(P[i,0],P[i,1],P[i,2],x,y,z,B,mh,pd,far)
def true_grid(stage,step=.05):
    x=np.arange(-44,44,step)+step/2; y=np.arange(-32,32,step)+step/2; return x,y,_grid(x,y,MH[stage],PD[stage])
@nb.njit(cache=True)
def _grid(x,y,mh,pd):
    g=np.empty((len(x),len(y)))
    for i in range(len(x)):
        for j in range(len(y)): g[i,j]=ground(x[i],y[j],mh,pd)
    return g
REGION={'mound':(-32,-2,-8,18),'pit':(6,-21,30,1)}
def truth():
    G=[true_grid(s) for s in range(STAGES)]; x,y,_=G[0]; r={}
    for n,(x0,y0,x1,y1) in REGION.items():
        m=np.ix_((x>x0)&(x<x1),(y>y0)&(y<y1)); r[n]=[float(((G[s][2]-G[0][2])[m]).sum()*.0025) for s in range(STAGES)]
    return r
if __name__=='__main__': print({k:np.round(v,1).tolist() for k,v in truth().items()})
