"""Site C's ground before any work: python ground_c.py writes ground.npy (0.05 m cells)."""
import numpy as np, numba as nb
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
    rng=np.random.default_rng(42); x=X0+(np.arange(NX)+.5)*CELL; y=Y0+(np.arange(NY)+.5)*CELL; XX,YY=np.meshgrid(x,y,indexing='ij'); nat=_nat(x,y)
    # the stockpile: loads tipped side by side and on top, each an uneven cone at about the angle of repose
    loads=[[(14.5,-11.5,1.05),(17.4,-10.2,1.2),(20.4,-11.3,.95)],[(16.,-10.8,2.1),(19.2,-10.4,2.25),(22.4,-10.8,1.35),(12.8,-9.6,1.2)],[(17.3,-10.6,3.35),(20.6,-10.7,2.95),(14.2,-10.6,2.3),(23.6,-9.8,1.6),(18.6,-8.3,1.9)]]
    lump=fbm(rng,(2.2,.9,.4),(.10,.05,.022)); warp=fbm(rng,(3.5,),(.45,)); heap=np.zeros((NX,NY)); H=[nat.copy()]; P=[heap.copy()]
    pit=np.zeros((NX,NY)); w2=fbm(rng,(4.,1.5),(.5,.16)); l2=fbm(rng,(2.5,.8,.35),(.07,.035,.018)); deps=(1.0,1.75,2.4); grow=(5.2,5.8,6.4)
    for k in range(3):
        c=np.zeros((NX,NY))
        for (cx,cy,h) in loads[k]:
            th=np.arctan2(YY-cy,XX-cx); r=np.hypot(XX-cx,YY-cy)*(1+.09*np.sin(2*th+cx*3)+.06*np.sin(3*th+cy*5+k))+.25*warp; c=np.logaddexp(c*7,(h-.60*np.sqrt(r*r+.35)+.60*.59)*7)/7
        c=np.clip(c-np.log(2)/7,0,None); c=np.maximum(heap,gaussian_filter(np.clip(c+lump*np.clip(c/.6,0,1),0,None),1.5)); heap=np.where(c>.02,c,0.); P.append(heap)
        ex=np.maximum(np.abs(XX+20.)-grow[k]*.55,0); q=np.hypot(ex,(YY-8.-.12*(XX+20))*1.05)-(1.5+.55*k)+w2*1.1; d=np.clip(deps[k]-.52*np.clip(q,0,None),0,None)
        d=np.logaddexp(d*6,0)/6-np.log(2)/6; d=np.clip(d,0,None);
        d=np.maximum(pit,gaussian_filter(np.clip(d+l2*np.clip(d/.6,0,1),0,None),2.)); pit=np.where(d>.02,d,0.); H.append(nat+heap-pit)
    # bare ground is not smooth either
    tex=fbm(rng,(1.6,.5),(.012,.006)); return np.stack([h+tex for h in H]).astype(np.float32)
@nb.njit(cache=True)
def _nat(x,y):
    g=np.empty((len(x),len(y)))
    for i in range(len(x)):
        for j in range(len(y)): g[i,j]=natural(x[i],y[j])
    return g
if __name__ == '__main__':
    np.save('ground.npy', build()[0])
