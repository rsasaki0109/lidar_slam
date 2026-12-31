"""Site C: the part of the pit that a survey has fewer than 5 points per 0.5 m square on (unseen_c.py CHANGE)."""
import sys,numpy as np, world as W
from scipy.ndimage import map_coordinates
from lidarslam import displacement as dp
k=int(sys.argv[1]); f=np.load('frame.npz'); R,t=f['R'],f['t']; A,B=(dp._voxel(np.load(f'c_000{i}.npy').astype(float),dp.POINT_LEAF_M) for i in (k,k+1))
x=W.X0+(np.arange(W.NX)+.5)*.05; y=W.Y0+(np.arange(W.NY)+.5)*.05; i=(x>-32)&(x<-8); j=(y>-2)&(y<18); d=(W.HM[k+1]-W.HM[k])[np.ix_(i,j)].astype(float); X,Y=np.meshgrid(x[i],y[j],indexing='ij'); a=.0025
print(k,'pit: volume where the change is over 2 m: %.1f of %.1f'%(d[d<-2].sum()*a,d.sum()*a))
def grid(P): q=P@R.T+t; m=(q[:,0]>-32)&(q[:,0]<-8)&(q[:,1]>-2)&(q[:,1]<18); g=np.zeros((48,40),int); np.add.at(g,(((q[m,0]+32)/.5).astype(int).clip(0,47),((q[m,1]+2)/.5).astype(int).clip(0,39)),1); return g
v=np.add.reduceat(np.add.reduceat(d,np.arange(0,480,10),0),np.arange(0,400,10),1)*a; ga,gb=grid(A),grid(B); hole=(ga<5)|(gb<5); print('   on squares with under 5 points in one map: %.1f m3 (%d squares); before %.1f, after %.1f'%(v[hole].sum(),(hole&(abs(v)>.02)).sum(),v[ga<5].sum(),v[gb<5].sum()))
