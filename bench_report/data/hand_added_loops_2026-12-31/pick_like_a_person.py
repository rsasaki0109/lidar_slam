"""The person of the page: of the map without loops, joins passes that lie near each other with
"Bring together" (same position, heading as in the map). No ground truth. pick.py map.tum out.csv n [radius]"""
import sys,numpy as np
from scipy.spatial.transform import Rotation as R
a=np.loadtxt(sys.argv[1]); n=int(sys.argv[3]); rad=sys.argv[4] if len(sys.argv)>4 else '2'
p=a[:,1:4]; q=R.from_quat(a[:,4:8]); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
used=[]; rows=[]
D=np.linalg.norm(p[:,None,:2]-p[None,:,:2],axis=2); 
c=[(D[i,j],i,j) for i in range(len(p)) for j in range(i+1,len(p)) if s[j]-s[i]>60 and D[i,j]<4]
for d,i,j in sorted(c,key=lambda x:(-(x[2]-x[1])//50,x[0])):
    if all(abs(j-v)>25 or abs(i-u)>25 for u,v in used):
        used.append((i,j)); r=(q[i].inv()*q[j]).as_quat(); rows.append(','.join(map(str,(i,j,rad,0,0,0,*r)))); print(i,j,'apart in the map %.2f m, dz %.2f'%(d,p[j,2]-p[i,2]))
    if len(used)==n: break
open(sys.argv[2],'w').write('from,to,search_radius_m,tx,ty,tz,qx,qy,qz,qw\n'+'\n'.join(rows)+'\n')
