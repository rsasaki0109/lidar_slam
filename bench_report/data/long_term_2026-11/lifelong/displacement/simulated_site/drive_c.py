"""Site C's surveys: drive.py with another route (2.5 m from the pit), seed and lidar noise (35 mm)."""
import sys,numpy as np
from pathlib import Path
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation as Ro
from rosbags.rosbag2 import CompressionFormat,CompressionMode,Writer
from rosbags.typesys import Stores,get_typestore
import world as W
stage=int(sys.argv[1]); out=sys.argv[2]; rng=np.random.default_rng(4100+stage)
way=np.array([(5.2,-17.),(9.5,-18.2),(19,-17.7),(27,-16.4),(31,-9),(30.5,1),(31.5,12),(29.5,23.8),(15,24.5),(4,22.5),(-7,19.3),(-16,16.4),(-22,15.2),(-26,11.5),(-26.6,5.5),(-24.,1.2),(-19,-.9),(-13.,-3.2),(-5,-1.8),(5,3.6),(16,4.4),(26,3.6),(26,.6),(16,.2),(6.2,-1.6),(3.8,-7),(3.6,-13),(5.2,-17.)],float)
way[1:-1]+=rng.normal(0,.25,(len(way)-2,2)); u=np.r_[0,np.cumsum(np.linalg.norm(np.diff(way,axis=0),axis=1))]; way[-1]=way[0]; sp=CubicSpline(u,way,bc_type='periodic')
f=np.linspace(0,u[-1],20000); p=sp(f); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; LEN=s[-1]
V=2.; T0=4.; RAMP=3.; T=T0+LEN*1.03/V+RAMP
def dist(t):
    a=np.clip(t-T0,0,None); return np.where(a<RAMP,V*(a**2/(2*RAMP)-0)+V*RAMP/(4*np.pi**2)*(np.cos(2*np.pi*np.clip(a/RAMP,0,1))-1)*.5,V*(a-RAMP/2))
dt=.002; t=np.arange(0,T,dt); q=dist(t)%LEN; xy=np.stack([np.interp(q,s,p[:,k]) for k in (0,1)],1)
from scipy.ndimage import gaussian_filter1d as gf
off=np.clip((t-T0)/5,0,1); xy=np.stack([gf(xy[:,k],60) for k in (0,1)],1)
d1=sp(np.interp(q,s,f),1); yaw=gf(np.unwrap(np.arctan2(d1[:,1],d1[:,0])),150)
mh,pd=W.MH[stage],W.PD[stage]; gz=lambda a,b:np.array([W.ground(x,y,mh,pd) for x,y in zip(a,b)])
c,si=np.cos(yaw),np.sin(yaw); l=.6; fr,bk=gz(xy[:,0]+l*c,xy[:,1]+l*si),gz(xy[:,0]-l*c,xy[:,1]-l*si); le,ri=gz(xy[:,0]-l*si,xy[:,1]+l*c),gz(xy[:,0]+l*si,xy[:,1]-l*c)
pitch=gf(-np.arctan2(fr-bk,2*l),80)+off*.006*np.sin(2*np.pi*1.7*t+1); roll=gf(np.arctan2(le-ri,2*l),80)+off*.007*np.sin(2*np.pi*1.3*t)
z=gf((fr+bk+le+ri)/4,80)+2.2+off*.006*np.sin(2*np.pi*2.3*t); P=np.c_[xy,z]; Q=Ro.from_euler('ZYX',np.c_[yaw,pitch,roll]); M=Q.as_matrix()
acc=np.gradient(np.gradient(P,dt,axis=0),dt,axis=0); sf=np.einsum('nji,nj->ni',M,acc+[0,0,9.81]); w=np.zeros_like(P); w[1:-1]=(Q[:-2].inv()*Q[2:]).as_rotvec()/(2*dt)
ba,bg=rng.normal(0,.03,3),rng.normal(0,.002,3); print('stage',stage,'length %.0f m, %.0f s'%(LEN,T),'max acc',np.abs(acc[t<T-2]).max().round(2),'gyro',np.abs(w[t<T-2]).max().round(2),flush=True)
B=W.boxes(stage); el=np.radians(np.linspace(-42,14,48)); NA=720; az=np.arange(NA)*2*np.pi/NA
E,A=np.meshgrid(el,az); D=np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],-1).reshape(-1,3); rel=np.repeat(np.arange(NA)/NA*.1,len(el))
ts=get_typestore(Stores.ROS2_HUMBLE); X=ts.types; BASE=1_800_000_000*10**9+stage*86400*30*10**9
def hdr(ns,fr): return X['std_msgs/msg/Header'](stamp=X['builtin_interfaces/msg/Time'](sec=int(ns//10**9),nanosec=int(ns%10**9)),frame_id=fr)
fields=[X['sensor_msgs/msg/PointField'](name=n,offset=4*i,datatype=7,count=1) for i,n in enumerate(('x','y','z','intensity','t'))]; v3=X['geometry_msgs/msg/Vector3']; z9=np.zeros(9)
wr=Writer(out,version=8); wr.set_compression(CompressionMode.MESSAGE,CompressionFormat.ZSTD); wr.open()
lc=wr.add_connection('/points','sensor_msgs/msg/PointCloud2',typestore=ts); ic=wr.add_connection('/imu','sensor_msgs/msg/Imu',typestore=ts)
def imu_until(k0,tend):
    k=k0
    while k<len(t) and t[k]<=tend:
        if k%5==0:  # 100 Hz
            ns=BASE+int(round(t[k]*1e9)); a=sf[k]+ba+rng.normal(0,.03,3); g=w[k]+bg+rng.normal(0,.0015,3)
            m=X['sensor_msgs/msg/Imu'](header=hdr(ns,'imu'),orientation=X['geometry_msgs/msg/Quaternion'](x=0.,y=0.,z=0.,w=1.),orientation_covariance=np.r_[-1.,z9[1:]],angular_velocity=v3(*map(float,g)),angular_velocity_covariance=z9,linear_acceleration=v3(*map(float,a)),linear_acceleration_covariance=z9); wr.write(ic,ns,ts.serialize_cdr(m,m.__msgtype__))
        k+=1
    return k
k=0; rg=np.empty(len(D)); n=0
for i in range(int((T-2.5)/.1)):
    t0=.1+i*.1; k=imu_until(k,t0+.105); j=np.clip(np.round((t0+rel)/dt).astype(int),0,len(t)-1); W.scan(P[j],M[j],D,B,mh,pd,60.,rg)
    ok=(rg<59.9)&(rng.random(len(rg))>.03); r=rg[ok]+rng.normal(0,.035,ok.sum()); a=np.zeros(ok.sum(),dtype=[(c_,'<f4') for c_ in ('x','y','z','i','t')]); pt=D[ok]*r[:,None]; a['x'],a['y'],a['z'],a['i'],a['t']=pt[:,0],pt[:,1],pt[:,2],50,rel[ok]; n+=len(a); ns=BASE+int(round(t0*1e9))
    m=X['sensor_msgs/msg/PointCloud2'](header=hdr(ns,'lidar'),height=1,width=len(a),fields=fields,is_bigendian=False,point_step=20,row_step=20*len(a),data=np.frombuffer(a.tobytes(),np.uint8),is_dense=True); wr.write(lc,ns+100_000_000,ts.serialize_cdr(m,m.__msgtype__))
wr.close(); np.savez(Path(out).parent/f'truth{stage}.npz',t=BASE*1e-9+t[::25],P=P[::25],q=Q[::25].as_quat()); print('points',n)
