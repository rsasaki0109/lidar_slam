"""oxfetch.py SEQ OUTDIR [workers]: Oxford Spires LiDAR+IMU -> OUTDIR/in.bag (ROS 1) + OUTDIR/in.bin (GLIM dump)."""
import sys,types,struct,csv,subprocess,concurrent.futures as cf,numpy as np
from pathlib import Path
for n in ('rclpy','rclpy.serialization','rosbag2_py','builtin_interfaces','builtin_interfaces.msg','sensor_msgs','sensor_msgs.msg'):
    m=sys.modules[n]=types.ModuleType(n)
    for a in ('Time','Imu','PointCloud2','PointField'): setattr(m,a,None)
seq,out=sys.argv[1],Path(sys.argv[2]); W=int(sys.argv[3]) if len(sys.argv)>3 else 8
U=f'https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main/sequences/{seq}'
out.mkdir(parents=True,exist_ok=True)
subprocess.run(['curl','-sSL','--fail','-o',str(out/'imu.csv'),U+'/raw/imu.csv'],check=True)
src=open(Path(__file__).resolve().parents[2] / 'scripts/oxford_to_ros2.py').read()
sys.argv=['x',U+'/raw/lidar-clouds.zip',str(out/'imu.csv'),'none',str(W)]
ox={'__name__':'ox'}; exec(compile(src,'oxford_to_ros2','exec'),ox)
import os
Z=str(out/'c.zip')
if not Path(Z+'.ok').exists():  # one request for the whole archive: a request per scan gets HTTP 429
    subprocess.run(['curl','-sSL','--fail','--retry','5','--retry-delay','60','-C','-','-o',Z,U+'/raw/lidar-clouds.zip'],check=True); open(Z+'.ok','w')
fd=os.open(Z,os.O_RDONLY); ox['fetch']=lambda a,b: os.pread(fd,b-a+1,a); ox['archive_size']=lambda: os.path.getsize(Z)
from rosbags.rosbag1 import Writer
from rosbags.typesys import get_typestore,Stores
ts=get_typestore(Stores.ROS1_NOETIC); T=ts.types
H=lambda ns,f:T['std_msgs/msg/Header'](seq=0,stamp=T['builtin_interfaces/msg/Time'](sec=int(ns//10**9),nanosec=int(ns%10**9)),frame_id=f)
V=T['geometry_msgs/msg/Vector3']; Q=T['geometry_msgs/msg/Quaternion']; Z9=np.zeros(9)
PF=T['sensor_msgs/msg/PointField']
fields=[PF(name=n,offset=4*i,datatype=7,count=1) for i,n in enumerate(('x','y','z','intensity','t'))]
rows=[(int(r['secs'])*10**9+int(r['nsecs']),[float(r[k]) for k in('acc_x','acc_y','acc_z','ang_vel_x','ang_vel_y','ang_vel_z')]) for r in csv.DictReader(open(out/'imu.csv'))]
rows.sort(key=lambda r:r[0])
mem=ox['central_directory'](ox['archive_size']()); print(len(mem),'scans',len(rows),'imu',flush=True)
(out/'in.bag').unlink(missing_ok=True)
with Writer(out/'in.bag') as w, open(out/'in.bin','wb') as o:
    cl=w.add_connection('/hesai/pandar','sensor_msgs/msg/PointCloud2',typestore=ts); ci=w.add_connection('/imu','sensor_msgs/msg/Imu',typestore=ts)
    i=0
    def imu(until):
        global i
        while i<len(rows) and rows[i][0]<=until:
            t,v=rows[i]; i+=1
            m=T['sensor_msgs/msg/Imu'](header=H(t,'imu'),orientation=Q(x=0.,y=0.,z=0.,w=1.),orientation_covariance=Z9,angular_velocity=V(*v[3:]),angular_velocity_covariance=Z9,linear_acceleration=V(*v[:3]),linear_acceleration_covariance=Z9)
            w.write(ci,t,ts.serialize_ros1(m,'sensor_msgs/msg/Imu')); o.write(b'I'+struct.pack('<7d',t*1e-9,*v))
    with cf.ThreadPoolExecutor(W) as pool:
        for b in range(0,len(mem),4*W):
            for name,raw in pool.map(ox['load_member'],mem[b:b+4*W]):
                p=ox['parse_pcd'](raw); tn=np.round(p['timestamp']*1e9).astype(np.int64); t0,t1=int(tn.min()),int(tn.max())
                ok=np.isfinite(p['x'])&(p['x']**2+p['y']**2+p['z']**2>.01)
                a=np.stack([p['x'],p['y'],p['z'],p['intensity'].astype('f4'),((tn-t0)*1e-9).astype('f4')],1).astype('<f4')[ok]
                imu(t1)
                m=T['sensor_msgs/msg/PointCloud2'](header=H(t0,'pandar'),height=1,width=len(a),fields=fields,is_bigendian=False,point_step=20,row_step=20*len(a),data=a.view(np.uint8).ravel(),is_dense=True)
                w.write(cl,t1,ts.serialize_ros1(m,'sensor_msgs/msg/PointCloud2'))
                o.write(b'P'+struct.pack('<dI',t0*1e-9,len(a))+a[:,[0,1,2,4,3]].tobytes())
    imu(10**20)
os.remove(Z); print('done')
