# Stream a UrbanNav ROS 1 bag; keep LiDAR (x y z int16 x 2.5 mm, t uint16 x 2 us) and IMU.
import sys,struct,subprocess
sys.path.insert(0,'/home/user/lidar_slam/scripts')
import numpy as np, importlib.util
s=importlib.util.spec_from_file_location('d','/home/user/lidar_slam/scripts/download_urbannav_hk.py');d=importlib.util.module_from_spec(s);s.loader.exec_module(d)
url,out,maxs=sys.argv[1],sys.argv[2],float(sys.argv[3])
ros1=d.get_typestore(d.Stores.ROS1_NOETIC)
p=subprocess.Popen(['curl','-sfL','--retry','5','https://drive.usercontent.google.com/download?id='+url+'&export=download&confirm=t'],stdout=subprocess.PIPE,bufsize=1<<20);st=p.stdout
assert d.read_exact(st,13)==b'#ROSBAG V2.0\n'
fl=open(out+'/lidar.bin','wb');fi=open(out+'/imu.bin','wb');topics={};n=0;first=None;done=False;seen={}
while not done:
    try:(h,)=struct.unpack('<I',d.read_exact(st,4))
    except EOFError:break
    H=d.header_fields(d.read_exact(st,h));(l,)=struct.unpack('<I',d.read_exact(st,4));data=d.read_exact(st,l)
    if H['op'][0]!=d.OP_CHUNK:continue
    if H['compression']==b'lz4':
        import lz4.frame;data=lz4.frame.decompress(data)
    else: assert H['compression']==b'none',H['compression']
    for a,b in d.records(data):
        o=a['op'][0]
        if o==d.OP_CONNECTION: topics[struct.unpack('<I',a['conn'])[0]]=a['topic'].decode();continue
        if o!=d.OP_MESSAGE:continue
        t=topics.get(struct.unpack('<I',a['conn'])[0]);seen[t]=seen.get(t,0)+1
        if t=='/imu/data':
            m=ros1.deserialize_ros1(bytes(b),'sensor_msgs/msg/Imu');w,c=m.angular_velocity,m.linear_acceleration
            fi.write(struct.pack('<q6d',d.stamp_ns(m.header.stamp),c.x,c.y,c.z,w.x,w.y,w.z))
        elif t=='/velodyne_points':
            m=ros1.deserialize_ros1(bytes(b),'sensor_msgs/msg/PointCloud2');ns=d.stamp_ns(m.header.stamp);first=first or ns
            if maxs and (ns-first)*1e-9>maxs:done=True;break
            dt=np.dtype({'names':[f.name for f in m.fields],'formats':[{7:'<f4',8:'<f8',4:'<u2',2:'u1',6:'<u4'}[f.datatype] for f in m.fields],'offsets':[f.offset for f in m.fields],'itemsize':m.point_step})
            q=np.frombuffer(bytes(m.data),dt);tm=q['time'].astype(float);xyz=np.stack([q['x'],q['y'],q['z']],1).astype(float);r=np.linalg.norm(xyz,axis=1);ok=(r>.7)&(r<80)
            t0=tm[ok].min();ns+=int(round(t0*1e9))
            if n<2:print([(f.name,f.datatype) for f in m.fields],len(q),ok.sum(),'time',tm.min(),tm.max(),'int',q['intensity'].min(),q['intensity'].max(),flush=True)
            e=np.zeros((ok.sum(),5),'<i2');e[:,:3]=np.round(xyz[ok]/0.0025);e[:,3]=np.clip(np.round((tm[ok]-t0)/4e-6),0,32767);e[:,4]=np.clip(q['intensity'][ok]*16,0,32767);q=e
            fl.write(struct.pack('<qq',ns,len(q)));fl.write(e.tobytes());n+=1
            if n%500==0:print(n,round((ns-first)*1e-9),'s',fl.tell()>>20,'MB',flush=True)
p.kill();print('scans',n,seen)
