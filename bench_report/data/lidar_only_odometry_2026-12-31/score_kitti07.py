"""score_kitti07.py KITTI_DIR TRAJ...: ATE, t_rel, r_rel; KITTI_DIR holds 07/calib, poses/, stamps.npy."""
import sys,json,numpy as np
from scipy.spatial.transform import Rotation as R
sys.path[:0]=['scripts']  # run from the repository root
from kitti_metrics import compute_kitti_errors
K=sys.argv[1] + '/'
def rd(p): return {l.split(':')[0]:np.array([float(x) for x in l.split(':',1)[1].split()]) for l in open(p) if ':' in l and 'calib_time' not in l}
c=rd(K+'07/calib/calib_velo_to_cam.txt'); Tr=np.eye(4); Tr[:3,:3]=c['R'].reshape(3,3); Tr[:3,3]=c['T']
r=np.eye(4); r[:3,:3]=rd(K+'07/calib/calib_cam_to_cam.txt')['R_rect_00'].reshape(3,3); Tr=r@Tr
P=np.loadtxt(K+'poses/dataset/poses/07.txt').reshape(-1,3,4); G=np.tile(np.eye(4),(len(P),1,1)); G[:,:3]=P; G=np.linalg.inv(Tr)@G@Tr
t=np.load(K+'stamps.npy')*1e-9
for p in sys.argv[2:]:
    e=np.loadtxt(p); T=np.tile(np.eye(4),(len(e),1,1)); T[:,:3,:3]=R.from_quat(e[:,4:8]).as_matrix(); T[:,:3,3]=e[:,1:4]
    if 'imu' in p: B=np.eye(4); B[:3,:3]=R.from_quat([-0.007412088,0.001015086,0.000385188,0.999971941]).as_matrix(); B[:3,3]=[0.810543972,-0.307054372,0.802723995]; T=T@B
    k=np.abs(t[:,None]-e[None,:,0]).argmin(1); ok=np.abs(t-e[k,0])<.02; g,s=G[ok],T[k[ok]]
    x,y=s[:,:3,3],g[:,:3,3]; a,b=x-x.mean(0),y-y.mean(0); u,_,v=np.linalg.svd(a.T@b); Q=v.T@np.diag([1,1,np.sign(np.linalg.det(v.T@u.T))])@u.T; n=np.linalg.norm(a@Q.T-b,axis=1)
    m=compute_kitti_errors(g,s); print(p.split('/')[-2],ok.sum(),'rmse %.3f max %.3f t_rel %.3f%% r_rel %.5f deg/m'%(np.sqrt((n**2).mean()),n.max(),m['t_rel_percent_avg'],m['r_rel_deg_per_m_avg']))
