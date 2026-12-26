"""Vertical RMSE of the Keble updates with and without the height corrections (diagnostic of
"The map with a session that never anchored, on Keble College"; not preregistered).

  keble_profile.py OXFORD_DATA_DIR   (from the bench directory with keble/ and gt/)
"""
import sys; O=sys.argv[1]; sys.path[:0]=[O,O+'/../lifelong/accuracy']
import numpy as np, spires_ape, json, tempfile
from pathlib import Path
from store_ape import umeyama
from lidarslam.store import Store
from lidarslam.height_check import submap_poses
s=Store.open('keble/store'); d=spires_ape.collect(s,'gt',['2024-03-12-keble-college-'+n for n in ('02','03','04','05')])
R,t=umeyama(d['0000']['store'],d['0000']['truth']); out={}
for e in s.sessions:
    if e['id'] not in ('0001','0003'): continue
    v=d[e['id']]
    with tempfile.TemporaryDirectory() as tmp:
        for f in s.session_dir(e['id']).iterdir():
            if f.name!='store_submap_poses.npy': (Path(tmp)/f.name).symlink_to(f.resolve())
        r={}
        for n,T in (('no_corrections',e.get('store_from_session_uncorrected',e['store_from_session'])),('tilt_only',e['store_from_session'])):
            p=submap_poses([tmp],[np.asarray(T)])[0][v['index'],:3,3]; x=p@R.T+t-v['truth']; r[n]=round(float(np.sqrt(np.mean(x[:,2]**2))),4)
            if n=='tilt_only': dz=v['store'][:,2]-p[:,2]
    x=v['store']@R.T+t-v['truth']; r['as_committed']=round(float(np.sqrt(np.mean(x[:,2]**2))),4)
    big=np.abs(dz)>.3; r['submaps_moved_over_0.3m']=int(big.sum()); r['index_range']=[int(v['index'][big].min()),int(v['index'][big].max())] if big.any() else None
    out[e['id']]=r
print(json.dumps(out,indent=1)); json.dump(out,open('keble_profile.json','w'),indent=1)
