"""Offline check of blind-zone edge down-weighting: run_b.py 'RUNS/*' out.json (see the roadmap)."""
import sys,json,csv,glob,math,random
import numpy as np
sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)));from reopt import *
def blindinfo(run):
    w=json.load(open(run+'/world.json'));sx,sy,sth=w['start'];c,s=math.cos(sth),math.sin(sth)
    big=[(b['min'][:2],b['max'][:2]) for b in w['boxes'][1:] if max(b['max'][0]-b['min'][0],b['max'][1]-b['min'][1])>1]
    fr=list(csv.DictReader(open(run+'/frames.csv')));cache={}
    flags=[];axes=[]
    for r in fr:
        tx,ty=float(r['truth_x']),float(r['truth_y']);wx,wy=sx+c*tx-s*ty,sy+s*tx+c*ty;k=(round(wx),round(wy))
        if k not in cache:
            hx=[ray(big,wx,wy,1,0),ray(big,wx,wy,-1,0)];hy=[ray(big,wx,wy,0,1),ray(big,wx,wy,0,-1)]
            ax=(hx,0.0) if sum(hx)>sum(hy) else (hy,math.pi/2)
            cache[k]=(min(ax[0])>70, ax[1]-sth)   # axis angle in odom/truth frame
        flags.append(cache[k][0]);axes.append(cache[k][1])
    ts=np.array([float(r['t']) for r in fr])+dm.FRAME_S
    return ts,np.array(flags),np.array(axes)
def ranks(x): return np.argsort(np.argsort(x)).astype(float)
def scale_axis(I,phi,sc):
    u=np.array([math.cos(phi),math.sin(phi)]);S=np.eye(3);S[:2,:2]+= (math.sqrt(sc)-1)*np.outer(u,u)
    return S@I@S
out={}
for run in sorted(glob.glob(sys.argv[1])):
    name=run.split('/')[-1][:-14]
    V,E=load(run);raw=np.loadtxt(run+'/slam/trajectory_raw.tum',ndmin=2)
    loops={(int(l['from']),int(l['to'])) for l in csv.DictReader(open(run+'/slam/loop_edges.csv'))}
    ts,fl,axs=blindinfo(run)
    st=raw[:,0]-dm.STAMP0
    def frac(a,b):
        m=(ts>=st[a])&(ts<=st[b]); return fl[m].mean() if m.any() else 0.0
    def axis_in_a(a,b):
        m=(ts>=st[a])&(ts<=st[b]); phi=axs[m][0] if m.any() else 0.0
        return phi-raw_yaw[a]
    raw_yaw=[dm.yaw_of(raw[i,4:8]) for i in range(len(raw))]
    # correlation on consecutive edges
    bf=[];err=[]
    fx=np.genfromtxt(run+'/frames.csv',delimiter=',',names=True,dtype=None,encoding=None)
    tsx=fx['t'].astype(float)+dm.FRAME_S
    def T(s): return np.array([np.interp(s,tsx,fx['truth_x'].astype(float)),np.interp(s,tsx,fx['truth_y'].astype(float))]),np.interp(s,tsx,np.unwrap(fx['truth_yaw'].astype(float)))
    for a,b,_,_ in E:
        if b-a!=1 or b>=len(raw): continue
        ra=raw[a,1:3];rb=raw[b,1:3];wa=raw_yaw[a];d=rb-ra;ro=np.array([math.cos(wa)*d[0]+math.sin(wa)*d[1],-math.sin(wa)*d[0]+math.cos(wa)*d[1]])
        (pa,ya),(pb,_)=T(st[a]),T(st[b]);d=pb-pa;rt=np.array([math.cos(ya)*d[0]+math.sin(ya)*d[1],-math.sin(ya)*d[0]+math.cos(ya)*d[1]])
        bf.append(frac(a,b));err.append(float(np.hypot(*(ro-rt))))
    bf=np.array(bf);err=np.array(err)
    rho=float(np.corrcoef(ranks(bf),ranks(err))[0,1]) if np.ptp(bf)>0 else None
    eb=err[bf>0];en=err[bf==0]
    share=float((err[bf>0]**2).sum()/(err**2).sum())
    # re-optimizations
    odo=[k for k,e in enumerate(E) if (e[0],e[1]) not in loops and e[1]<len(raw)]
    blind=[k for k in odo if frac(E[k][0],E[k][1])>0]
    def variant(sel,mode,sc):
        E2=[list(e) for e in E]
        for k in sel:
            a,b=E2[k][0],E2[k][1]
            if mode=='axis': E2[k][3]=scale_axis(E2[k][3],axis_in_a(a,b),sc)
            else: I=E2[k][3].copy(); I[:2,:]*=math.sqrt(sc); I[:,:2]*=math.sqrt(sc); E2[k][3]=I
        return ate(run,optimize(V,E2))
    base=ate(run,optimize(V,E))
    r={'rho':rho,'err_blind_med':float(np.median(eb)) if len(eb) else None,'err_other_med':float(np.median(en)),
       'blind_edge_share':float((bf>0).mean()),'err2_share_blind':share,'base':base,
       'axis05':variant(blind,'axis',0.05),'axis01':variant(blind,'axis',0.01),'iso05':variant(blind,'iso',0.05)}
    rnd=random.Random(0);ctl=[]
    nonb=[k for k in odo if k not in set(blind)]
    for _ in range(3):
        sel=rnd.sample(nonb,min(len(blind),len(nonb))) if blind else []
        ctl.append(variant(sel,'iso',0.05))
    r['random_iso05']=float(np.mean(ctl))
    out[name]=r
    print(name,{k:(round(v,4) if isinstance(v,float) else v) for k,v in r.items()},flush=True)
json.dump(out,open(sys.argv[2],'w'),indent=1)
