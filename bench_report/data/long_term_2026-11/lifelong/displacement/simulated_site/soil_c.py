"""Earth moving on a height field, with the soil conserved.

Two layers: undisturbed ground (stands at up to ~62 deg) and loosened soil on it (rests at ~33 deg, 1.2 times the volume).
Buckets cut what their lip passes through and no more; what is cut is carried, tipped and poured, and slides until it rests.
Site C (roadmap, "Volumes on sides too steep for a core"); needs ground.npy (ground_c.py).
Run: python soil_c.py  -> work/ (per-frame terrain, clods, machine keys) and delta.npz (terrain at the surveys)."""
import numpy as np, numba as nb, json, os, sys
from scipy.ndimage import gaussian_filter, map_coordinates
Q=.08; REG={'pit':(-32,-2,-8,18),'mound':(6,-21,30,1)}; SWELL=1.2; CAP=1.5; NB=5; FPS=30
LOADS=[3,3,3]; CYC=[[.7]*3]*3; GAP=.75; LEAD=.35
TRAV,REV,DUMP,RET=1.45,.65,1.15,1.6
HB=np.load('ground.npy')   # the site before any work (0.05 m)
def h0(n):
    x0,y0,x1,y1=REG[n]; nx,ny=int(round((x1-x0)/Q)),int(round((y1-y0)/Q)); X,Y=np.meshgrid(x0+(np.arange(nx)+.5)*Q,y0+(np.arange(ny)+.5)*Q,indexing='ij')
    return X,Y,map_coordinates(HB,[(X+46)/.05-.5,(Y+34)/.05-.5],order=1)
gz=lambda x,y:float(map_coordinates(HB,[[(x+46)/.05-.5],[(y+34)/.05-.5]],order=1)[0])
@nb.njit(fastmath=True,cache=True)
def relax(B,L,mu,mb,mv,it,seed,Q,swell):
    """Loose soil steeper than its angle of repose, and banks steeper than they can stand, slide to the lowest neighbour."""
    nx,ny=B.shape; mx=0.
    for k in range(it):
        s=(seed+k)&3
        for a in range(1,nx-1):
            i=a if s&1 else nx-1-a
            for b in range(1,ny-1):
                j=b if s&2 else ny-1-b; h=B[i,j]+L[i,j]; best=0.; bi=bj=0; bd=1.
                for u in (-1,0,1):
                    for v in (-1,0,1):
                        if u==0 and v==0: continue
                        d=Q*(1.41421356 if u and v else 1.); g=(h-B[i+u,j+v]-L[i+u,j+v])/d
                        if g>best: best=g; bi=u; bj=v; bd=d
                if best>mb[i,j] and L[i,j]<.03:
                    q=.16*(best-mb[i,j])*bd; B[i,j]-=q; L[i+bi,j+bj]+=swell*q; mv[i,j]+=q; mv[i+bi,j+bj]+=q; mx=max(mx,q)
    return mx
@nb.njit(fastmath=True,cache=True)
def slide(B,L,mu,mv,it,Q):
    """Loose soil flows straight down the steepest slope where that is over the angle of repose, whatever the direction on the grid."""
    nx,ny=B.shape; h=np.empty((nx,ny)); fx=np.zeros((nx,ny)); fy=np.zeros((nx,ny)); mx=0.
    for k in range(it):
        for i in range(nx):
            for j in range(ny): h[i,j]=B[i,j]+L[i,j]
        for i in range(1,nx-2):
            for j in range(1,ny-2):
                g=(h[i,j]-h[i+1,j])/Q; t=(h[i,j+1]-h[i,j-1]+h[i+1,j+1]-h[i+1,j-1])/(4*Q); G=np.sqrt(g*g+t*t); m=.5*(mu[i,j]+mu[i+1,j]); f=0.
                if G>m: f=.21*Q*g*(G-m)/G*1.; a=L[i,j] if f>0 else L[i+1,j]; f=min(max(f,-.24*a),.24*a)
                fx[i,j]=f
                g=(h[i,j]-h[i,j+1])/Q; t=(h[i+1,j]-h[i-1,j]+h[i+1,j+1]-h[i-1,j+1])/(4*Q); G=np.sqrt(g*g+t*t); m=.5*(mu[i,j]+mu[i,j+1]); f=0.
                if G>m: f=.21*Q*g*(G-m)/G*1.; a=L[i,j] if f>0 else L[i,j+1]; f=min(max(f,-.24*a),.24*a)
                fy[i,j]=f
        for i in range(1,nx-1):
            for j in range(1,ny-1):
                L[i,j]+=fx[i-1,j]-fx[i,j]+fy[i,j-1]-fy[i,j]; q=.5*(abs(fx[i-1,j])+abs(fx[i,j])+abs(fy[i,j-1])+abs(fy[i,j])); mv[i,j]+=q; mx=max(mx,q)
    return mx
    return mx
class Ground:
    def __init__(s,n,rng):
        s.n=n; s.X,s.Y,s.B=h0(n); s.B=s.B.astype(float); s.H0=s.B.copy(); s.L=np.zeros_like(s.B); s.x0,s.y0=REG[n][:2]; s.fresh=np.zeros_like(s.B)
        f=lambda a:(lambda z:z/z.std())(gaussian_filter(rng.standard_normal(s.B.shape),a)); s.mu=.74+.05*f(9)+.04*f(3); s.mb=1.75+.25*f(5)+.2*f(1.5); s.k=0
    @property
    def H(s): return s.B+s.L
    def at(s,A,x,y): return map_coordinates(A,[(np.atleast_1d(x)-s.x0)/Q-.5,(np.atleast_1d(y)-s.y0)/Q-.5],order=1,mode='nearest')
    def settle(s,it=45):
        mv=np.zeros_like(s.B); m=slide(s.B,s.L,s.mu,mv,it,Q)
        if s.n=='pit': relax(s.B,s.L,s.mu,s.mb,mv,5,s.k,Q,SWELL)
        s.k+=1; s.fresh=np.maximum(s.fresh*np.exp(-1/(FPS*4.5)),np.clip(mv/.02,0,1)); return m,mv
    def pour(s,x,y,vol,sx,sy,rng):
        w=np.exp(-.5*(((s.X-x)/sx)**2+((s.Y-y)/sy)**2)); w*=(w>.03)*(.4+1.2*rng.random(w.shape)); w*=vol/(w.sum()*Q*Q); s.L+=w; s.fresh=np.maximum(s.fresh,np.clip(w/.004,0,1))
class Scoop:
    """One pass of the bucket: the lip runs from far to near along a ray from the machine and must stay above the design level."""
    W=1.36
    def __init__(s,g,o,ang,far,length,floor): s.g=g; s.o=np.array(o); s.u=np.array([np.cos(ang),np.sin(ang)]); s.ang=ang; s.far=far; s.len=length; s.al=(g.X-o[0])*s.u[0]+(g.Y-o[1])*s.u[1]; la=-(g.X-o[0])*s.u[1]+(g.Y-o[1])*s.u[0]; s.m=(np.abs(la)<s.W/2)&(s.al<=far)&(s.al>far-length); s.floor=floor; s.aim()
    def lip(s,al,d):
        v=np.clip((s.far-al)/s.len,0,1); env=np.clip(v/.22,0,1)**.7*np.clip((1-v)/.30,0,1)**.8; c=s.o+np.multiply.outer(al,s.u); h=s.prof(al); return np.maximum(h-d*env,s.g.at(s.floor,c[...,0],c[...,1])+0*al)
    def aim(s):
        g=s.g; t=np.linspace(s.far-s.len,s.far,40); H=g.H; hh=np.mean([g.at(H,s.o[0]+t*s.u[0]-k*s.u[1],s.o[1]+t*s.u[1]+k*s.u[0]) for k in (-.4,0,.4)],0); hh=gaussian_filter(hh,2.5); s.prof=lambda a:np.interp(a,t,hh)
        al=s.al[s.m]; hb,l=g.B[s.m],g.L[s.m]
        def vol(d): z=s.lip(al,d); cut=np.clip(hb+l-z,0,None); lo=np.minimum(cut,l); return ((cut-lo)*SWELL+lo).sum()*Q*Q
        a,b=0.,1.1
        if vol(b)>CAP:
            for _ in range(16): m=(a+b)/2; a,b=(m,b) if vol(m)<CAP else (a,m)
        s.d=b; s.v=vol(b)
    def cut(s,p0,p1):
        """Move the lip from fraction p0 to p1 of the pass; returns the loosened volume that entered the bucket."""
        a1,a0=s.far-s.len*p0,s.far-s.len*p1; m=s.m&(s.al<=a1+1e-9)&(s.al>a0) if p1<1 else s.m&(s.al<=a1+1e-9); g=s.g
        if not m.any(): return 0.
        c=np.clip(g.B[m]+g.L[m]-s.lip(s.al[m],s.d),0,None); lo=np.minimum(c,g.L[m]); g.L[m]-=lo; g.B[m]-=c-lo; g.fresh[m]=np.where(c>.01,1.,g.fresh[m]); return float((lo+(c-lo)*SWELL).sum()*Q*Q)
class Clods:
    """Lumps that fall, roll down the slope and stay where they stop."""
    def __init__(s,rng): s.p=np.zeros((0,3)); s.v=np.zeros((0,3)); s.r=np.zeros(0); s.st=np.zeros(0,int); s.hr=np.zeros(0); s.rng=rng; s.c=np.zeros(0)
    def emit(s,n,at,spread,vel,keep=.10,small=.012,big=.05):
        q=s.rng; s.p=np.r_[s.p,np.array(at)+q.normal(0,1,(n,3))*spread]; s.v=np.r_[s.v,np.array(vel)+q.normal(0,.35,(n,3))]; k=q.random(n)<keep; s.r=np.r_[s.r,np.where(k,small*2+q.gamma(1.6,big/2,n),small+q.random(n)*small)]; s.st=np.r_[s.st,np.zeros(n,int)]; s.hr=np.r_[s.hr,np.where(k,0,-1)]; s.c=np.r_[s.c,.75+.5*q.random(n)]
    def step(s,g,dt=1/FPS):
        if not len(s.p): return
        H=g.H; hx,hy=np.gradient(gaussian_filter(H,1.),Q); air=s.st==0; s.v[air,2]-=9.8*dt; roll=s.st==1
        gx,gy=g.at(hx,s.p[:,0],s.p[:,1]),g.at(hy,s.p[:,0],s.p[:,1]); s.v[roll,0]-=9.8*gx[roll]*dt*.75; s.v[roll,1]-=9.8*gy[roll]*dt*.75
        sp=np.hypot(s.v[:,0],s.v[:,1]); fr=np.clip(1-(4.3*dt)/np.maximum(sp,1e-6),0,1); s.v[roll,:2]*=fr[roll,None]; s.p[air]+=s.v[air]*dt; s.p[roll,:2]+=s.v[roll,:2]*dt; h=g.at(H,s.p[:,0],s.p[:,1])
        land=air&(s.p[:,2]<=h); dead=land&(s.hr<0); s.st[land]=1; s.v[land,:2]=s.v[land,:2]*.4-1.1*np.c_[gx,gy][land]+s.rng.normal(0,.35,(land.sum(),2)); s.v[land,2]=0
        g_=s.st>=1; s.p[g_,2]=h[g_]+s.r[g_]*.45; stop=(s.st==1)&(sp<.12)&(np.hypot(gx,gy)<.62)&~land; s.st[stop]=2; s.hr[stop]=h[stop]
        rest=s.st==2; ch=h-s.hr; wake=rest&(ch<-.06); s.st[wake]=1; bury=rest&(ch>.05+s.r); x0,y0,x1,y1=REG[g.n]; out=(s.p[:,0]<x0+.2)|(s.p[:,0]>x1-.2)|(s.p[:,1]<y0+.2)|(s.p[:,1]>y1-.2)
        k=~(dead|bury|out); s.p,s.v,s.r,s.st,s.hr,s.c=s.p[k],s.v[k],s.r[k],s.st[k],s.hr[k],s.c[k]
    def eat(s,m): k=~m; s.p,s.v,s.r,s.st,s.hr,s.c=s.p[k],s.v[k],s.r[k],s.st[k],s.hr[k],s.c[k]
LIP=np.array([-1.158,-.624])
def pin(r,z,th): c,q=np.cos(th),np.sin(th); return r-(c*LIP[0]-q*LIP[1]),z-(q*LIP[0]+c*LIP[1])  # where the bucket pin is when the lip is at (r,z)
R=np.radians
class Digger:
    """Keys for the pose (time, heading, reach, height, curl, soil) laid down as the work is planned."""
    def __init__(s,o,yaw): s.o=np.array(o,float); s.z=gz(*o); s.yaw=yaw; s.K=[]
    def key(s,t,ang,r,z,th,soil): s.K.append((t,ang,r,z-s.z,th,soil))
    def lip(s,t,ang,r,z,th,soil): a,b=pin(r,z,th); s.key(t,ang,a,b,th,soil)
YE,YT=7.0,-.2; XE0=-12.4; B2=(16.4,-3.0); FT=(9.6,-8.2); RIDGE=((17.4,-10.9),(18.6,-10.5))
PITY=(YE-2.6,YE+3.0); DEPTH=2.3
def floor_of(g,xe):
    ax=np.clip((xe-3.9-g.X),0,None); lim=np.minimum(DEPTH,ax*1.5); lim=np.where((g.Y>PITY[0])&(g.Y<PITY[1]),lim,0.); return g.H0-lim
def best(g,o,angs,fars,lens,floor,pref):
    c=[]
    for a in angs:
        for f in fars:
            for l in lens: s=Scoop(g,o,a,f,l,floor); c.append((min(s.v/CAP,1.)*3+pref(s),s))
    return max(c,key=lambda q:q[0])[1]
def run():
    rng=np.random.default_rng(31); G={n:Ground(n,rng) for n in REG}; C={n:Clods(rng) for n in REG}; gi=0; xe=XE0; os.makedirs('work',exist_ok=True); delta=[{n:np.zeros_like(G[n].B) for n in REG}]; log=[]; meta=[]; e2=Digger(B2,0.); clodf=[]; H_={n:[] for n in REG}; F_={n:[] for n in REG}
    for k in range(3):
        n=LOADS[k]; tl=[]; t=LEAD
        for c in CYC[k]: tl.append(t); t+=NB*c+GAP
        el=[a+NB*c for a,c in zip(tl,CYC[k])]; dump=[e+TRAV+REV for e in el]; c2=.66; t2=[]; free=0.
        for i,d in enumerate(dump): a=max(d+DUMP*.95,free); t2.append(a); free=a+NB*(c2 if (k,i)!=(0,0) else .95)+.1
        end=free+.55; Nf=int(round(end*FPS)); e1=Digger((xe,YE),np.pi); xes=[]; plan=None; plan2=None; bed={}; vol1=vol2=0.; tip={}; st1=st2=-1; TR=[]
        rest1=(R(168),6.4,e1.z+3.0,R(5),0.); e1.key(-1.,*rest1); e1.key(0.,*rest1); e2.K=[]; r2=(R(-70),6.3,e2.z+3.6,R(5),0.); e2.key(-1.,*r2); e2.key(0.,*r2); state={'xe':[(0.,xe)]}; V1=V2=0.
        for f in range(Nf):
            t=f/FPS; g=G['pit']; m=G['mound']
            # ---- the pit
            for i in range(n):
                cy=CYC[k][i]; w=(t-tl[i])/cy
                if -.22<=w<NB:
                    j=int(np.floor(w+.22)); a=w-j; a=a if j<NB else None
                    if a is None: continue
                    if (i,j)!=st1:
                        if vol1>0: q_=i if j else i-1; bed[q_]=bed.get(q_,0.)+vol1; V1+=vol1; vol1=0.
                        st1=(i,j); fl=floor_of(g,xe)
                        if j==0:  # back off when little is left within reach
                            while ((g.H-fl).clip(0)*(np.hypot(g.X-xe,g.Y-YE)<8.7)*(np.abs(np.arctan2(g.Y-YE,xe-g.X))<R(30))).sum()*Q*Q*SWELL<13: xe-=-.35; fl=floor_of(g,xe)
                            if xe!=state['xe'][-1][1]: state['xe']+=[(t-.45,state['xe'][-1][1]),(t+.15,xe)]
                        o=(xe,YE); last=getattr(plan,'ang',np.pi); plan=best(g,o,np.pi+R(np.linspace(-27,27,13)),(8.7,8.2,7.7,7.2,6.7),(2.3,2.8,3.2),fl,lambda s:.10*(s.far-6.7)-.25*abs(s.ang-last)); p=plan; t0=tl[i]+j*cy; q=e1; z=lambda pr:float(p.lip(np.array([p.far-p.len*pr]),p.d)[0]); al=lambda pr:p.far-p.len*pr
                        q.lip(t0-.10*cy,p.ang,p.far+.15,z(0)+1.0,R(98),0.); q.lip(t0+.04*cy,p.ang,al(0),z(0)+.05,R(86),0.)
                        for pr,th,so in ((.25,72,.15),(.5,56,.5),(.75,38,.85),(1.,16,1.)): q.lip(t0+(.04+.32*pr)*cy,p.ang,al(pr),z(pr)-(0 if pr<1 else -.05),R(th),so)
                        s_=1. if p.ang<=np.pi+9 else 1.; mid=p.ang+(1.5*np.pi-p.ang)*.30; bx=((j%3)-1)*.55; aa=1.5*np.pi+bx/7.2; tz=gz(xe+1.,YT)
                        q.key(t0+.46*cy,mid,6.3,max(z(1)+2.0,tz+3.2),R(-3),1.); q.key(t0+.58*cy,aa,7.2,tz+3.75,R(-2),1.); q.key(t0+.63*cy,aa,7.2,tz+3.8,R(25),1.); q.key(t0+.73*cy,aa,7.25,tz+3.95,R(118),0.); q.key(t0+.77*cy,aa,7.2,tz+3.95,R(116),0.); plan.t0=t0; plan.cy=cy; plan.done=0.; vol1=0.; plan.sp=0
                    p=plan; b=np.clip(((t-p.t0)/cy-.04)/.32,0,1)
                    if b>p.done:
                        v=p.cut(p.done,b); vol1+=v; p.done=b; lp=p.o+p.u*(p.far-p.len*b)
                        cd=C['pit']; cd.eat((np.abs(-(cd.p[:,0]-lp[0])*p.u[1]+(cd.p[:,1]-lp[1])*p.u[0])<.7)&(np.abs((cd.p[:,0]-lp[0])*p.u[0]+(cd.p[:,1]-lp[1])*p.u[1])<.45)&(cd.st>0))
                        if v>.01: C['pit'].emit(26,[*(lp-p.u*.25),float(g.at(g.H,*(lp-p.u*.25))[0])+.15],[.35,.35,.05],[*(-p.u*1.),.9],keep=.35)
                    if .36<a<.56 and vol1>0:  # a little is lost on the way up
                        s=(a-.36)/.20; v=.004*CAP; vol1-=v; pp=p.o+p.u*(p.far-p.len)*1.0; ang=p.ang+(1.5*np.pi-p.ang)*.30*s; q=p.o+np.array([np.cos(ang),np.sin(ang)])*5.4; g.pour(*q,v,.3,.3,rng); C['pit'].emit(16,[*q,float(g.at(g.H,*q)[0])+.6+1.9*s],[.35,.35,.12],[0,0,-.3],keep=.4)
                    if a>=.64 and vol1>0:
                        gone=1.05*np.clip((a-.64)/.10,0,1); v=vol1*min(1,gone) if gone>=1 else 0.
                        if gone>=1: bed[i]=bed.get(i,0.)+vol1; V1+=vol1; vol1=0.
            # ---- the trucks empty at the foot of the heap
            for i in range(n):
                a=(t-dump[i])/DUMP
                if 0<=a and bed.get(i,0)>0:
                    tot=tip.setdefault(i,bed[i]); u=lambda a:ease(np.clip((a-.12)/.80,0,1)); v=tot*(u(a+1/FPS/DUMP)-u(a)); v=min(v,bed[i]) if a<.93 else bed[i]; bed[i]-=v; x=FT[0]-1.5*ease((a-.40)/.60); hh=float(m.at(m.H,x+.3,FT[1])[0])
                    if v>0: m.pour(x+.15,FT[1],v,.34,.78,rng); V2+=v; C['mound'].emit(int(1100*v),[x-.15,FT[1],max(gz(*FT)+1.05,hh+.25)],[.12,.72,.14],[.9,0,-1.2],keep=.09)
            # ---- the second excavator stacks it
            for i in range(n):
                cy=.95 if (k,i)==(0,0) else c2; w=(t-t2[i])/cy
                if -.22<=w<NB:
                    j=int(np.floor(w+.22))
                    if j>=NB: continue
                    if (i,j)!=st2:
                        if vol2>0: m.pour(plan2.c[0],plan2.c[1],vol2,.36,.42,rng); vol2=0.
                        st2=(i,j); o=B2; a0=np.arctan2(FT[1]-B2[1],FT[0]-.5-B2[0]); p=best(m,o,a0+R(np.linspace(-14,14,9)),(9.2,8.8,8.4,8.0,7.6),(2.3,2.8,3.2),m.H0+.03,lambda s:0.); plan2=p; t0=t2[i]+j*cy; q=e2; z=lambda pr:float(p.lip(np.array([p.far-p.len*pr]),p.d)[0]); al=lambda pr:p.far-p.len*pr; H=gaussian_filter(m.H,3)
                        rr=[np.array(RIDGE[0])+(np.array(RIDGE[1])-RIDGE[0])*s+[0,y_] for s in np.linspace(0,1,9) for y_ in (-.35,.45)]; hh=[float(m.at(H,*c)[0])+.30*rng.random() for c in rr]; c=rr[int(np.argmin(hh))]+rng.normal(0,.18,2); p.c=c; hd=max(hh); ad=np.arctan2(c[1]-B2[1],c[0]-B2[0]); rd=np.hypot(*(c-B2))
                        q.lip(t0-.10*cy,p.ang,p.far+.1,z(0)+1.0,R(98),0.); q.lip(t0+.04*cy,p.ang,al(0),z(0)+.05,R(86),0.)
                        for pr,th,so in ((.25,72,.15),(.5,56,.5),(.75,38,.85),(1.,16,1.)): q.lip(t0+(.04+.32*pr)*cy,p.ang,al(pr),z(pr)+(.05 if pr==1 else 0),R(th),so)
                        Zc=max(hd+1.55,e2.z+2.4); q.key(t0+.46*cy,p.ang+(ad-p.ang)*.25,6.3,Zc,R(-3),1.); q.key(t0+.60*cy,ad,rd+.1,Zc,R(-2),1.); q.key(t0+.64*cy,ad,rd+.1,Zc,R(25),1.); q.key(t0+.74*cy,ad,rd-.2,Zc+.1,R(118),0.); q.key(t0+.78*cy,ad,rd-.2,Zc+.1,R(116),0.); p.t0=t0; p.done=0.; vol2=0.; p.zc=Zc
                    p=plan2; a=(t-p.t0)/cy; b=np.clip((a-.04)/.32,0,1)
                    if b>p.done:
                        v=p.cut(p.done,b); vol2+=v; p.done=b; p.got=vol2; lp=p.o+p.u*(p.far-p.len*b); cd=C['mound']; cd.eat((np.abs(-(cd.p[:,0]-lp[0])*p.u[1]+(cd.p[:,1]-lp[1])*p.u[0])<.7)&(np.abs((cd.p[:,0]-lp[0])*p.u[0]+(cd.p[:,1]-lp[1])*p.u[1])<.45)&(cd.st>0))
                    if a>=.65 and vol2>0:
                        v=min(vol2,p.got/max(.13*cy*FPS,1)); vol2-=v
                        if vol2<.02 or a>.80: v+=vol2; vol2=0.
                        m.pour(p.c[0],p.c[1],v,.36,.42,rng); C['mound'].emit(int(700*v),[p.c[0],p.c[1],p.zc-.75],[.30,.40,.18],[0,0,-1.4],keep=.12)
            for q in REG: G[q].settle(); C[q].step(G[q]); H_[q].append((G[q].H-G[q].H0).astype(np.float16)); F_[q].append((G[q].fresh*255).astype(np.uint8))
            clodf.append(np.concatenate([np.c_[C[q].p,C[q].r,C[q].c] for q in REG]).astype(np.float32)); TR.append([bed.get(i,0.) for i in range(4)])
        for q in REG:
            for _ in range(60): G[q].settle(20)
            H_[q][-1]=(G[q].H-G[q].H0).astype(np.float16)
        e1.key(tl[-1]+NB*CYC[k][-1]+.5,*rest1); e1.key(99.,*rest1); e2.key(end-.05,*r2); e2.key(99.,*r2); D={q:G[q].H-G[q].H0 for q in REG}; delta.append({q:D[q].copy() for q in REG})
        meta.append(dict(tl=tl,el=el,dump=dump,t2=t2,end=end,Nf=Nf,xe=state['xe'],e1=[list(map(float,q)) for q in e1.K],e2=[list(map(float,q)) for q in e2.K],bed=TR,z1=e1.z,z2=e2.z))
        pv=D['pit'].sum()*Q*Q; mv=D['mound'].sum()*Q*Q; print(f'stage {k}: {end:.1f}s pit {pv:.1f} heap {mv:.1f}, bank cut {(G["pit"].H0-G["pit"].B).sum()*Q*Q:.1f}, loaded {V1:.1f}, tipped {V2:.1f}, deepest {D["pit"].min():.2f}, highest {D["mound"].max():.2f}, xe {xe:.2f}, clods {len(clodf[-1])}',flush=True)
    for q in REG: np.save(f'work/h_{q}.npy',np.array(H_[q])); np.save(f'work/f_{q}.npy',np.array(F_[q]))
    off=np.r_[0,np.cumsum([len(c) for c in clodf])]; np.savez('work/clods.npz',p=np.concatenate(clodf),off=off); json.dump(meta,open('work/meta.json','w')); np.savez('delta.npz',**{f'{q}{k}':delta[k][q] for k in range(4) for q in REG})
def ease(x): x=float(np.clip(x,0,1)); return x*x*(3-2*x)
if __name__=='__main__': run()
