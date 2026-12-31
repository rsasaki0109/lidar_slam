import sys; from regraph import *
day=sys.argv[1]
VA,EA,nA,P,GR,raw=load(day,f'c_{day}_A'); VB,EB,nB,*_=load(day,f'c_{day}_B')
assert np.allclose(EA[:-nA],EB[:-nB],atol=1e-3)
# frame: body(GT)->submap frame from short raw motions
RQ=R.from_quat(raw[:,4:8]); k=8; i=np.arange(len(raw)-k)
a=(RQ[i].inv()*RQ[i+k]).as_rotvec(); b=(GR[i].inv()*GR[i+k]).as_rotvec(); ok=np.linalg.norm(a-b,axis=1)<9
C=R.align_vectors(a,b)[0]; res=np.degrees(np.linalg.norm(a-C.apply(b),axis=1)); ok=res<np.percentile(res,80); C=R.align_vectors(a[ok],b[ok])[0]
S=GR*C.inv()     # submap-frame attitude by GT
# lever l in submap frame: Pgt_sub = P + S l
da=RQ[i].inv().apply(raw[i+k,1:4]-raw[i,1:4]); dg=S[i].inv().apply(P[i+k]-P[i]); M=(S[i].inv()*S[i+k]).as_matrix()-np.eye(3)
l=np.linalg.lstsq(M[ok].reshape(-1,3),(da-dg)[ok].ravel(),rcond=None)[0]; Ps=P+S.apply(l)
print('frame rot',C.as_euler('xyz',degrees=True).round(2),'lever',l.round(2),'median rot resid deg',np.median(res).round(3))
def gterr(E):
    i,j=E[:,0].astype(int),E[:,1].astype(int); r=S[i].inv()*S[j]; d=S[i].inv().apply(Ps[j]-Ps[i])
    return S[i].apply(E[:,2:5]-d), (S[i]*(R.from_quat(E[:,5:9])*r.inv())*S[i].inv()).as_rotvec(degrees=True)
LA={(int(e[0]),int(e[1])):e for e in EA[-nA:]}; LB={(int(e[0]),int(e[1])):e for e in EB[-nB:]}
print('A',nA,'B',nB,'common keys',len(set(LA)&set(LB)))
for nm,E,n,V in(('A',EA,nA,VA),('B',EB,nB,VB)):
    g=G(E,n);T,Q=g.solve(V[:,:3],R.from_quat(V[:,3:])); base=rms(ate(T,P)); et,er=gterr(E[-n:]); c=g.chi(T,Q)[-n:]
    print(nm,'ate %.3f'%base,'edge GT err: trans median %.2f p90 %.2f max %.2f | rot median %.2f p90 %.2f max %.2f'%(*np.percentile(np.linalg.norm(et,axis=1),[50,90,100]),*np.percentile(np.linalg.norm(er,axis=1),[50,90,100])))
    out=[]
    for q in range(n):
        m=np.ones(len(E),bool); m[len(E)-n+q]=False
        t,_=g.solve(T,Q,n=3,mask=m); out.append(rms(ate(t,P))-base)
    e=E[-n:]; o=np.argsort(out)
    print('  most harmful (removing changes ATE), then most useful; then highest chi')
    for q in list(o[:8])+[-1]+list(o[-5:])+[-1]+list(np.argsort(-c)[:7]):
        if q<0: print('   --'); continue
        key=(int(e[q,0]),int(e[q,1])); print('   %4d-%4d %s dATE %+.3f chi %6.1f terr %s rerr %s'%(*key,'both' if key in LA and key in LB else 'only',out[q],c[q],et[q].round(2),er[q].round(2)))
