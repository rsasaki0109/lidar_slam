import sys; from regraph import *
day=sys.argv[1]; out=[day]
def go(E,n,V,P,**k):
    d=k.get('delta',1.0); E=E.copy(); m=len(E)-n
    E[:m,9]*=k.get('at',1); E[:m,10]*=k.get('ar',1); E[m:,9]*=k.get('lt',1); E[m:,10]*=k.get('lr',1)
    g=G(E,n,d); T,Q=g.solve(V[:,:3],R.from_quat(V[:,3:]),n=25); return ate(T,P),g,T,Q
VS={'as is':{},'no kernel':dict(delta=1e9),'adj trans/10':dict(at=.1),'adj rot/10':dict(ar=.1),'adj both/10':dict(at=.1,ar=.1),'loop rot/10':dict(lr=.1),'loop rot/100':dict(lr=.01),'loop rot/100 no kernel':dict(lr=.01,delta=1e9),'loop trans x10':dict(lt=10)}
D={a:load(day,f'c_{day}_{a}') for a in 'AB'}
for nm,k in VS.items():
    s='%-24s'%nm
    for a in 'AB':
        V,E,n,P,GR,raw=D[a]; e,g,T,Q=go(E,n,V,P,**k); s+=' %s %.2f (xy %.2f z %.2f)'%(a,rms(e),rms(e[:,:2]),rms(e[:,2:]))
    out.append(s)
# where the adjacent cost sits
V,E,n,P,GR,raw=D['B']; e,g,T,Q=go(E,n,V,P); c=g.chi(T,Q); c[g.loop]=0; b=np.bincount(g.i//25,c); o=np.argsort(-b)[:5]
out.append('B adjacent cost, blocks of 25 submaps: '+', '.join('%d-%d %.1f'%(q*25,q*25+24,b[q]) for q in o)+' of %.1f'%c.sum())
# odometry against GT over 10 submaps
k=10; d=np.abs(np.linalg.norm(raw[k:,1:4]-raw[:-k,1:4],axis=1)-np.linalg.norm(P[k:]-P[:-k],axis=1)); RQ=R.from_quat(raw[:,4:8])
r=np.degrees(np.abs((RQ[:-k].inv()*RQ[k:]).magnitude()-(GR[:-k].inv()*GR[k:]).magnitude()))
out.append('odometry vs GT over 10 submaps: dist p50 %.3f p99 %.3f; worst '%tuple(np.percentile(d,[50,99]))+', '.join('%d:%.2fm'%(q,d[q]) for q in np.argsort(-d)[:6])+' | rot p50 %.2f p99 %.2f; worst '%tuple(np.percentile(r,[50,99]))+', '.join('%d:%.1f'%(q,r[q]) for q in np.argsort(-r)[:6]))
print('\n'.join(out))
