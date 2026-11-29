#!/usr/bin/env python3
"""Locate odometry slips and test whether they fall in the axial blind zone.

Usage: diagnose_axial_blind_zone.py 'RUN_GLOB' [RANGE_M=70] [FEATURE_DIST_M=0]

A slip is a jump of more than 0.3 m in the raw odometry's position error within one second
(slam/odometry_tum.txt against frames.csv truth). A point is in the blind zone when, along the
corridor axis (the longer of the x and y free extents), no surface wider than 1 m lies within
RANGE_M in either direction, and no box corner lies within FEATURE_DIST_M. Long side walls and
pilasters do not count. Prints blind-zone time, slips in and outside it, and per-run counts.
See docs/roadmap/active-slam-2026-11.md, "Where the bad maps break".
"""
import csv,math,json,glob,bisect,collections,sys
t0=1.7e9; R=float(sys.argv[2]) if len(sys.argv)>2 else 70; FD=float(sys.argv[3]) if len(sys.argv)>3 else 0
def ray(boxes,x,y,dx,dy,maxd=300):
    best=maxd
    for (x0,y0),(x1,y1) in boxes:
        # slab intersection 2D
        tmin,tmax=0,maxd
        for o,d,lo,hi in ((x,dx,x0,x1),(y,dy,y0,y1)):
            if abs(d)<1e-9:
                if not lo<=o<=hi: tmin=1e9;break
            else:
                a,b=(lo-o)/d,(hi-o)/d
                if a>b:a,b=b,a
                tmin=max(tmin,a);tmax=min(tmax,b)
        if tmin<=tmax and tmin>1e-6: best=min(best,tmin)
    return best
tot=collections.Counter();sl=collections.Counter();per=[]
for run in sorted(glob.glob(sys.argv[1])):
    w=json.load(open(run+'/world.json')); sx,sy,sth=w['start'];c,s=math.cos(sth),math.sin(sth)
    boxes=[(b['min'][:2],b['max'][:2]) for b in w['boxes'][1:]]
    big=[bx for bx in boxes if max(bx[1][0]-bx[0][0],bx[1][1]-bx[0][1])>1]
    pts=[]
    for (x0,y0),(x1,y1) in boxes:
        if (x1-x0)>100 and (y1-y0)<1: continue
        if (y1-y0)>100 and (x1-x0)<1: continue
        pts+=[(x0,y0),(x0,y1),(x1,y0),(x1,y1)]
    rows=list(csv.DictReader(open(run+'/frames.csv')));ft=[float(r['t']) for r in rows]
    cache={}
    def blind(tx,ty):
        wx,wy=sx+c*tx-s*ty,sy+s*tx+c*ty; key=(round(wx),round(wy))
        if key not in cache:
            hx=[ray(big,wx,wy,1,0),ray(big,wx,wy,-1,0)];hy=[ray(big,wx,wy,0,1),ray(big,wx,wy,0,-1)]
            ax=hx if sum(hx)>sum(hy) else hy
            fd=min(math.hypot(wx-px,wy-py) for px,py in pts)
            cache[key]=(min(ax)>R and fd>FD)
        return cache[key]
    for r in rows[::5]: tot[blind(float(r['truth_x']),float(r['truth_y']))]+=0.5
    odo=[list(map(float,l.split())) for l in open(run+'/slam/odometry_tum.txt') if l[0]!='#'][::10]
    def E(o):
        r=rows[min(bisect.bisect_left(ft,o[0]-t0),len(rows)-1)];return o[1]-float(r['truth_x']),o[2]-float(r['truth_y']),r
    n=collections.Counter()
    for a,b in zip(odo,odo[1:]):
        ea,eb=E(a),E(b)
        if math.hypot(eb[0]-ea[0],eb[1]-ea[1])>0.3:
            k=blind(float(ea[2]['truth_x']),float(ea[2]['truth_y'])); sl[k]+=1; n[k]+=1
    per.append((run.split('/')[-1][:-14],n[True],n[False]))
print(f'R={R} FD={FD}: blind time {tot[True]:.0f}s slips {sl[True]} | elsewhere {tot[False]:.0f}s slips {sl[False]}')
print(f'  slip rate per 100s: blind {100*sl[True]/max(tot[True],1):.2f}  elsewhere {100*sl[False]/max(tot[False],1):.3f}')
for p in per: print('  ',p)
