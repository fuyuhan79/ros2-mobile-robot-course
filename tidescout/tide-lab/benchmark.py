"""Reproducible offline checks. No simulation or odometry inferred."""
from pathlib import Path
import json,math
from types import SimpleNamespace
import numpy as np
from scipy.ndimage import distance_transform_edt
from control import limit,clearance,uncertainty
from routing import score,rank
from search import search
from vision import Confidence
D=Path(__file__).resolve().parent

def control_test():
    scan=SimpleNamespace(ranges=[1.]*360,range_min=.12,range_max=10.,
                         angle_min=0.,angle_increment=math.pi/180)
    assert abs(clearance(scan)-.605)<1e-6
    scan.ranges=[math.nan]*360
    assert clearance(scan) is None
    c=[0.]*36
    c[0]=c[7]=.04
    assert uncertainty(c)==(.2,0.)
    c[1]=c[6]=.1
    assert uncertainty(c) is None
    cases={}
    for name,v,w,gap,xy in [('open',.26,0.,1.,.03),('near',.26,0.,.10,.03),
            ('curve',.26,.52,1.,.03),('uncertain',.26,0.,1.,.22),('stop',.26,0.,1.,.33),
            ('missing',.26,0.,None,.03),('rotation',0.,.4,.2,.04),('slow',.04,0.,.3,.04)]:
        a,b,why=limit(v,w,gap,(xy,.03))
        assert abs(a)<=abs(v) and abs(b)<=abs(w) and abs(a*w-b*v)<1e-8
        cases[name]=[a,b,why]
    assert [k[-1] for k in cases.values()]==['request','clearance','curvature','uncertainty','localization_stop','missing','rotate','request']
    return cases

def vision_test():
    for k in range(3):
        rgb=np.full((240,320,3),80,np.uint8)
        gate=Confidence(k)
        for i in range(1,11): gate.observe(rgb,i*10**8,i*10**8)
        assert gate.count==0
        rgb[20:165,60:260,k]=245
        for i in range(11,16): gate.observe(rgb,i*10**8,i*10**8)
        assert gate.count==5
        gate.observe(rgb,15*10**8,15*10**8)
        assert gate.count==0
        for i in range(16,22): gate.observe(np.roll(rgb,1,axis=2),i*10**8,i*10**8)
        assert gate.count==0
        rgb[:]=80
        rgb[20:165,190:310,k]=245
        for i in range(22,26): gate.observe(rgb,i*10**8,i*10**8)
        assert -.16<=gate.correction<0 and gate.count==0

def routes():
    grid=np.frombuffer((D/'harbor.pgm').read_bytes().split(b'\n',3)[3],np.uint8).reshape(200,320)[::-1]
    dist=distance_transform_edt(grid>0)*.05
    cost=np.where(dist<=.34,254,np.where(dist<=.62,252*np.exp(-4*(dist-.34)),0)).astype(int).flatten().tolist()
    pts={'S':[0,0,0]}
    for g in json.loads((D/'goals.json').read_text()):
        pts[g['region']]=[g['map_x_m'],g['map_y_m'],g['yaw_rad']]
    output={}
    for mode in ['plain','astar']:
        edges={}
        for u,a in pts.items():
            for v,b in pts.items():
                if u==v or v=='S': continue
                path=search(cost,320,200,.05,(-2,-2),a,b,mode=='astar')
                cells=[(math.floor((y+2)/.05),math.floor((x+2)/.05)) for x,y in path]
                e=score(path,[cost[i*320+j] for i,j in cells],a[2],b[2])
                e['min_gap_m']=float(min(dist[i,j] for i,j in cells)-.34)
                edges[u+v]=e
        rows=rank(edges)
        assert len(rows)==6
        assert not rank({k:v for k,v in edges.items() if not k.startswith('S')})
        output[mode]=dict(edges=edges,ranking=rows)
        print(mode,rows[0],flush=True)
    return output

if __name__=='__main__':
    for enhanced in (True,False):
        try: search([0,254,254,0],2,2,1,(0,0),(.5,.5,0),(1.5,1.5,0),enhanced)
        except ValueError: pass
        else: raise AssertionError('diagonal corner cut')
    data={'offline_only':True,'commands':control_test()}
    vision_test()
    data.update(routes())
    (D/'offline.json').write_text(json.dumps(data,indent=2))
    print('OFFLINE TESTS PASS')
