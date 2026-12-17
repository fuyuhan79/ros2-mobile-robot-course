"""Offline geometry and synthetic sensor regression. No Gazebo or Nav2 required."""
from pathlib import Path
import xml.etree.ElementTree as E
import json, math
from types import SimpleNamespace
import numpy as np
from scipy.ndimage import distance_transform_edt
from collections import deque
from mission import Gate,decode
D=Path(__file__).resolve().parent
def paths():
    data=(D/'harbor.pgm').read_bytes().split(b'\n',3)[-1]
    pixels=np.frombuffer(data,np.uint8).reshape(200,320)[::-1]
    dist=distance_transform_edt(pixels>0)*.05
    goals=json.loads((D/'goals.json').read_text())
    def cell(x,y): return (round((y+2)*20),round((x+2)*20))
    def walk(a,b):
        work=deque([a])
        prev={a:None}
        while work and b not in prev:
            i,j=work.popleft()
            for k in [(i+1,j),(i,j-1),(i-1,j),(i,j+1)]:
                if k not in prev and dist[k]>=.55:
                    prev[k]=(i,j)
                    work.append(k)
        route=[b]
        while route[-1]!=a: route.append(prev[route[-1]])
        route.reverse()
        keep=[a]
        while keep[-1]!=b:
            for idx in range(len(route)-1,0,-1):
                t=np.rint(np.linspace(keep[-1],route[idx],600)).astype(int)
                if np.min(dist[t[:,0],t[:,1]])>=.54:
                    keep.append(route[idx])
                    route=route[idx:]
                    break
            else: raise ValueError('Blocked')
        return [(round(.05*j-1.975,3),round(.05*i-1.975,3)) for i,j in keep]
    a=cell(0,0)
    for g in goals:
        b=cell(g['map_x_m'],g['map_y_m'])
        yield walk(a,b)
        a=b

def check():
    world=E.parse(D/'harbor.sdf')
    scout=E.parse(D/'scout.sdf')
    urdf=E.parse(D/'scout.urdf')
    for model in [world.find(".//model[@name='TideScout']"),scout.find('model')]:
        for sensor in model.findall('.//sensor'):
            j=urdf.find("./joint[@name='mount_"+sensor.get('name')+"']")
            assert sensor.findtext('pose').split()[:3]==j.find('origin').get('xyz').split()
        assert len(model.findall("joint[@type='ball']"))==2
    panels=[v for v in world.findall(".//model[@name='quay']/link/visual") if v.find('material/emissive') is not None]
    assert len(panels)==3
    for panel,g,path in zip(panels,json.loads((D/'goals.json').read_text()),paths(),strict=True):
        x,y=map(float,panel.findtext('pose').split()[:2])
        dx,dy=x-g['map_x_m'],y-g['map_y_m']
        assert abs(math.remainder(math.atan2(dy,dx)-g['yaw_rad'],2*math.pi))<.001
        assert math.hypot(dx,dy)>.9
        c=g['channel']
        assert np.argmax(list(map(float,panel.findtext('material/emissive').split()[:3])))==c
        rgb=np.zeros((12,12,3),np.uint8)
        rgb[:,:,c]=255
        msg=SimpleNamespace(width=12,height=12,step=38,encoding='bgr8',data=np.pad(rgb[:,:,::-1].reshape(12,36),((0,0),(0,2))).tobytes())
        assert np.array_equal(decode(msg),rgb)
        gate=Gate(c)
        for i in range(10,15): gate.observe(rgb,i*10**8,i*10**8)
        assert gate.count==5
        for frame,stamp in [(rgb,14),(rgb,8),(np.roll(rgb,1,axis=2),16),(rgb*0+128,17)]:
            gate.observe(frame,stamp*10**8,17*10**8)
            assert gate.count==0
        print(g['region'],'offline waypoint chain',path)
    from unittest.mock import patch
    import tempfile, mission, shutil
    for failure in ['gray','nav','none']:
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            shutil.copy(D/'goals.json',root)
            calls=[]
            def fake(cmd):
                calls.append(int(cmd[3]))
                return SimpleNamespace(returncode=int(failure=='nav' and calls[-1]==1))
            with patch.object(mission,'__file__',str(root/'mission.py')), patch.object(mission.subprocess,'run',fake), patch.object(mission,'inspect',lambda goal,out,gray: not gray):
                status=mission.main('gray' if failure=='gray' else 'mission')
                assert calls==([0,1,2,3] if failure=='none' else [0,1])
                assert (status==0)==(failure=='none')
    print('OFFLINE PASS')
if __name__=='__main__': check()
