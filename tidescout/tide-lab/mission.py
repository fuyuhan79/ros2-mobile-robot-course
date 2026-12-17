"""Gate departure on a fresh, repeated colour observation after Nav2 stops."""
import json, sys, subprocess, time, tempfile, shutil
from pathlib import Path
import numpy as np
import os
from vision import Confidence,aim

MODES={
    'base':(), 'speed':('speed',), 'order':('order',),
    'first':('speed','order'), 'vision':('vision',),
    'follow':('follow',), 'plain':('plain',), 'astar':('astar',),
    'all':('speed','order','astar','vision')
}

def decode(msg):
    if msg.encoding not in ('rgb8','bgr8') or msg.step<3*msg.width or min(msg.height,msg.width)<8:
        raise ValueError('Invalid image or encoding')
    rows=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
    rgb=rows[:,:3*msg.width].reshape(msg.height,msg.width,3)
    return rgb if msg.encoding=='rgb8' else rgb[:,:,::-1]

class Gate:
    def __init__(self,expected):
        self.expected=expected
        self.last=self.count=0
    def observe(self,rgb,stamp,now):
        fresh=self.last<stamp and -.15e9<=now-stamp<=.5e9
        h,w=rgb.shape[:2]
        roi=rgb[h//3:2*h//3,w//3:2*w//3].astype(np.int16)
        scores=[float(((roi[:,:,k]>105)&(roi[:,:,k]-np.max(roi[:,:,[j for j in range(3) if j!=k]],axis=2)>55)).mean()) for k in range(3)]
        if not fresh or scores[self.expected]<.4:
            self.count=0
        else:
            self.count=self.count+1 if stamp-self.last<=.35e9 else 1
        if fresh: self.last=stamp
        return dict(stamp_ns=stamp,now_ns=now,fresh=fresh,rgb_fraction=scores,streak=self.count)

def inspect(goal,out,gray,retry=False):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node=rclpy.create_node('station_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    advanced=os.getenv('TIDE_VISION')=='1'
    gate=(Confidence if advanced else Gate)(goal['channel'])
    log=[]
    def frame(msg):
        try:
            rgb=decode(msg)
        except ValueError as err:
            if advanced: gate.reset()
            else: gate.count=0
            log.append(dict(error=str(err)))
            return
        if gray or (os.getenv('TIDE_FAULT')=='burst' and goal['region']=='A' and len(log)<10):
            rgb=np.full_like(rgb,128)
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        log.append(gate.observe(rgb,stamp,node.get_clock().now().nanoseconds))
        if len(log)==1 or gate.count==5 or len(log)%10==0:
            (out/('retry.ppm' if retry else 'observed.ppm')).write_bytes(f'P6\n{msg.width} {msg.height}\n255\n'.encode()+rgb.tobytes())
    node.create_subscription(Image,'/camera',frame,qos_profile_sensor_data)
    try:
        end=time.monotonic()+18
        while time.monotonic()<end and gate.count<5 and not getattr(gate,'correction',0):
            rclpy.spin_once(node,timeout_sec=.12)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    ok=gate.count>=5
    data=dict(expected=goal['region'],gray=gray,passed=ok,frames=log)
    if advanced and gate.correction and not retry:
        data['delta_rad']=gate.correction
        data['spin_ok']=aim(gate.correction,goal)
        if data['spin_ok']:
            ok=inspect(goal,out,gray,True)
            data['passed']=ok
    (out/('retry.json' if retry else 'vision.json')).write_text(json.dumps(data,indent=2))
    return ok

def main(mode):
    d=Path(__file__).resolve().parent
    batch=Path(tempfile.mkdtemp(prefix=mode+'-',dir=d))
    print('RESULTS',batch,flush=True)
    shutil.copy(d/'goals.json',batch)
    (batch/'experiment.json').write_text(json.dumps(dict(mode=os.getenv('TIDE_MODE','base'),
        fault=mode,planner=os.getenv('TIDE_PLANNER','nav2'),started=time.time()),indent=2))
    start=time.monotonic()
    def finish(reason):
        (batch/'summary.json').write_text(json.dumps(dict(success=reason==0,
            wall_s=time.monotonic()-start,reason=reason),indent=2))
        return reason
    def nav(i):
        return subprocess.run([sys.executable,str(d/'run_goal.py'),str(batch),str(i),'--attempt','port']).returncode==0
    if not nav(0): return finish('PRECHECK FAILED')
    for goal in json.loads((batch/'goals.json').read_text()):
        i=goal['number']
        print('NAV',goal['region'],flush=True)
        if not nav(i): return finish('NAV FAILED, sequence aborted')
        if not inspect(goal,batch/f'port_goal{i}',mode=='gray' and goal['region']=='A'):
            return finish('HOLD: visual confirmation missing, no next goal')
        print('CHECKED',goal['region'],flush=True)
    print('MISSION PASS')
    return finish(0)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('fault',choices=('mission','gray','burst'))
    parser.add_argument('mode',choices=MODES,nargs='?',default='base')
    args=parser.parse_args()
    flags=MODES[args.mode]
    os.environ.update(TIDE_MODE=args.mode,TIDE_FAULT=args.fault,
        TIDE_SPEED=str(int('speed' in flags)),TIDE_ORDER=str(int('order' in flags)),
        TIDE_VISION=str(int('vision' in flags)),
        TIDE_PLANNER=next((k for k in flags if k in ('plain','astar','follow')),'nav2'))
    raise SystemExit(main(args.fault))
