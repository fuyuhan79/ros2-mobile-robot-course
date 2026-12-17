"""Stationary evidence, robust colour support and one bounded re-aim."""
import numpy as np
import math


def largest_component(mask):
    """Label connected horizontal runs with 8-neighbour connectivity."""
    parent = []
    spans = []
    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    previous = []
    edges = np.diff(np.pad(mask.astype(np.int8), ((0,0),(1,1))), axis=1)
    for y, row in enumerate(edges):
        current = []
        j = 0
        for left, right in np.flatnonzero(row).reshape(-1, 2):
            idx = len(parent)
            parent.append(idx)
            spans.append((y, left, right))
            current.append((left, right, idx))
            while j < len(previous) and previous[j][1] < left:
                j += 1
            for k in range(j, len(previous)):
                a, b, old = previous[k]
                if a > right:
                    break
                parent[root(old)] = root(idx)
        previous = current
    if not spans:
        return mask
    areas = {}
    for i, (_, left, right) in enumerate(spans):
        r = root(i)
        areas[r] = areas.get(r, 0) + right - left
    best = max(areas, key=areas.get)
    out = np.zeros_like(mask)
    for i, (y, left, right) in enumerate(spans):
        if root(i) == best:
            out[y, left:right] = True
    return out

class Confidence:
    def __init__(self,expected):
        self.expected=expected
        self.last=self.count=self.offset_count=0
        self.center=None
        self.correction=0.

    def reset(self):
        self.count=self.offset_count=0
        self.center=None
        self.correction=0.

    def observe(self,rgb,stamp,now):
        if stamp<=self.last or not -.15e9<=now-stamp<=.50e9:
            self.reset()
            return dict(state='stale',streak=0,stamp_ns=stamp)
        if stamp-self.last>.35e9: self.reset()
        self.last=stamp
        h,w=rgb.shape[:2]
        a=rgb.astype(np.int16)
        c=a[:,:,self.expected]
        delta=c-a[:,:,[i for i in range(3) if i!=self.expected]].max(axis=2)
        mask=(c>105)&(delta>55)
        mask=largest_component(mask)
        central=mask[h//3:2*h//3,w//3:2*w//3].mean()
        area=mask.mean()
        if area<.055 or area>.93:
            self.reset()
            return dict(state='no_panel',area=float(area),streak=0,stamp_ns=stamp)
        y,x=np.nonzero(mask)
        # Half-width units. Right in the camera is negative yaw in the robot.
        u=float(2*x.mean()/w-1)
        compact=float(len(x)/((np.ptp(x)+1)*(np.ptp(y)+1)))
        sharp=min(1.,float(np.percentile(np.max(np.abs(np.diff(delta,axis=1)),axis=1),85))/75)
        stable=1. if self.center is None else max(0.,1-abs(u-self.center)/.16)
        self.center=u
        confidence=.40*central+.25*compact+.20*sharp+.15*stable
        if compact<.55 or stable<.5 or sharp<.25:
            self.count=self.offset_count=0
            state='retry'
        elif abs(u)>.27:
            self.count=0
            self.offset_count+=1
            state='offset'
            if self.offset_count>=4:
                self.correction=max(-.16,min(.16,-math.atan(u*math.tan(.625))))
        elif central>=.4 and confidence>=.72:
            self.count+=1
            self.offset_count=0
            state='confirm'
        else:
            self.count=self.offset_count=0
            state='retry'
        return dict(state=state,stamp_ns=stamp,area=float(area),offset=u,
                    confidence=float(confidence),sharp=sharp,compact=compact,stable=stable,
                    central=float(central),streak=self.count)

def aim(delta,goal):
    import rclpy
    from nav2_msgs.action import Spin
    from rclpy.action import ActionClient
    from run_goal import Trial,goal_pose
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    rclpy.init()
    trial=Trial()
    handle=None
    done=None
    try:
        trial.prepare()
        action=ActionClient(trial,Spin,'/navigation/spin')
        if not action.wait_for_server(timeout_sec=4): return False
        target=goal_pose(goal)
        pose=trial.pose()
        if abs(math.remainder(pose[2]+delta-target[2],2*math.pi))>math.radians(14):
            return False
        trial.set_mode('nav')
        handle=trial.wait(action.send_goal_async(Spin.Goal(target_yaw=delta,
                            time_allowance=Duration(sec=8))),4)
        if not handle.accepted: return False
        done=handle.get_result_async()
        result=trial.wait(done,25)
        trial.set_mode('manual')
        if result.status!=GoalStatus.STATUS_SUCCEEDED or not trial.stopped(): return False
        pose=trial.pose()
        return (trial.healthy() and math.dist(pose[:2],target[:2])<=.20 and
                abs(math.remainder(pose[2]-target[2],2*math.pi))<=math.radians(15))
    finally:
        try:
            trial.set_mode('manual')
            if handle and handle.accepted and (not done or not done.done()):
                trial.wait(handle.cancel_goal_async(),3)
        finally:
            trial.destroy_node()
            rclpy.try_shutdown()

if __name__ == '__main__':
    # A-station preview only. No motion client is created.
    import time
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from mission import decode
    rclpy.init()
    node = rclpy.create_node('panel_preview', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    gate = Confidence(0)
    def on_frame(msg):
        stamp = msg.header.stamp
        result = gate.observe(decode(msg), stamp.sec*10**9 + stamp.nanosec,
                              node.get_clock().now().nanoseconds)
        print(result['state'], 'compact', round(result.get('compact',0),3),
              'offset', round(result.get('offset',0),3), 'streak', gate.count)
    node.create_subscription(Image, '/camera', on_frame, qos_profile_sensor_data)
    try:
        deadline = time.monotonic()+12
        while time.monotonic()<deadline and gate.count<5 and not gate.correction:
            rclpy.spin_once(node, timeout_sec=.2)
        print('CONFIRM' if gate.count>=5 else 'OFFSET' if gate.correction else 'HOLD',
              'preview only, no motion')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
