"""Preflight Nav2 or run one goal with the fixed project acceptance criteria."""

import argparse, os, copy
from std_msgs.msg import String
import csv
import json
import math
from pathlib import Path
import subprocess
import time
import traceback

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose, FollowPath
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path as PathMsg
from rcl_interfaces.msg import Parameter
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def xy_heading(p):
    return [p.position.x, p.position.y, yaw(p.orientation)]


def path_xy(path):
    return [[p.pose.position.x, p.pose.position.y] for p in path.poses]


class Trial(rclpy.node.Node):
    def __init__(self):
        super().__init__('navigation_verifier', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.planner_mode=os.environ.get('TIDE_PLANNER','nav2')
        self.direct=self.planner_mode!='nav2'
        self.endpoint='/navigation/follow_path' if self.direct else '/navigation/navigate_to_pose'
        self.navigation=ActionClient(self,FollowPath if self.direct else NavigateToPose,self.endpoint)
        self.custom_pub=self.create_publisher(PathMsg,'/tide/path',1)
        self.planner = ActionClient(self, ComputePathToPose, '/navigation/compute_path_to_pose')
        self.plan_marker = self.create_publisher(MarkerArray, '/mapping/heading_and_path', 10)
        self.inputs = {}
        self.trace=[]
        self.create_subscription(String,'/tide/limits',lambda m:self.trace.append(json.loads(m.data)),10)
        self.stationary_since = None
        for label, topic, msg_type, qos in (
            ('cmd','/cmd_vel',Twist,10), ('odom','/odom',Odometry,qos_profile_sensor_data),
            ('amcl','/amcl_pose',PoseWithCovarianceStamped,
             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            ('plan','/navigation/plan',PathMsg,10),
            ('global','/navigation/global_costmap/costmap_raw',Costmap,
             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            ('local','/navigation/local_costmap/costmap_raw',Costmap,
             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ):
            self.create_subscription(msg_type, topic, lambda m, key=label: self.accept(key,m), qos)

    def accept(self, key, msg):
        self.inputs[key] = time.monotonic(), msg
        if key in ('cmd','odom') and not self.slow_now():
            self.stationary_since = None
        if key == 'plan':
            self.show_plan(msg)

    def show_plan(self,path):
        m = Marker(ns='nav2_global_plan',id=0,type=Marker.LINE_STRIP)
        m.header.frame_id = 'map'
        m.pose.orientation.w = 1.
        m.scale.x = .055
        m.color.r,m.color.g,m.color.b,m.color.a = .16,.68,.17,1.
        for sample in path.poses:
            p = copy.copy(sample.pose.position)
            p.z = .18
            m.points.append(p)
        self.plan_marker.publish(MarkerArray(markers=[m]))

    def call(self, typ, name, msg, seconds=4.):
        client = self.create_client(typ,name)
        if not client.wait_for_service(timeout_sec=seconds):
            raise RuntimeError(f'No service: {name}')
        return self.wait(client.call_async(msg),seconds)

    def wait(self,future, seconds):
        end = time.monotonic()+seconds
        while not future.done() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.025)
        if not future.done():
            raise TimeoutError('ROS future did not finish')
        return future.result()

    def mode(self):
        r=self.call(GetParameters,'/velocity_arbiter/get_parameters',GetParameters.Request(names=['source']))
        return r.values[0].string_value

    def set_mode(self,source):
        p=Parameter(name='source')
        p.value.type,p.value.string_value=4,source
        r=self.call(SetParameters,'/velocity_arbiter/set_parameters',SetParameters.Request(parameters=[p]))
        assert r.results[0].successful and self.mode()==source

    def slow_now(self):
        for key in ('cmd','odom'):
            if key not in self.inputs or time.monotonic()-self.inputs[key][0]>.35:
                return False
            t=self.inputs[key][1]
            v=t if key=='cmd' else t.twist.twist
            if abs(v.linear.x)>=.01 or abs(v.angular.z)>=.02:
                return False
        return True

    def stopped(self,timeout=8):
        self.stationary_since=None
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.03)
            now=time.monotonic()
            if not self.slow_now():
                self.stationary_since=None
                continue
            if self.stationary_since is None:
                self.stationary_since=now
            if now-self.stationary_since>=1.:
                return {'continuous_wall_s':now-self.stationary_since,'cmd':
                        message_to_ordereddict(self.inputs['cmd'][1]),'odom_twist':
                        message_to_ordereddict(self.inputs['odom'][1].twist.twist)}
        return None

    def pose(self):
        t=self.buffer.lookup_transform('map','base_footprint',Time())
        return [t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)]

    def pose_msg(self,values):
        x,y,a=values
        p=PoseStamped()
        p.header.frame_id='map'
        p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x,p.pose.position.y=x,y
        p.pose.orientation.z,p.pose.orientation.w=math.sin(a/2),math.cos(a/2)
        return p

    def plan(self,target,start=None):
        if self.planner_mode in ('astar','plain'):
            from search import search
            cm=self.inputs['global'][1]
            meta=cm.metadata
            points=search(cm.data,meta.size_x,meta.size_y,meta.resolution,
                [meta.origin.position.x,meta.origin.position.y],
                self.pose() if start is None else start,xy_heading(target.pose),
                enhanced=self.planner_mode=='astar')
            p=PathMsg()
            p.header=target.header
            for a,b in zip(points,points[1:]):
                p.poses.append(self.pose_msg([*a,math.atan2(b[1]-a[1],b[0]-a[0])]))
            p.poses.append(target)
            self.custom_pub.publish(p)
        else:
            req=ComputePathToPose.Goal(goal=target,planner_id='GridBased',use_start=start is not None)
            if start is not None:
                req.start=self.pose_msg(start)
            h=self.wait(self.planner.send_goal_async(req),4)
            assert h.accepted
            f=self.wait(h.get_result_async(),10)
            assert f.status==GoalStatus.STATUS_SUCCEEDED, f.status
            p=f.result.path
        self.path_request=p
        pts=path_xy(p)
        assert len(pts)>1 and p.header.frame_id=='map'
        dest=[target.pose.position.x,target.pose.position.y]
        assert math.dist(pts[-1],dest)<=.09
        self.show_plan(p)
        cm=self.inputs['global'][1]
        res=cm.metadata.resolution
        ox,oy=cm.metadata.origin.position.x,cm.metadata.origin.position.y
        costs=[]
        for x,y in pts:
            ix,iy=math.floor((x-ox)/res),math.floor((y-oy)/res)
            assert 0<=ix<cm.metadata.size_x and 0<=iy<cm.metadata.size_y
            costs.append(cm.data[iy*cm.metadata.size_x+ix])
        assert max(costs)<253, max(costs)
        return {'start':pts[0],'end':pts[-1],'length_m':sum(math.dist(a,b) for a,b in zip(pts,pts[1:])),
                'costs':costs,'max_path_cost':max(costs),'poses':pts}

    def healthy(self):
        t=self.buffer.lookup_transform('map','base_footprint',Time())
        stamp=Time.from_msg(t.header.stamp)
        age=(self.get_clock().now()-stamp).nanoseconds*1e-9
        cov=self.inputs['amcl'][1].pose.covariance
        return age<.7 and max(cov[0],cov[7])<.35**2 and cov[35]<math.radians(25)**2

    def prepare(self):
        assert self.planner.wait_for_server(timeout_sec=8)
        assert self.navigation.wait_for_server(timeout_sec=8)
        deadline=time.monotonic()+8
        while time.monotonic()<deadline and not {'global','local','odom','cmd','amcl'}<=self.inputs.keys():
            rclpy.spin_once(self,timeout_sec=.05)
        assert {'global','local','odom','cmd','amcl'}<=self.inputs.keys(),list(self.inputs)
        assert self.mode()=='manual'
        adaptive=os.environ.get('TIDE_SPEED')=='1'
        param=Parameter(name='adaptive')
        param.value.type,param.value.bool_value=1,adaptive
        resp=self.call(SetParameters,'/velocity_arbiter/set_parameters',SetParameters.Request(parameters=[param]))
        assert resp.results[0].successful
        assert self.mode()=='manual', 'Velocity arbiter is not in manual mode'
        assert not self.get_publishers_info_by_topic('/cmd_vel_manual'), 'Manual command publisher is present'
        end = time.monotonic() + 6
        while not self.buffer.can_transform('map','base_footprint',Time()) and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.05)
        assert self.stopped(), 'Stationary streams did not meet the 1-second check'
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            try:
                if self.healthy():
                    break
            except TransformException:
                pass
            rclpy.spin_once(self, timeout_sec=.05)
        else:
            raise RuntimeError('Timed out waiting for a fresh map-to-base TF and bounded AMCL covariance')
        motion={
            '/navigation/cmd_vel_nav':({'controller_server','behavior_server'},{'velocity_smoother'}),
            '/navigation/cmd_vel':({'velocity_smoother'},{'velocity_arbiter'}),
            '/cmd_vel':({'velocity_arbiter'},{'sim_bridge'}),
        }
        graph={}
        for name,(pub,sub) in motion.items():
            publishers=self.get_publishers_info_by_topic(name)
            subscribers=self.get_subscriptions_info_by_topic(name)
            graph[name]={'publishers':[(p.node_namespace,p.node_name) for p in publishers],
                         'subscribers':[(p.node_namespace,p.node_name) for p in subscribers]}
            assert {p.node_name for p in publishers}==pub,graph
            assert sub<={p.node_name for p in subscribers},graph
        assert 'slam_toolbox' not in self.get_node_names()
        return graph

    def preflight(self,goals):
        data={'velocity':self.prepare(),'states':{},'costmaps':{},'plans':[],'pose':self.pose()}
        for name in ('/amcl','/map_server',*['/navigation/'+n for n in
            ('controller_server','smoother_server','planner_server','behavior_server',
             'bt_navigator','waypoint_follower','velocity_smoother','global_costmap/global_costmap',
             'local_costmap/local_costmap')]):
            state=self.call(GetState,name+'/get_state',GetState.Request()).current_state
            assert state.id==3,(name,state)
            data['states'][name]=state.label
        for key in ('global','local'):
            cm=self.inputs[key][1]
            assert cm.metadata.resolution>0 and any(x==254 for x in cm.data)
            data['costmaps'][key]={'frame':cm.header.frame_id,'size':[cm.metadata.size_x,cm.metadata.size_y],
                                  'lethal_cells':cm.data.count(254)}
        for i,g in enumerate(goals):
            spec=goal_pose(g)
            start=None if not i else goal_pose(goals[i-1])
            data['plans'].append(self.plan(self.pose_msg(spec),start))
        return data

    def execute(self,g,destination):
        result={'target':g,'status':None,'accepted':False}
        handle=None
        active=False
        path=[]
        destination.mkdir()
        try:
            result['velocity']=self.prepare()
            result['start_pose']=self.pose()
            spec=goal_pose(g)
            msg=self.pose_msg(spec)
            result['preflight_plan']=self.plan(msg)
            if self.direct:
                # Drain queued transforms after synchronous Python search.
                end=time.monotonic()+.3
                while time.monotonic()<end:
                    rclpy.spin_once(self,timeout_sec=.01)
                assert self.healthy() and self.stopped(), 'Pose or stationary check failed after planning'
            self.set_mode('nav')
            started=time.monotonic()
            start_sim=self.get_clock().now().nanoseconds/1e9
            result['wall_start_monotonic']=started
            result['sim_start_s']=start_sim
            with (destination/'feedback.jsonl').open('w',buffering=1) as log,                  (destination/'trajectory.csv').open('w',buffering=1) as traj:
                writer=csv.writer(traj)
                writer.writerow(['wall_monotonic','sim_s','map_x','map_y','yaw'])
                request=(FollowPath.Goal(path=self.path_request,controller_id='FollowPath',
                            goal_checker_id='general_goal_checker') if self.direct else NavigateToPose.Goal(pose=msg))
                future=self.navigation.send_goal_async(request,
                    feedback_callback=lambda f: None if log.closed else log.write(json.dumps(message_to_ordereddict(f.feedback))+'\n'))
                try:
                    handle=self.wait(future,5)
                except TimeoutError:
                    active=True  # An unconfirmed response can still be a live goal.
                    raise
                result['accepted']=handle.accepted
                if not handle.accepted:
                    raise RuntimeError('Action rejected')
                result['goal_uuid']=bytes(handle.goal_id.uuid).hex()
                active=True
                done=handle.get_result_async()
                last=0.
                unhealthy_since=None
                while not done.done():
                    rclpy.spin_once(self,timeout_sec=.025)
                    now=time.monotonic()
                    if now-started>=g['wall_timeout_s']:
                        raise TimeoutError('Goal wall timeout')
                    if now-last<.10:
                        continue
                    last=now
                    try:
                        current=self.pose()
                        healthy=self.healthy()
                    except TransformException:
                        healthy=False
                        current=None
                    if current:
                        path.append(current)
                        writer.writerow([now,self.get_clock().now().nanoseconds/1e9,*current])
                    if healthy:
                        unhealthy_since=None
                    elif unhealthy_since is None:
                        unhealthy_since=now
                    elif now-unhealthy_since>1.5:
                        raise RuntimeError('Localization became unstable')
                response=done.result()
                active=False
                result['status']=response.status
                result['action_result']=message_to_ordereddict(response.result)
                result['action_endpoint_pose']=self.pose()
                result['wall_s']=time.monotonic()-started
                result['sim_s']=self.get_clock().now().nanoseconds/1e9-start_sim
        except (Exception,KeyboardInterrupt) as error:
            result['error']=f'{type(error).__name__}: {error}'
            result['traceback']=traceback.format_exc()
        finally:
            if active:
                try:
                    if handle is not None:
                        response=self.wait(handle.cancel_goal_async(),5.)
                    else:
                        response=self.call(CancelGoal,self.endpoint+'/_action/cancel_goal',
                                           CancelGoal.Request(),seconds=2.5)
                    result['cancel_confirmed']=bool(response.goals_canceling)
                except Exception as error:
                    result['cancel_error']=str(error)
            try:
                self.set_mode('manual')
                result['stop']=self.stopped()
                result['end_pose']=self.pose()
                result['end_amcl']=xy_heading(self.inputs['amcl'][1].pose.pose)
                result['wall_end_monotonic']=time.monotonic()
                spec=goal_pose(g)
                endpoint=result['end_pose']
                result['xy_error_m']=math.dist(endpoint[:2],spec[:2])
                result['yaw_error_deg']=abs(math.degrees(math.remainder(endpoint[2]-spec[2],2*math.pi)))
                result['path_m']=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
            except Exception as error:
                result['stop_error']=str(error)
            if 'wall_start_monotonic' in result and 'wall_s' not in result:
                result['wall_s']=time.monotonic()-result['wall_start_monotonic']
                result['sim_s']=self.get_clock().now().nanoseconds/1e9-result['sim_start_s']
            result['pass']=bool(result['status']==GoalStatus.STATUS_SUCCEEDED and result.get('stop') and
                 result.get('xy_error_m',math.inf)<=.20 and result.get('yaw_error_deg',math.inf)<=15.)
            (destination/'limits.json').write_text(json.dumps(self.trace))
            (destination/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        return result['pass']


def goal_pose(g):
    return [g['map_x_m'],g['map_y_m'],g['yaw_rad']]


def main():
    p=argparse.ArgumentParser()
    p.add_argument('batch',type=Path)
    p.add_argument('target',type=int,choices=[0,1,2,3],help='0 checks Nav2 without sending navigation goals')
    p.add_argument('--attempt',default='attempt1')
    args=p.parse_args()
    goals=json.loads((args.batch/'goals.json').read_text())
    rclpy.init()
    trial=Trial()
    try:
        if args.target==0:
            if os.environ.get('TIDE_ORDER')=='1':
                from routing import optimize
                trial.prepare()
                decision=optimize(trial,goals)
                (args.batch/'order.json').write_text(json.dumps(decision,indent=2))
                if not decision['ranking']:
                    raise RuntimeError('No feasible tour')
                order=decision['ranking'][0]['order']
                goals.sort(key=lambda g:order.index(g['region']))
                for index,g in enumerate(goals,1):
                    g['number']=index
                (args.batch/'goals.json').write_text(json.dumps(goals,indent=2))
                print('Selected order',order)
            data=trial.preflight(goals)
            (args.batch/f'preflight_{args.attempt}.json').write_text(json.dumps(data,indent=2)+'\n')
            return 0
        return 0 if trial.execute(goals[args.target-1],args.batch/f'{args.attempt}_goal{args.target}') else 1
    finally:
        trial.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    raise SystemExit(main())
