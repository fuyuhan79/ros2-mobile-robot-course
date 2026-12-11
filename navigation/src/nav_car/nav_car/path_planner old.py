import rclpy      
import numpy as np      
import cv2
import time
import tf_transformations    
from nav_car.Astar import Point, AStar                      
from rclpy.node import Node                                                      
from nav_msgs.msg import OccupancyGrid      
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

mapheight=None
mapwidth=None
resolution=None
position=None
mp=None
targetx= -1
targety= -3
velocity_pub=None
isarrived=False
global_astar=None

class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        #self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.pose_callback, 10)
        self.plan_path_pub = self.create_publisher(Path, '/plan_path', 10)
        self.robot_path_pub = self.create_publisher(Path, '/robot_path', 10)
        # 初始化目标点列表
        self.target_points = []
        self.current_target_index = 0

        # 订阅目标点话题
        self.target_subscriber = self.create_subscription(
            Float64MultiArray,
            'target_points_topic',
            self.target_callback,
            10
        )
        self.robot_points = []


    def target_callback(self, msg):
        # 收到新的目标点，更新目标点列表
        new_target_points = [(msg.data[i], msg.data[i + 1]) for i in range(0, len(msg.data), 2)]
        
        # 将新的目标点添加到现有的 target_points 列表中
        self.target_points.extend(new_target_points)

        # 如果目标点列表为空，重置索引
        if self.current_target_index == 0 and self.target_points:
            self.current_target_index = 0  

    def map_publisher(self, p, tp, c):  
        dx=tp.x-p.x
        dy=tp.y-p.y
        td=np.arctan2(dy,dx)
        vel_msg=Twist()
        direction,angledist=self.calcangle(c,td)
        if angledist<0.3:
            vel_msg.angular.z=direction*angledist*0.5
            vel_msg.linear.x=np.clip((abs(dx)+abs(dy))*0.05,0,0.5)
        else:
            vel_msg.angular.z=direction*angledist if angledist<0.2 else 0.2*direction
            vel_msg.linear.x=0.01
        self.vel_pub.publish(vel_msg)

    def map_callback(self, map_data):
        global mapheight, mapwidth, resolution, position, mp, global_astar
        mapheight = map_data.info.height
        mapwidth = map_data.info.width 
        resolution = map_data.info.resolution
        position = map_data.info.origin.position
        mp = np.array(map_data.data).reshape(mapheight,mapwidth)
        kernel = np.ones((5,5), np.uint8)
        mp = cv2.dilate(mp.astype('uint8'), kernel, iterations=1)
        global_astar = AStar(mp)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self.pose_callback)

    def pose_callback(self):
        # 等待地图可用
        while not hasattr(mp, 'shape'):
            time.sleep(0.1)
            self.get_logger().info('waiting for map topic')

        t = None
        x, y = None, None
        
        try:
            # 尝试查找变换
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().error(f'Failed to lookup transform: {e}')

        if t is not None:
            mapx = t.transform.translation.x
            mapy = t.transform.translation.y
            quaternion = [t.transform.rotation.x, t.transform.rotation.y,
                          t.transform.rotation.z, t.transform.rotation.w]
            a, b, c = self.quaternion2euler(quaternion)
            x, y = self.map2index(mapx, mapy)

            robot_point = Point(x, y)
            self.robot_path(robot_point)

            # 检查是否到达当前目标点
            if self.current_target_index < len(self.target_points):
                tx, ty = self.map2index(*self.target_points[self.current_target_index])
                if abs(x - tx) + abs(y - ty) < 3:  # 到达目标点的条件
                    self.get_logger().info('arrived target position.......')
                    self.vel_pub.publish(Twist())
                    global_astar.path = []
                    self.current_target_index += 1  # 移动到下一个目标点

            if x is not None and y is not None:
                self.get_logger().info(f"The target position list is: {self.target_points}")
                self.get_logger().info(f"The index is: {self.current_target_index}")
                s = Point(int(x), int(y))  # 起始点
                if self.current_target_index < len(self.target_points):
                    tx, ty = self.map2index(*self.target_points[self.current_target_index])
                    g = Point(int(tx), int(ty))
                    self.get_logger().info(f"The robot current position in array is: {[x, y]}")
                    self.get_logger().info(f"The robot target position in array is: {[tx, ty]}")
                    while global_astar is None:
                        time.sleep(1)
                        self.get_logger().info('waiting for map gen')
                    if global_astar.path == []:
                        global_astar.Run(s, g)
                        global_astar.show()
                    else:
                        global_astar.update(s)
                    self.get_logger().info(f"path planning completed")

                    if len(global_astar.path) > 0:
                        self.plan_path(global_astar.path)
                        # self.get_logger().info('{}'.format(global_astar.path))

                    if len(global_astar.path) > 5:
                        self.map_publisher(global_astar.path[0], global_astar.path[5], c)
                    elif len(global_astar.path) > 1:
                        self.map_publisher(global_astar.path[0], global_astar.path[-1], c)
                    else:
                        self.get_logger().info("achieve goal")

    def plan_path(self, path_points):
        path_record = Path()
        current_time = self.get_clock().now()
        for point in path_points:
            x,y = self.index2map(point.x, point.y)
            # self.get_logger().info(f"Point: x={x}, y={y}")
            pose = PoseStamped()
            pose.header.stamp = current_time.to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)  # 确保是浮点数
            pose.pose.position.y = float(y)  # 确保是浮点数

            path_record.header.stamp = current_time.to_msg()
            path_record.header.frame_id = 'map'
            path_record.poses.append(pose)

        self.plan_path_pub.publish(path_record)

    def robot_path(self, robot_point):
        path_record = Path()
        current_time = self.get_clock().now()

        self.robot_points.append(robot_point)
        for point in self.robot_points:
            x,y = self.index2map(point.x, point.y)
            # self.get_logger().info(f"Point: x={x}, y={y}")
            pose = PoseStamped()
            pose.header.stamp = current_time.to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)  # 确保是浮点数
            pose.pose.position.y = float(y)  # 确保是浮点数

            path_record.header.stamp = current_time.to_msg()
            path_record.header.frame_id = 'map'
            path_record.poses.append(pose)

        self.robot_path_pub.publish(path_record)
        
    def quaternion2euler(self, quaternion):
        r = R.from_quat(quaternion)
        euler = r.as_euler('xyz', degrees=False) #randian
        return euler
    
    def map2index(self, mapx, mapy):
        x=(mapx-position.x)/resolution
        y=(mapy-position.y)/resolution
        #self.get_logger().info('x={},y={}'.format(x,y))
        return x,y
    
    def index2map(self, x, y):
        return resolution*x+position.x,resolution*y+position.y
    
    def calcangle(self, start_theta, end_theta):
    #change -pi - pi to  0 - 6.28
        if start_theta < 0: start_theta = np.pi*2 + start_theta 
        if end_theta < 0: end_theta = np.pi*2 + end_theta
        theta = end_theta - start_theta
        if theta > 0:
            if theta > np.pi:
                return -1, np.pi*2 - theta
            else:
                return 1, theta
        if theta < 0:
            if theta > -np.pi:
                return -1, abs(theta)
            else:
                return 1, np.pi*2 + theta
        return 0,0

def main():
    rclpy.init()                             
    node = PathPlanner() 
    rclpy.spin(node)                             
    node.destroy_node()                             
    rclpy.shutdown()    