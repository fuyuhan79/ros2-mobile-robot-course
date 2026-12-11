import rclpy      
import numpy as np      
import cv2
from nav_car.Astar import Point, AStar                      
from rclpy.node import Node                                                      
from nav_msgs.msg import OccupancyGrid      
from nav_car.transformations import euler_from_quaternion
from geometry_msgs.msg import Twist
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        #地图相关
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.mapheight=None     #地图像素高度
        self.mapwidth=None      #地图像素宽度
        self.resolution=None    #地图分辨率
        self.origin=None        #地图起点的坐标
        self.mp=None            #存储地图数组
        self.astar=None         #路径规划算法
        #监听TF树
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        #发布规划和实际路径，以便在RViz2中对路径可视化
        self.plan_path_pub = self.create_publisher(Path, '/plan_path', 10)
        self.robot_path_pub = self.create_publisher(Path, '/robot_path', 10)
        # 初始化目标点列表
        self.target_points = []
        self.current_target_index = 0  #当前目标点
        # 订阅接收目标点的话题
        self.target_subscriber = self.create_subscription(Float64MultiArray,
                'target_points_topic',self.target_callback,10)
        self.robot_points = []
        #创建导航的计时器
        self.timer = self.create_timer(1.0, self.navigation)

    def target_callback(self, msg):
        # 收到新的目标点，更新目标点列表
        new_target_points = [(msg.data[i], msg.data[i + 1]) for i in range(0, len(msg.data), 2)]
        # 将新的目标点添加到现有的 target_points 列表中
        self.target_points.extend(new_target_points)

    def speed_controller(self,p,tp,c):
        #计算和发布小车的速度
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
        #将收地图
        self.mapheight = map_data.info.height
        self.mapwidth = map_data.info.width 
        self.resolution = map_data.info.resolution
        self.origin = map_data.info.origin.position
        #将地图转为数组　
        mp = np.array(map_data.data).reshape(self.mapheight,self.mapwidth)
        #进行膨胀操作，防止小车与障碍发生碰撞
        kernel = np.ones((5,5), np.uint8)
        mp = cv2.dilate(mp.astype('uint8'), kernel, iterations=1)
        self.astar = AStar(mp)
    
    def navigation(self):
        # 等待地图和Ａ*算法初始化
        if self.astar is None:
            self.get_logger().info('等待地图数据，稍候！')
            return         
        t, c,x,y= None,None,None,None
        try:
            # 通过TF变换定位机器人
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            self.get_logger().error(f'机器人定位失败，请在RViz2中初始化机器人位置！')
            return
        
        mapx = t.transform.translation.x
        mapy = t.transform.translation.y
        quaternion = [t.transform.rotation.x, t.transform.rotation.y,
                      t.transform.rotation.z, t.transform.rotation.w]
        _,_,c=euler_from_quaternion(quaternion)
        x, y = self.map2index(mapx, mapy)

        robot_point = Point(x, y)
        self.robot_path(robot_point)

        if self.target_points==[] : 
            self.get_logger().warn(f'没有目标点，请设置目标点！')
            return 
        if self.current_target_index>=len(self.target_points):
            self.get_logger().warn('已经完成所有点，等待新目标！')
            return
        #检查是否到达当前目标点if self.current_target_index < len(self.target_points):
        tx, ty = self.map2index(*self.target_points[self.current_target_index])
        if abs(x - tx) + abs(y - ty) < 3:  # 到达目标点的条件
            self.get_logger().info(f'到达第{self.current_target_index}个目标点.......')
            self.vel_pub.publish(Twist())
            self.astar.path = []
            self.current_target_index += 1  # 移动到下一个目标点
        else:
            self.get_logger().info(f"The target position list is: {self.target_points}")
            self.get_logger().info(f"The index is: {self.current_target_index}")
            s = Point(int(x), int(y))  # 起始点
            tx, ty = self.map2index(*self.target_points[self.current_target_index])
            g = Point(int(tx), int(ty))
            self.get_logger().info(f"The robot current position in array is: {[x, y]}")
            self.get_logger().info(f"The robot target position in array is: {[tx, ty]}")
            if self.astar.path == []:
                self.astar.Run(s, g)
            else:
                self.astar.update(s)
                self.get_logger().info(f"路径更新完毕！")
                if len(self.astar.path) > 0:
                        self.plan_path(self.astar.path)
                if len(self.astar.path) > 5:
                    self.speed_controller(self.astar.path[0], self.astar.path[5], c)
                elif len(self.astar.path) > 1:
                    self.speed_controller(self.astar.path[0], self.astar.path[-1], c)

    def plan_path(self, path_points):
        #发布机器人规划的路径
        path_record = Path()
        current_time = self.get_clock().now()
        for point in path_points:
            x,y = self.index2map(point.x, point.y)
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
        #发布机器人实际路径
        path_record = Path()
        current_time = self.get_clock().now()
        if len(self.robot_points)==0 or robot_point!=self.robot_points[-1]:
            self.robot_points.append(robot_point)
        for point in self.robot_points:
            x,y = self.index2map(point.x, point.y)
            pose = PoseStamped()
            pose.header.stamp = current_time.to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)  # 确保是浮点数
            pose.pose.position.y = float(y)  # 确保是浮点数

            path_record.header.stamp = current_time.to_msg()
            path_record.header.frame_id = 'map'
            path_record.poses.append(pose)

        self.robot_path_pub.publish(path_record)
        
    def map2index(self, mapx, mapy): #计算地图坐标到数组索引
        x=(mapx-self.origin.x)/self.resolution
        y=(mapy-self.origin.y)/self.resolution
        return x,y
    
    def index2map(self, x, y): #计算数组索引到地图坐标
        return self.resolution*x+self.origin.x,self.resolution*y+self.origin.y
    
    def calcangle(self, start_theta, end_theta):
        #计算初始角start_theta到目标角end_theta的最小转动角度和转动方向
        #change -pi ～ pi to  0 - 6.28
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
    try:
        rclpy.spin(node)                             
    except Exception:
        node.destroy_node()                          
    rclpy.shutdown()    