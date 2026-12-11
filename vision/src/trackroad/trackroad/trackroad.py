import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image as RosImg

class TrackRoad(Node):
    def __init__(self):
        super().__init__('track_node')
        self.speed = Twist()
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10) 
        self.camera_subscription = self.create_subscription(RosImg, '/camera', self.image_cb, 10)        

    def control(self, imgarr):
        #根据检测的轨迹结果，计算车辆的线速度和角速度
        roadpos = self.detectroad(imgarr)  
        dist = 160 - roadpos
        dr = np.sign(dist)
        absdist = abs(dist)
        
        if absdist < 10:
            lspeed, rspeed = 1.0, 0
        elif absdist < 20:
            lspeed, rspeed = 1.0, 0.1 * dr
        elif absdist < 30:
            lspeed, rspeed = 0.8, 0.2 * dr
        else:
            lspeed, rspeed = 0.5, 0.5 * dr
        self.set_speed(float(lspeed), float(rspeed))

    def image_cb(self, msg):
        #图像接收回调函数，每接收一幅图像进行一次控制
        height = msg.height
        width = msg.width
        data = np.frombuffer(msg.data, dtype=np.uint8)
        data = data.reshape((height, width, 3)) 
        self.control(data)

    def set_speed(self, linear_x, angular_z):
        #发布车辆速度控制话题
        self.speed.linear.x = linear_x
        self.speed.angular.z = angular_z
        self.cmd_publisher.publish(self.speed)

    def detectroad(self, imgarr):
        #检测图像中蓝线的x坐标
        r = imgarr.argmax(axis=2)  
        r = r == 2
        r = r.sum(axis=0)
        r = np.convolve(r, np.ones(11), 'same')
        return r.argmax()  
    
def main():
    rclpy.init()

    node = TrackRoad()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()