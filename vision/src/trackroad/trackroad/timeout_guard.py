"""接收时效保护：保留原版计算，仅在输出端实现超时与恢复。"""
import time
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import String
from trackroad.trackroad import TrackRoad


class TimeoutGuard(TrackRoad):
    def __init__(self):
        # 不调用原版构造器，避免创建能绕过保护的发布/订阅路径。
        Node.__init__(self, 'image_timeout_guard')
        self.timeout = float(self.declare_parameter('timeout', .60).value)
        self.period = float(self.declare_parameter('check_period', .02).value)
        self.recovery_frames = int(self.declare_parameter('recovery_frames', 3).value)
        self.accel = float(self.declare_parameter('recovery_accel', .5).value)
        if not (self.timeout > 0 and 0 < self.period < self.timeout and self.recovery_frames >= 1 and self.accel > 0):
            raise ValueError('保护参数必须为正，检查周期必须小于超时')
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/timeout_guard/status', 10)
        self.sub = self.create_subscription(Image, '/camera', self.image_cb, qos_profile_sensor_data)
        self.last_valid = None
        self.last_stamp = None
        self.state = 'WAITING'
        self.reason = 'never_received'
        self.count = 0
        self.target = (0., 0.)
        self.output_v = 0.
        self.last_tick = time.monotonic()
        self.timer = self.create_timer(self.period, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def stop(self, reason):
        self.state = 'STOPPED'
        self.reason = reason
        self.count = 0
        self.target = (0., 0.)
        self.output_v = 0.
        self.cmd_publisher.publish(Twist())

    def image_cb(self, msg):
        now = time.monotonic()
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        if (msg.encoding != 'rgb8' or msg.width < 11 or msg.height < 1
                or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step):
            self.stop('invalid_format')
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.stop('nonincreasing_stamp')
            return
        if self.last_valid is not None and now - self.last_valid > self.timeout:
            self.stop('receive_timeout')
        data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = data[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        self.last_stamp = stamp
        self.last_valid = now
        self.control(image)  # 原版计算调用下面set_speed，只保存候选，不直接发布。
        if self.state in ('WAITING', 'STOPPED', 'CONFIRMING'):
            self.count += 1
            self.state = 'CONFIRMING'
            self.reason = 'valid_sequence'
            if self.count >= self.recovery_frames:
                self.state = 'RECOVERING'
                self.reason = 'ramp'

    def detectroad(self, image):
        return TrackRoad.detectroad(self, image) * 320. / image.shape[1]

    def set_speed(self, linear_x, angular_z):
        self.target = (linear_x, angular_z)

    def tick(self):
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        age = None if self.last_valid is None else now - self.last_valid
        if age is not None and age > self.timeout and self.state != 'STOPPED':
            self.stop('receive_timeout')
        v, w = self.target
        cmd = Twist()
        if self.state == 'RECOVERING':
            self.output_v = min(v, self.output_v + self.accel * dt)
            cmd.linear.x = self.output_v
            cmd.angular.z = w * self.output_v / v if v else 0.
            if self.output_v >= v:
                self.state = 'RUNNING'
                self.reason = 'normal'
        elif self.state == 'RUNNING':
            cmd.linear.x, cmd.angular.z = v, w
            self.output_v = v
        self.cmd_publisher.publish(cmd)
        import json
        status = String()
        status.data = json.dumps(dict(mono=now, state=self.state, reason=self.reason,
                                     age=age, consecutive=self.count, target_v=v,
                                     target_w=w, v=cmd.linear.x, w=cmd.angular.z))
        self.status_pub.publish(status)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TimeoutGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 启动器与终端可能同时发送Ctrl+C；清理阶段忽略重复中断。
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.cmd_publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
