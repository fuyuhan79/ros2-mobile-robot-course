"""Select one velocity source and stop on a switch or missing input."""

from math import isfinite
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Empty
import control, json

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter


class VelocityArbiter(Node):
    """Publish the only ROS velocity stream consumed by the Gazebo bridge."""

    SOURCES = {
        'manual': '/cmd_vel_manual',
        'nav': '/navigation/cmd_vel',
        'vision': '/cmd_vel_vision',
    }

    def __init__(self):
        super().__init__('velocity_arbiter')
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._source = self.declare_parameter('source', 'manual').value
        timeout = self.declare_parameter(
            'timeout_sec', 0.5, ParameterDescriptor(read_only=True)).value
        if self._source not in self.SOURCES:
            raise ValueError(f'Unknown velocity source: {self._source}')
        if not isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout_sec must be finite and positive')
        self._timeout_ns = int(timeout * 1e9)
        self._last_command = None
        self._received_ns = 0
        # Accept a newly received command only after one zero-output timer tick.
        self._switch_pending = True
        self.declare_parameter('adaptive',False)
        self._data={}
        self.refresh=self.create_client(Empty,'/request_nomotion_update')
        self.refresh_at=-1.
        self.pending=None
        self._trace=self.create_publisher(String,'/tide/limits',10)
        self.create_subscription(LaserScan,'/scan',
            lambda msg:self.cache('scan',msg,control.clearance(msg)),qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',
            lambda msg:self.cache('pose',msg,control.uncertainty(msg.pose.covariance)),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._output = self.create_publisher(Twist, '/cmd_vel', 1)
        for source, topic in self.SOURCES.items():
            self.create_subscription(
                Twist, topic, lambda msg, name=source: self._receive(name, msg), 1)
        self.add_on_set_parameters_callback(self._on_parameter_update)
        self.create_timer(0.05, self._publish, clock=self._steady_clock)

    def _on_parameter_update(self, parameters):
        for parameter in parameters:
            if parameter.name != 'source':
                continue
            if parameter.type_ != Parameter.Type.STRING or parameter.value not in self.SOURCES:
                return SetParametersResult(successful=False, reason='Use manual, nav or vision')
            if parameter.value != self._source:
                self._source = parameter.value
                self._last_command = None
                self._switch_pending = True
                self._output.publish(Twist())
                self.get_logger().info(f'Selected {self._source}; cleared previous velocity')
        return SetParametersResult(successful=True)

    def _receive(self, source, command):
        if source != self._source or self._switch_pending:
            return
        components = (command.linear.x, command.linear.y, command.linear.z,
                      command.angular.x, command.angular.y, command.angular.z)
        if not all(isfinite(value) for value in components):
            self._last_command = None
            return
        self._last_command = command
        self._received_ns = self._steady_clock.now().nanoseconds

    def cache(self,key,msg,value):
        t=msg.header.stamp
        self._data[key]=(t.sec+t.nanosec*1e-9,value,self._steady_clock.now().nanoseconds)

    def recent(self,key,now,ttl):
        if key not in self._data:
            return None
        ts,value,wall=self._data[key]
        if key=='scan' and self._steady_clock.now().nanoseconds-wall>1.2e9:
            return None
        return value if ts>0 and -.2<=now-ts<=ttl else None

    def _publish(self):
        age_ns = self._steady_clock.now().nanoseconds - self._received_ns
        if self._last_command is None or age_ns >= self._timeout_ns:
            self._output.publish(Twist())
        elif self._source=='nav':
            now=self.get_clock().now().nanoseconds*1e-9
            gap=self.recent('scan',now,.5)
            sigma=self.recent('pose',now,5.)
            v,w=self._last_command.linear.x,self._last_command.angular.z
            active=self.get_parameter('adaptive').value
            if (active and sigma is None and now>=self.refresh_at
                    and self.refresh.service_is_ready() and (self.pending is None or self.pending.done())):
                self.pending=self.refresh.call_async(Empty.Request())
                self.refresh_at=now+1.
            x,z,why=control.limit(v,w,gap,sigma) if active else (v,w,'baseline')
            cmd=Twist()
            cmd.linear.x,cmd.angular.z=x,z
            self._output.publish(cmd)
            self._trace.publish(String(data=json.dumps(dict(t=now,v=v,w=w,out_v=x,out_w=z,
                gap=gap,sigma=sigma,reason=why,adaptive=active))))
        else:
            self._output.publish(self._last_command)
        self._switch_pending = False


def main():
    rclpy.init()
    node = None
    try:
        node = VelocityArbiter()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
