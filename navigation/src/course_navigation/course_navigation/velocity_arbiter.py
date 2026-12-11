"""Select one velocity source and stop on a switch or missing input."""

from math import isfinite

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

    def _publish(self):
        age_ns = self._steady_clock.now().nanoseconds - self._received_ns
        if self._last_command is None or age_ns >= self._timeout_ns:
            self._output.publish(Twist())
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
