import math
import time

import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Empty
from turtlesim.msg import Pose
from turtlesim.srv import Kill, SetPen, Spawn


def heart_point(t, side):
    """side = -1 for the left half, +1 for the right half."""
    x = 5.5 + side * 0.22 * 16 * math.sin(t) ** 3
    y = 5.8 + 0.22 * (
        13 * math.cos(t) - 5 * math.cos(2 * t)
        - 2 * math.cos(3 * t) - math.cos(4 * t)
    )
    return x, y


def call_service(node, name, service_type, request):
    client = node.create_client(service_type, name)
    try:
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Service {name} is unavailable. Start turtlesim first.")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done():
            raise RuntimeError(f"Service {name} timed out.")
        return future.result()
    finally:
        node.destroy_client(client)


class Turtle:
    def __init__(self, node, name, side, color):
        self.pose = None
        self.targets = [heart_point(math.pi * i / 80, side) for i in range(81)]
        self.target_index = 1

        # Both turtles start at the notch at the top of the heart.
        x, y = heart_point(0.0, side)
        request = Spawn.Request(x=x, y=y, theta=math.pi / 2, name=name)
        response = call_service(node, "/spawn", Spawn, request)
        if response.name != name:
            raise RuntimeError(f"Could not spawn {name}.")

        r, g, b = color
        pen = SetPen.Request(r=r, g=g, b=b, width=4, off=0)
        call_service(node, f"/{name}/set_pen", SetPen, pen)
        self.velocity = node.create_publisher(Twist, f"/{name}/cmd_vel", 1)
        self.subscription = node.create_subscription(
            Pose, f"/{name}/pose", self.update_pose, 1
        )

    def update_pose(self, pose):
        self.pose = pose

    def step(self):
        """Publish a velocity toward the current waypoint."""
        if self.pose is None:
            return False

        command = Twist()
        while self.target_index < len(self.targets):
            x, y = self.targets[self.target_index]
            dx, dy = x - self.pose.x, y - self.pose.y
            distance = math.hypot(dx, dy)
            last = self.target_index == len(self.targets) - 1
            if distance <= (0.018 if last else 0.055):
                self.target_index += 1
                continue

            # Convert the velocity toward the waypoint into turtle coordinates.
            # Turtlesim accepts both forward and sideways velocity.
            gain = min(2.8, 1.5 / distance)
            cos_theta = math.cos(self.pose.theta)
            sin_theta = math.sin(self.pose.theta)
            command.linear.x = gain * (cos_theta * dx + sin_theta * dy)
            command.linear.y = gain * (-sin_theta * dx + cos_theta * dy)

            # Face along the path without letting steering block translation.
            prev_x, prev_y = self.targets[self.target_index - 1]
            heading = math.atan2(y - prev_y, x - prev_x)
            error = (heading - self.pose.theta + math.pi) % (2 * math.pi) - math.pi
            command.angular.z = max(-2.0, min(2.0, 3.0 * error))
            break

        self.velocity.publish(command)
        return self.target_index == len(self.targets)


def main():
    rclpy.init()
    node = rclpy.create_node("draw_heart")
    turtles = []
    try:
        # Reset the drawing so the script can be run again.
        call_service(node, "/reset", Empty, Empty.Request())
        call_service(node, "/kill", Kill, Kill.Request(name="turtle1"))
        turtles.append(Turtle(node, "turtle_left", -1, (255, 125, 160)))
        turtles.append(Turtle(node, "turtle_right", 1, (255, 220, 130)))

        deadline = time.monotonic() + 60.0
        while rclpy.ok() and time.monotonic() < deadline:
            # Process pose callbacks for both turtles before each control update.
            for _ in range(4):
                rclpy.spin_once(node, timeout_sec=0.0)
            finished = [turtle.step() for turtle in turtles]
            if all(finished):
                node.get_logger().info("Heart complete.")
                return
            time.sleep(0.025)

        raise RuntimeError("Drawing timed out before both turtles reached the tip.")
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for turtle in turtles:
                turtle.velocity.publish(Twist())
            rclpy.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
