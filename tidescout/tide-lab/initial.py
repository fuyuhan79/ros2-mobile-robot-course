import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.srv import GetMap
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('github_localization_probe', parameter_overrides=[
    Parameter('use_sim_time', value=True),
])
seen = {}
scan_sub = node.create_subscription(LaserScan, '/scan', lambda msg: seen.update(scan=msg), qos_profile_sensor_data)
pose_sub = node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda msg: seen.update(pose=msg), 10)
seed_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
get_map = node.create_client(GetMap, '/map_server/map')
update = node.create_client(Empty, '/request_nomotion_update')
buffer = Buffer(node=node)
listener = TransformListener(buffer, node)

def wait_until(predicate, seconds, label):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        rclpy.spin_once(node, timeout_sec=0.15)
    raise RuntimeError(label)

try:
    if not get_map.wait_for_service(timeout_sec=8):
        raise RuntimeError('Map server GetMap service not found')
    future = get_map.call_async(GetMap.Request())
    wait_until(future.done, 8, 'No GetMap response')
    grid = future.result().map
    info = grid.info
    assert info.width * info.height == len(grid.data) and len(grid.data) > 0
    print(f'MAP_LOADED={info.width}x{info.height}; resolution={info.resolution:.3f}; frame={grid.header.frame_id}')
    wait_until(lambda: 'scan' in seen and seed_pub.get_subscription_count() and node.get_clock().now().nanoseconds, 20, 'Missing scan, AMCL input, or simulation clock')
    print(f'SCAN_FRAME={seen["scan"].header.frame_id}')
    seed = PoseWithCovarianceStamped()
    seed.header.frame_id = 'map'
    seed.header.stamp = node.get_clock().now().to_msg()
    seed.pose.pose.orientation.w = 1.0
    seed.pose.covariance[0] = seed.pose.covariance[7] = 0.05**2
    seed.pose.covariance[35] = math.radians(5)**2
    seed_pub.publish(seed)
    if not update.wait_for_service(timeout_sec=6):
        raise RuntimeError('AMCL no-motion service not found')
    for _ in range(3):
        future = update.call_async(Empty.Request())
        wait_until(future.done, 4, 'No AMCL no-motion response')
        future.result()
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.10)
    wait_until(lambda: 'pose' in seen and buffer.can_transform('map', 'odom', rclpy.time.Time()), 12, 'AMCL pose or map-to-odom TF missing')
    pose = seen['pose'].pose.pose.position
    print(f'AMCL_POSE=({pose.x:.3f}, {pose.y:.3f}); TF=map->odom')
finally:
    node.destroy_node()
    rclpy.shutdown()
