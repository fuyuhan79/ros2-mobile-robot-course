"""Run Humble navigation in its own namespace with a single smoothed speed output."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NAVIGATION_NODES = (
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
)


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    navigation = [
        Node(package=package, executable=name, name=name, namespace='navigation',
             output='screen', parameters=[params, {'use_sim_time': True}],
             remappings=remaps)
        for package, name, remaps in NAVIGATION_NODES
    ]
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', namespace='navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': autostart,
                     'node_names': [name for _, name, _ in NAVIGATION_NODES]}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', description='Humble Nav2 parameter file'),
        DeclareLaunchArgument('autostart', default_value='false'),
        *navigation, lifecycle,
    ])
