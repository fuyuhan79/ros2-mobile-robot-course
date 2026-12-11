"""Start Fortress and the ROS sensor and velocity paths for preflight."""


from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    car = get_package_share_path('nav_car')
    bridge_config = get_package_share_path('course_navigation') / 'config/preflight_bridge.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-s', '-r', '-v', '3', str(car / 'sdf/nav_world.sdf')],
            output='screen', name='fortress_server',
        ),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-g'], output='screen', name='fortress_gui',
            condition=IfCondition(LaunchConfiguration('gui')),
        ),
        Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'my_nav', '-file', str(car / 'sdf/nav_car.sdf'),
                       '-x', '1', '-y', '1', '-z', '0.05', '-name', 'nav_car'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
            parameters=[{'config_file': str(bridge_config), 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'use_sim_time': True,
                         'robot_description': (car / 'urdf/nav_car.urdf').read_text()}],
            output='screen',
        ),
        Node(
            package='course_navigation', executable='velocity_arbiter',
            parameters=[{'use_sim_time': True}], output='screen',
        ),
    ])
