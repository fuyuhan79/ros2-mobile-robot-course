"""Start the validated simulation and asynchronous SLAM Toolbox for mapping."""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_path('course_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Show the optional Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Show live SLAM displays'),
        DeclareLaunchArgument('rviz_display', default_value=EnvironmentVariable('DISPLAY', default_value=':0')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/sim_preflight.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', output='screen',
             parameters=[str(share / 'config/mapping.yaml'), {'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', name='mapping_rviz', output='screen',
             additional_env={'DISPLAY': LaunchConfiguration('rviz_display'), 'QT_QPA_PLATFORM': 'xcb'},
             arguments=['-d', str(share / 'config/mapping.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
