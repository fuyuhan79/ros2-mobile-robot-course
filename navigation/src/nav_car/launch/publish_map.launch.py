import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description():
    ld = LaunchDescription()
    package_dir = get_package_share_directory('nav_car')
    map_file = os.path.join(get_package_share_directory('nav_car'), 'map', 'slam_toolbox', 'map_1725111373.yaml')
    
    rviz_node=Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=[ '-d', package_dir +'/sdf/rviz.rviz', ]
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_file}]
    )

    lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_mapper',
        output='screen',
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )

    delay_action = TimerAction(
        period=5.0, 
        actions=[map_server_node, lifecycle_node]
    )
    ld.add_action(rviz_node)
    ld.add_action(delay_action)
    return ld
