import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


packagepath = get_package_share_directory('trackroad')  
worldsdf=packagepath+'/models/raceworldallinone.sdf'

def generate_launch_description():
    gazebo_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch'),
            '/gz_sim.launch.py']),
        launch_arguments=[('gz_args',worldsdf + ' -r')]
        )

    bridge_node=Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[ {'config_file':packagepath+'/config/track_bridge.yaml'},],
        )

    image_bridge_node=Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/camera']
    )

    track_node =Node(
        package='trackroad',
        executable='trackroad',
    )

    # 循迹节点不使用 TF，但 RViz 的 Fixed Frame 是 map。
    # 发布一个静态 map->odom，避免 RViz 报 "Frame [map] does not exist"。
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
    )

    rviz_node =Node(
        package='rviz2',
        executable='rviz2',
        arguments=[ '-d', packagepath+'/config/rviz.rviz', ]
    )
    return LaunchDescription([
        gazebo_node,
        bridge_node,
        image_bridge_node,
        track_node,
        static_tf_node,
        rviz_node
    ])