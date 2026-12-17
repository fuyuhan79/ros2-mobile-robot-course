from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    d=Path(__file__).parent.resolve()
    return LaunchDescription([
        ExecuteProcess(cmd=['ign','gazebo','-s','-r',str(d/'harbor.sdf')],output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='sim_bridge',
             parameters=[{'config_file':str(d/'bridge.yaml'),'use_sim_time':True}],output='screen'),
        Node(package='ros_gz_image',executable='image_bridge',arguments=['/camera'],output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':(d/'scout.urdf').read_text(),'use_sim_time':True}]),
        ExecuteProcess(cmd=['python3',str(d/'velocity_arbiter.py'),'--ros-args','-p','use_sim_time:=true'],output='screen')
    ])
