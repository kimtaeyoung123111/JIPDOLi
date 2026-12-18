"""
로봇 없이 RViz에서 모델 확인:
  ros2 launch amr_description display.launch.py
로봇에서 robot.launch.py가 실행 중이면 RViz만:
  ros2 launch amr_description display.launch.py rsp:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    return LaunchDescription([
        DeclareLaunchArgument('rsp', default_value='true', description='robot_state_publisher 함께 실행'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'description.launch.py')),
            condition=IfCondition(LaunchConfiguration('rsp'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(pkg, 'rviz', 'amr_model.rviz')]),
    ])
