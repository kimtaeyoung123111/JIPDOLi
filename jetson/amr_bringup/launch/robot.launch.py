"""
젯슨 노드 실행: 모터 브리지, IMU, EKF, 라이다, 로봇 모델 (+ 선택: SLAM)

  ros2 launch amr_bringup robot.launch.py                 # 기본
  ros2 launch amr_bringup robot.launch.py slam:=true      # 지도 만들 때
  ros2 launch amr_bringup robot.launch.py bridge:=false   # 브리지 제외 (브리지 단독 테스트용)

켜는 순서
  - 배터리 스위치를 켜고 5초 뒤 실행 (모터 보드 부팅 대기)
  - 실행 후 5초 동안 차를 건드리지 않기 (IMU 바이어스 측정)

센서 장착 위치(TF)는 amr_description/urdf/amr.urdf.xacro에서 설정한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 라이다 USB 장치 (by-id 경로라 포트 번호가 바뀌어도 고정). 다른 라이다는 lidar_port:= 로 지정
LIDAR_PORT = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
              'ae77f2b8db6ff01189888f301045c30f-if00-port0')


def generate_launch_description():
    pkg = get_package_share_directory('amr_bringup')
    ekf_yaml = os.path.join(pkg, 'config', 'ekf.yaml')
    slam_yaml = os.path.join(pkg, 'config', 'slam_params.yaml')
    sllidar_launch = os.path.join(get_package_share_directory('sllidar_ros2'),
                                  'launch', 'sllidar_c1_launch.py')
    slam_launch = os.path.join(get_package_share_directory('slam_toolbox'),
                               'launch', 'online_async_launch.py')
    desc_launch = os.path.join(get_package_share_directory('amr_description'),
                               'launch', 'description.launch.py')

    on = lambda name: IfCondition(LaunchConfiguration(name))  # noqa: E731

    args = [
        DeclareLaunchArgument('bridge', default_value='true', description='모터 브리지 실행'),
        DeclareLaunchArgument('imu', default_value='true', description='UM7 IMU 노드 실행'),
        DeclareLaunchArgument('ekf', default_value='true', description='EKF 실행 (/odom + TF)'),
        DeclareLaunchArgument('lidar', default_value='true', description='RPLIDAR C1 실행'),
        DeclareLaunchArgument('slam', default_value='false', description='SLAM Toolbox (지도 만들 때만)'),
        DeclareLaunchArgument('lidar_port', default_value=LIDAR_PORT, description='라이다 시리얼 포트'),
    ]

    bridge = Node(package='amr_bringup', executable='cmd_vel_bridge', name='cmd_vel_bridge',
                  output='screen', condition=on('bridge'))

    imu = Node(package='amr_bringup', executable='imu_publisher', name='imu_publisher',
               output='screen', condition=on('imu'))

    # ekf.yaml의 최상위 이름(ekf_filter_node)과 노드 이름이 같아야 설정을 읽음
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               output='screen', parameters=[ekf_yaml],
               remappings=[('odometry/filtered', '/odom')], condition=on('ekf'))

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sllidar_launch),
        launch_arguments={'serial_port': LaunchConfiguration('lidar_port')}.items(),
        condition=on('lidar'))

    # robot_state_publisher: 센서 TF와 /robot_description 발행
    model = IncludeLaunchDescription(PythonLaunchDescriptionSource(desc_launch))

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={'slam_params_file': slam_yaml, 'use_sim_time': 'false'}.items(),
        condition=on('slam'))

    return LaunchDescription(args + [bridge, imu, ekf, lidar, model, slam])
