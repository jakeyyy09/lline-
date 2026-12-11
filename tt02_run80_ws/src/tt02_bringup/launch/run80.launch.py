# Run80 실행 (시스템 실행만. 차량 출발은 별도 'start' 명령 = /run80/start 서비스)
# 런타임 Python: 이 launch 파일과 YOLO 추론 워커(tt02_yolo_worker.py)만. 나머지 실시간 노드는 모두 C++.
import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('tt02_bringup'), 'config', 'run80.yaml')
    models = os.path.join(get_package_share_directory('tt02_perception'), 'models')
    worker = os.path.join(get_package_prefix('tt02_perception'), 'lib', 'tt02_perception', 'tt02_yolo_worker.py')
    py = os.environ.get('TT02_PYTHON', '/usr/bin/python3')   # ultralytics/TensorRT 가 설치된 인터프리터
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('hw', default_value='true'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('log', default_value='true'),
        DeclareLaunchArgument('dry_run', default_value='false'),   # true: hw_driver 가 I2C/GPIO 를 열지 않음 (모터 출력 없음)
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        Node(package='rplidar_ros', executable='rplidar_node', name='rplidar', output='screen',
             condition=IfCondition(Arg('lidar')),
             parameters=[{'channel_type': 'serial', 'serial_port': Arg('lidar_port'), 'serial_baudrate': 460800,
                          'frame_id': 'laser', 'inverted': False, 'angle_compensate': True, 'scan_mode': 'Standard'}]),
        Node(package='tt02_hw', executable='hw_driver_node', name='hw_driver', output='screen',
             condition=IfCondition(Arg('hw')), parameters=[params, {'dry_run': Arg('dry_run')}]),
        ExecuteProcess(cmd=[py, worker, '--lane-model', os.path.join(models, 'lane_v2.engine'),
                            '--sign-model', os.path.join(models, 'sign_best_v5.engine'),
                            '--imgsz', '640', '--lane-conf', '0.35', '--sign-conf', '0.25', '--obstacle-conf', '0.15',
                            '--device', '0'],
                       name='tt02_yolo_worker', output='screen', condition=IfCondition(Arg('perception')),
                       additional_env={'OMP_NUM_THREADS': '2', 'OPENBLAS_NUM_THREADS': '2'}),
        Node(package='tt02_perception', executable='perception_node', name='tt02_perception', output='screen',
             condition=IfCondition(Arg('perception')), parameters=[params]),
        Node(package='tt02_drive', executable='drive_node', name='tt02_drive', output='screen',
             condition=IfCondition(Arg('drive')), parameters=[params, {'dry_run': Arg('dry_run')}]),   # dry_run 이면 start 거부
        Node(package='tt02_recorder', executable='recorder_node', name='tt02_recorder', output='screen',
             condition=IfCondition(Arg('log')), parameters=[params, {'params_file': params}]),
    ])
