import os
from launch_ros.actions import Node
from launch import LaunchDescription
from rclpy.logging import get_logger
from launch_ros.actions import LifecycleNode
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription

LIDAR_MODEL = os.getenv('LIDAR_MODEL', 'TMINIPRO')
get_logger('bringup').info(f'LIDAR_MODEL: {LIDAR_MODEL}')
ROBOT_MODEL = os.getenv('ROBOT_MODEL', 'R2MINI')
get_logger('bringup').info(f'ROBOT_MODEL: {ROBOT_MODEL}')

def generate_launch_description():
    
    bringup_dir = get_package_share_directory('omorobot_bringup')
    description_dir = get_package_share_directory('omorobot_description')
    robot_dir = get_package_share_directory('omorobot_robot')

    if ROBOT_MODEL == 'R2MINI' or ROBOT_MODEL == 'DONKEYBOTI':
        lidar_yaml = LaunchConfiguration('lidar_yaml', default=os.path.join(bringup_dir, 'param', LIDAR_MODEL+'_'+ROBOT_MODEL+'.yaml'))
    else:
        lidar_yaml = LaunchConfiguration('lidar_yaml', default=os.path.join(bringup_dir, 'param', LIDAR_MODEL+'.yaml'))
    robot_yaml = LaunchConfiguration('robot_yaml', default=os.path.join(robot_dir, 'param', ROBOT_MODEL+'.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    lidar_yaml_arg = DeclareLaunchArgument('lidar_yaml', default_value=lidar_yaml)
    robot_yaml_arg = DeclareLaunchArgument('robot_yaml', default_value=robot_yaml)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value=use_sim_time)

    robot_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([robot_dir, '/launch/robot_launch.py']),
        launch_arguments={'robot_yaml': robot_yaml}.items()
    )

    lidar_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([bringup_dir, '/launch/ydlidar_ros2_driver_launch.py']),
        launch_arguments={'lidar_yaml': lidar_yaml}.items()
    )

    robot_state_publisher_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([description_dir, '/launch/robot_state_publisher_launch.py']),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # # -----------------------------------------------------------------------------------
    # # [추가] 순찰 모드 전용 가상 프레임 (base_link 기준 Yaw축 180도 회전) 상시 브로드캐스팅
    # # -----------------------------------------------------------------------------------
    # static_tf_pub_patrol_node = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_tf_pub_patrol',
    #     arguments=['0', '0', '0', '3.14159265359', '0', '0', 'base_footprint', 'base_footprint_patrol']
    # )

    # # -----------------------------------------------------------------------------------
    # # [수정 및 선언 추가] omorobot_robot 패키지에 들어있는 스위칭 노드 정의
    # # -----------------------------------------------------------------------------------
    # nav2_frame_switcher = Node(
    #     package='omorobot_robot',         # 스크립트가 있는 실제 패키지명
    #     executable='nav2_frame_switcher', # setup.py의 entry_points에 등록한 실행 네임
    #     name='nav2_frame_switcher',
    #     output='screen'
    # )

    ld = LaunchDescription()
    ld.add_action(lidar_yaml_arg)
    ld.add_action(robot_yaml_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(robot_node)
    ld.add_action(lidar_node)
    ld.add_action(robot_state_publisher_node)
    
    # # [추가] 정적 TF 노드 및 스위칭 제어 노드 등록
    # ld.add_action(static_tf_pub_patrol_node)
    # ld.add_action(nav2_frame_switcher)

    return ld