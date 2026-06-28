import os
from launch_ros.actions import Node
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

ROBOT_MODEL = os.getenv('ROBOT_MODEL', 'R2MINI')

def generate_launch_description():
    navigation_dir = get_package_share_directory('omorobot_navigation2')
    # bringup_launch.py 대신 navigation_launch.py가 있는 경로를 참조합니다.
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    # 설정 파일 경로
    params_file = LaunchConfiguration('params_file', default=os.path.join(navigation_dir, 'param', ROBOT_MODEL+'.yaml'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    params_file_arg = DeclareLaunchArgument('params_file', default_value=params_file)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value=use_sim_time)

    # [수정 포인트] 
    # 1. 'bringup_launch.py'는 AMCL을 포함하므로 사용하지 않습니다.
    # 2. 'navigation_launch.py'를 사용하여 Controller, Planner 등 주행 관련 노드만 켭니다.
    # 3. Cartographer가 지도를 이미 만들고 있으므로 'map' 인자는 넘기지 않습니다.
    navigation_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_launch_dir, '/navigation_launch.py']),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': use_sim_time
        }.items()
    )

    ld = LaunchDescription()
    ld.add_action(params_file_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(navigation_node)

    return ld