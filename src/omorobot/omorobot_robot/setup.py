import os # add
from glob import glob # add
from setuptools import find_packages, setup

package_name = 'omorobot_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')), # add
        (os.path.join('share', package_name, 'param'), glob('param/*')), # add
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dr.K',
    maintainer_email='t.shaped.person@gmail.com',
    description='Launch scripts for robot',
    license='Apache License, Version 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_control = omorobot_robot.robot_control:main',
            'odom_test = omorobot_robot.odom_test:main',
            'mode_manager = omorobot_robot.mode_manager:main',
            'led_tower = omorobot_robot.led_tower:main',
            'rviz_streamer = omorobot_robot.rviz_streamer:main',
            'obstacle_marker = omorobot_robot.obstacle_marker:main',
            # 'nav2_frame_switcher = omorobot_robot.nav2_frame_switcher:main',
        ],
    },
)
