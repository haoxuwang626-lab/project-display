from setuptools import setup

package_name = 'ball_detector_ros2'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='agilex',
    maintainer_email='agilex@todo.todo',
    description='ROS2 ball detector using YOLOv8 + depth camera',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ball_detector_node = ball_detector_ros2.ball_detector_node:main',
            'follow_ball_node = ball_detector_ros2.follow_ball_node:main',
            'ball_striker_directional_node = ball_detector_ros2.ball_striker_directional_node:main',
            'ball_striker_target_node = ball_detector_ros2.ball_striker_target_node:main',
            'ball_test_node = ball_detector_ros2.ball_test_node:main',
            'turn_control_test = ball_detector_ros2.turn_control_test:main',
            'turn_control_logger = ball_detector_ros2.turn_control_logger:main',
        ],
    },
)
