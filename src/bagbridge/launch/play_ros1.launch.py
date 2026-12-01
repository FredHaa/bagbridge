"""Play a ROS1 bag straight into ROS 2 (no conversion step).

    ros2 launch bagbridge play_ros1.launch.py bag:=/data/demos/usecase_1/people1.bag rate:=2.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('bag', description='Path to the ROS1 .bag file'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('start_offset', default_value='0.0'),
    ]
    player = Node(
        package='bagbridge',
        executable='ros1_bag_player',
        name='ros1_bag_player',
        output='screen',
        parameters=[{
            'bag': LaunchConfiguration('bag'),
            'rate': LaunchConfiguration('rate'),
            'loop': LaunchConfiguration('loop'),
            'start_offset': LaunchConfiguration('start_offset'),
        }],
    )
    return LaunchDescription(args + [player])
