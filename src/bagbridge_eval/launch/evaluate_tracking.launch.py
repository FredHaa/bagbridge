"""Evaluate the people tracker live: play a tracking bag (ROS1 or rosbag2) and run the CLEAR-MOT
evaluator on it, both as components in one process with intra-process communication.

    ros2 launch bagbridge_eval evaluate_tracking.launch.py \
        bag:=/data/experiments/icinco_tracking/tracked_people/ctdet_dla/1_1.bag rate:=4.0

Watch the metrics with `ros2 topic echo /mot_evaluator/metrics`; the final table is logged on exit.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    args = [
        DeclareLaunchArgument('bag', description='ROS1 .bag with /ar_pose_marker and /object_tracker/objects'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('max_distance', default_value='0.0', description='Matching gate in metres (0: none)'),
    ]
    container = ComposableNodeContainer(
        name='tracking_evaluation',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        composable_node_descriptions=[
            ComposableNode(
                package='bagbridge', plugin='bagbridge::Ros1BagPlayer', name='ros1_bag_player',
                parameters=[{'bag': LaunchConfiguration('bag'), 'rate': LaunchConfiguration('rate'),
                             'topics': ['/ar_pose_marker', '/object_tracker/objects'], 'start_delay': 1.0}],
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='bagbridge_eval', plugin='bagbridge_eval::MotEvaluatorNode', name='mot_evaluator',
                parameters=[{'max_distance': LaunchConfiguration('max_distance'), 'use_sim_time': True}],
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
    )
    return LaunchDescription(args + [container])
