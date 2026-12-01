"""Visualise a bag in RViz2: a ROS1 .bag (played directly by bagbridge) or a converted rosbag2.

    ros2 launch bagbridge_viz view.launch.py bag:=/data/demos/robohec/people_cost_2020-10-07-15-14-56.bag
    ros2 launch bagbridge_viz view.launch.py bag:=out/demos/usecase_1/people1 rate:=2.0 loop:=true

The RViz configuration is generated from the topics in the bag. Tracked objects
(object_msgs) and AR tags are turned into markers by the objects_to_markers node.
"""

import os
import sys
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import bagbridge_rviz  # noqa: E402


def _setup(context):
    bag = os.path.abspath(os.path.expanduser(LaunchConfiguration('bag').perform(context)))
    rate = float(LaunchConfiguration('rate').perform(context))
    loop = LaunchConfiguration('loop').perform(context).lower() == 'true'
    fixed = LaunchConfiguration('fixed_frame').perform(context)
    follow = LaunchConfiguration('follow_frame').perform(context)

    config = os.path.join(tempfile.mkdtemp(prefix='bagbridge_rviz_'), 'view.rviz')
    images = LaunchConfiguration('images').perform(context).lower() == 'true'
    panels = LaunchConfiguration('panels').perform(context).lower() == 'true'
    topics = bagbridge_rviz.write(bag, config, fixed, follow, max_images=2 if images else 0, panels=panels)
    actions = []

    if bagbridge_rviz.is_ros1_bag(bag):
        actions.append(Node(
            package='bagbridge', executable='ros1_bag_player', name='ros1_bag_player', output='screen',
            parameters=[{'bag': bag, 'rate': rate, 'loop': loop, 'start_delay': 4.0}]))
    else:
        cmd = ['ros2', 'bag', 'play', bag, '--clock', '100', '--rate', str(rate), '--delay', '4']
        actions.append(ExecuteProcess(cmd=cmd + (['--loop'] if loop else []), output='screen'))

    objects = [t for t, ty, _ in topics if ty == 'object_msgs/msg/Objects']
    tags = [t for t, ty, _ in topics if ty == 'ar_track_alvar_msgs/msg/AlvarMarkers']
    if objects or tags:
        params = {'use_sim_time': True}
        if objects:
            params['object_topics'] = objects
        else:
            params['object_topics'] = ['']  # typed placeholder; an empty topic is skipped below
        if tags:
            params['alvar_topics'] = tags
        actions.append(Node(package='bagbridge_viz', executable='objects_to_markers_node',
                            name='objects_to_markers', output='screen', parameters=[params]))

    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', config], parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='ROS1 .bag file or rosbag2 directory'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('images', default_value='true', description='Show camera images in RViz'),
        DeclareLaunchArgument('panels', default_value='true',
                              description='Show the Displays and Time panels (false: only the 3D view)'),
        DeclareLaunchArgument('fixed_frame', default_value='map'),
        DeclareLaunchArgument('follow_frame', default_value='base_link'),
        OpaqueFunction(function=_setup),
    ])
