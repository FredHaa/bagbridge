"""Generate an RViz2 configuration from the topics a bag actually contains.

Works for ROS1 bags (through `bagbridge info --json`) and rosbag2 directories (through their
metadata.yaml). Topic names differ between recordings, so a hand-written .rviz file would only
fit one of them.
"""

import json
import os
import pathlib
import subprocess

import yaml

from ament_index_python.packages import get_package_prefix


def is_ros1_bag(path):
    p = pathlib.Path(path)
    return p.is_file() and (p.name.endswith('.bag') or p.name.endswith('.bag.active'))


def topics_of(bag):
    """Return [(topic, ros2_type, latched)] for a ROS1 bag or a rosbag2."""
    if is_ros1_bag(bag):
        exe = os.path.join(get_package_prefix('bagbridge'), 'lib', 'bagbridge', 'bagbridge')
        info = json.loads(subprocess.run([exe, 'info', '--json', str(bag)],
                                         check=True, capture_output=True, text=True).stdout)
        return [(t['topic'], t['ros2_type'], t['latching']) for t in info['topics'] if t['convertible']]

    p = pathlib.Path(bag)
    meta_file = p / 'metadata.yaml' if p.is_dir() else p.parent / 'metadata.yaml'
    with open(meta_file) as f:
        meta = yaml.safe_load(f)['rosbag2_bagfile_information']
    topics = []
    for entry in meta['topics_with_message_count']:
        tm = entry['topic_metadata']
        qos = tm.get('offered_qos_profiles') or []
        if isinstance(qos, str):  # Humble stored the profiles as an embedded YAML string
            qos = yaml.safe_load(qos) or []
        latched = any(str(q.get('durability')) in ('transient_local', '1') for q in qos)
        topics.append((tm['name'], tm['type'], latched))
    return topics


def _qos(topic, latched):
    return {
        'Value': topic,
        'Depth': 5,
        'History Policy': 'Keep Last',
        'Reliability Policy': 'Reliable',
        'Durability Policy': 'Transient Local' if latched else 'Volatile',
    }


def _display(topic, ros2_type, latched, images_enabled):
    """RViz display for one topic, or None if RViz cannot show the type."""
    base = {'Name': topic, 'Enabled': True}
    if ros2_type == 'nav_msgs/msg/OccupancyGrid':
        costmap = 'costmap' in topic
        return {**base, 'Class': 'rviz_default_plugins/Map', 'Topic': _qos(topic, latched),
                'Update Topic': _qos(topic + '_updates', False),
                'Color Scheme': 'costmap' if costmap else 'map', 'Alpha': 0.6 if costmap else 1.0,
                'Draw Behind': not costmap}
    if ros2_type == 'sensor_msgs/msg/PointCloud2':
        return {**base, 'Class': 'rviz_default_plugins/PointCloud2', 'Topic': _qos(topic, latched),
                'Color Transformer': 'RGB8', 'Style': 'Points', 'Size (Pixels)': 2, 'Decay Time': 0}
    if ros2_type == 'visualization_msgs/msg/MarkerArray':
        return {**base, 'Class': 'rviz_default_plugins/MarkerArray', 'Topic': _qos(topic, latched)}
    if ros2_type == 'visualization_msgs/msg/Marker':
        return {**base, 'Class': 'rviz_default_plugins/Marker', 'Topic': _qos(topic, latched)}
    if ros2_type in ('object_msgs/msg/Objects', 'ar_track_alvar_msgs/msg/AlvarMarkers'):
        # Published by bagbridge_viz's objects_to_markers node.
        return {**base, 'Name': topic + ' (objects)', 'Class': 'rviz_default_plugins/MarkerArray',
                'Topic': _qos(topic + '/viz', False)}
    if ros2_type == 'nav_msgs/msg/Path':
        return {**base, 'Class': 'rviz_default_plugins/Path', 'Topic': _qos(topic, latched)}
    if ros2_type == 'geometry_msgs/msg/PoseStamped':
        return {**base, 'Class': 'rviz_default_plugins/Pose', 'Topic': _qos(topic, latched)}
    if ros2_type in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'):
        # RViz picks the image_transport plugin from the topic suffix (".../compressed").
        return {**base, 'Class': 'rviz_default_plugins/Image', 'Enabled': images_enabled,
                'Topic': _qos(topic, latched)}
    return None


def generate(topics, fixed_frame='map', follow_frame='base_link', max_images=2, panels=True):
    displays = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True, 'Cell Size': 1,
         'Plane Cell Count': 40, 'Reference Frame': '<Fixed Frame>'},
        {'Class': 'rviz_default_plugins/TF', 'Name': 'TF', 'Enabled': True, 'Show Names': False,
         'Show Arrows': False, 'Marker Scale': 0.5},
    ]
    images = 0
    for topic, ros2_type, latched in sorted(topics):
        is_image = 'Image' in ros2_type and 'Marker' not in ros2_type
        d = _display(topic, ros2_type, latched, images < max_images)
        if d is not None:
            displays.append(d)
            images += 1 if is_image else 0
    return {
        # Without panels the 3D view fills the window (for recordings and demos).
        'Panels': [
            {'Class': 'rviz_common/Displays', 'Name': 'Displays'},
            {'Class': 'rviz_common/Time', 'Name': 'Time'},
        ] if panels else [],
        'Visualization Manager': {
            'Class': '',
            'Displays': displays,
            'Enabled': True,
            'Global Options': {'Fixed Frame': fixed_frame, 'Background Color': '38; 36; 34',
                               'Frame Rate': 30},
            'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'}, {'Class': 'rviz_default_plugins/Select'}],
            'Views': {'Current': {
                'Class': 'rviz_default_plugins/ThirdPersonFollower' if follow_frame else 'rviz_default_plugins/TopDownOrtho',
                'Target Frame': follow_frame or '<Fixed Frame>',
                'Distance': 14.0, 'Pitch': 1.1, 'Yaw': 3.14, 'Focal Point': {'X': 0, 'Y': 0, 'Z': 0},
                'Name': 'Current View', 'Near Clip Distance': 0.01,
            }},
        },
        'Window Geometry': {'Height': 900, 'Width': 1600, 'Displays': {'collapsed': False}},
    }


def write(bag, path, fixed_frame='map', follow_frame='base_link', max_images=2, panels=True):
    """Write an RViz config for `bag` to `path`; returns the bag's (topic, type, latched) list."""
    topics = topics_of(bag)
    with open(path, 'w') as f:
        yaml.safe_dump(generate(topics, fixed_frame, follow_frame, max_images, panels), f, sort_keys=False)
    return topics
