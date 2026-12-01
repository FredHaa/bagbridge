#!/usr/bin/env python3
"""Write an RViz2 config with displays for every topic in a bag (ROS1 .bag or rosbag2).

    ros2 run bagbridge_viz make_rviz_config.py out/demos/usecase_1/people1 -o people1.rviz
"""

import argparse
import os
import sys

from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.join(get_package_share_directory('bagbridge_viz'), 'launch'))
import bagbridge_rviz  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('-o', '--output', required=True)
    parser.add_argument('--fixed-frame', default='map')
    parser.add_argument('--follow-frame', default='base_link')
    args = parser.parse_args()
    topics = bagbridge_rviz.write(args.bag, args.output, args.fixed_frame, args.follow_frame)
    print(f'wrote {args.output} ({len(topics)} topics)')


if __name__ == '__main__':
    main()
