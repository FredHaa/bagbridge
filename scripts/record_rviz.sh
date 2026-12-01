#!/bin/bash
# Records RViz (view.launch.py without panels) under Xvfb to an MP4. Run in bagbridge-desktop:
#   scripts/record_rviz.sh <bag> <seconds> <rate> <out.mp4>
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
export ROS_DOMAIN_ID=43 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
Xvfb :98 -screen 0 1600x900x24 >/dev/null 2>&1 &
export DISPLAY=:98
sleep 1
ros2 launch bagbridge_viz view.launch.py bag:="$1" rate:="$3" images:=false panels:=false > /tmp/launch.log 2>&1 &
LAUNCH=$!
sleep 4.5   # player start_delay is 4 s
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 15 -video_size 1600x900 -i :98 -t "$2" -c:v libx264 -crf 18 -pix_fmt yuv420p "$4"
kill -INT $LAUNCH; sleep 2
grep -E "ERROR|playing|finished" /tmp/launch.log | head -5
