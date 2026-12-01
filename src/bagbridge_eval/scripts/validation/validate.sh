#!/usr/bin/env bash
# Runs the original Python evaluation scripts (original/, unmodified) and the C++ ports in --legacy
# mode on the same recordings, then compares every number they print.
#
#   src/bagbridge_eval/scripts/validation/validate.sh ~/data/sync/experiments
#
# The originals need ROS1, which is end-of-life. They run here in a Python 3.8 container with
# the library versions of the time (motmetrics 1.2.0, numpy 1.19, ...) and small stand-ins
# (shims/) for the ROS1 APIs they import: rosbag on top of the pure-Python `rosbags` reader with
# rosbag's message order, rospy, tf and tf2_ros. tf2_ros carries the calibration from
# calibrate_marker_plane.py to calc_dist.py, which in 2021 ran as two ROS nodes.
set -euo pipefail
EXP=$(realpath "$1")
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../../.." && pwd)
OUT=out/validation  # relative to the workspace, which dev.sh mounts at /ws
mkdir -p "$WS/$OUT/ref" "$WS/$OUT/port"

docker build -q -t bagbridge-eval-reference "$HERE" >/dev/null
original() {
  docker run --rm -e PYTHONPATH=/shims -e MPLBACKEND=Agg -v "$HERE/shims:/shims:ro" -v "$HERE/original:/orig:ro" \
    -v "$EXP:/exp:ro" -v "$WS/$OUT:/out" -w /out bagbridge-eval-reference "$@"
}

# Calibration recording per scenario: only the static scenario used calibration_static.bag.
SCENARIOS=("static calibration_static.bag static/total" "straight calibration_dynamic_groups.bag straight/total"
           "diagonal calibration_dynamic_groups.bag diagonal/total" "group calibration_dynamic_groups.bag group")
TRACKERS=(ctdet_dla ctdet_resnet multi_pose_dla)

echo "running the original scripts..."
for m in "${TRACKERS[@]}"; do
  original python /orig/calc_mot.py -i "/exp/icinco_tracking/tracked_people/$m" > "$WS/$OUT/ref/mot_$m.txt" &
done
for s in "${SCENARIOS[@]}"; do
  read -r name calib folder <<< "$s"
  original bash -c "export TF_STORE=/out/ref/tf_$name.json
    python /orig/calibrate_marker_plane.py -i /exp/collision_detection/$calib > /dev/null
    mkdir -p ref/$name && cd ref/$name && python /orig/calc_dist.py -i /exp/collision_detection/$folder" \
    > "$WS/$OUT/ref/dist_$name.txt" &
done
wait

echo "running the C++ ports..."
cmds=""
for m in "${TRACKERS[@]}"; do
  cmds+="mot_eval /data/icinco_tracking/tracked_people/$m --legacy --csv $OUT/port/mot_$m.csv > /dev/null; "
done
for s in "${SCENARIOS[@]}"; do
  read -r name calib folder <<< "$s"
  cmds+="proxemics_eval /data/collision_detection/$folder --calibration /data/collision_detection/$calib --legacy > $OUT/port/dist_$name.txt; "
done
DATA="$EXP" "$WS/dev.sh" run "$cmds"

python3 "$HERE/compare_mot.py" "$WS/$OUT"
python3 "$HERE/compare_proxemics.py" "$WS/$OUT"
