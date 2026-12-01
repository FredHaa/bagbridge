#!/usr/bin/env bash
# Developer entry point. Everything runs inside the ROS 2 container; the host only needs Docker.
#
#   ./dev.sh image [desktop]     build the image (ROS_DISTRO=jazzy|lyrical)
#   ./dev.sh build [colcon args] colcon build
#   ./dev.sh test                colcon test + results
#   ./dev.sh shell               interactive shell in the workspace (bagbridge, bag_render on PATH)
#   ./dev.sh run <command...>    run one command in the workspace, e.g. ./dev.sh run bagbridge info /data/x.bag
#   ./dev.sh rviz <bag> [args]   RViz2 via view.launch.py (needs the desktop image and an X display)
#   ./dev.sh fuzz [secs] [target...]  build bagbridge_core with libFuzzer and fuzz each target
#
# Environment: ROS_DISTRO (default jazzy), DATA (mounted read-only at /data, default ./data).
set -euo pipefail
cd "$(dirname "$0")"

ROS_DISTRO=${ROS_DISTRO:-jazzy}
DATA=${DATA:-$PWD/data}
IMAGE=bagbridge:$ROS_DISTRO
# Jazzy uses the conventional build/ and install/; other distros get their own directories.
SUFFIX=$([ "$ROS_DISTRO" = jazzy ] && echo "" || echo "-$ROS_DISTRO")
COLCON_DIRS="--build-base build$SUFFIX --install-base install$SUFFIX"
mkdir -p "$DATA"

docker_run() {
  local image=$1; shift
  local tty=()
  [ -t 0 ] && tty=(-it)
  docker run --rm --init "${tty[@]}" --user "$(id -u):$(id -g)" \
    -v "$PWD:/ws" -v "$DATA:/data:ro" --network host --ipc host \
    -e ROS_DOMAIN_ID -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
    "$image" "$@"
}

# Runs a command with the ROS environment and the workspace overlay sourced.
in_ws() {
  docker_run "$IMAGE" bash -c "source /opt/ros/$ROS_DISTRO/setup.bash
    [ -f install$SUFFIX/setup.bash ] && source install$SUFFIX/setup.bash
    export PATH=/ws/install$SUFFIX/bagbridge/lib/bagbridge:/ws/install$SUFFIX/bagbridge_viz/lib/bagbridge_viz:/ws/install$SUFFIX/bagbridge_eval/lib/bagbridge_eval:\$PATH
    $*"
}

cmd=${1:-help}
shift || true
case $cmd in
  image)
    if [ "${1:-}" = desktop ]; then
      docker build --target desktop --build-arg ROS_DISTRO="$ROS_DISTRO" -t "bagbridge-desktop:$ROS_DISTRO" .
    else
      docker build --target dev --build-arg ROS_DISTRO="$ROS_DISTRO" -t "$IMAGE" .
    fi ;;
  build)
    in_ws "colcon build $COLCON_DIRS --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_COMPILER_LAUNCHER=ccache $*" ;;
  test)
    in_ws "colcon test $COLCON_DIRS --event-handlers console_direct- && colcon test-result --test-result-base build$SUFFIX --verbose" ;;
  shell)
    docker_run "$IMAGE" bash ;;
  run)
    in_ws "$*" ;;
  rviz)
    IMAGE=bagbridge-desktop:$ROS_DISTRO
    bag=$1; shift
    in_ws "ros2 launch bagbridge_viz view.launch.py bag:=$bag $*" ;;
  fuzz)
    in_ws "CC=clang CXX=clang++ colcon build --build-base build-fuzz --install-base install-fuzz \
             --packages-select bagbridge_core --cmake-args -DBAGBRIDGE_FUZZ=ON -DBUILD_TESTING=OFF \
             -DCMAKE_BUILD_TYPE=RelWithDebInfo && scripts/fuzz.sh build-fuzz/bagbridge_core $*" ;;
  *)
    sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
