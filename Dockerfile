# syntax=docker/dockerfile:1.7-labs
#
# Reproducible build/run environment.
#   dev     : headless toolchain + all package dependencies (CI, conversion, rendering)
#   desktop : dev + RViz2 (run on a machine with a display, see README)
#
ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO}-ros-base AS dev
ARG ROS_DISTRO
ARG ROSDEP_SKIP=""
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        clang clang-tidy clang-format libclang-rt-dev llvm ccache gdb ffmpeg python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Only the manifests are copied, so editing sources does not invalidate the dependency layer.
COPY --parents src/*/package.xml /tmp/ws/
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths /tmp/ws/src --ignore-src -y --rosdistro "${ROS_DISTRO}" \
         ${ROSDEP_SKIP:+--skip-keys "${ROSDEP_SKIP}"} \
    && rm -rf /var/lib/apt/lists/* /tmp/ws

# The container usually runs as the host user (see dev.sh), who has no home directory here.
ENV HOME=/tmp/home \
    ROS_LOG_DIR=/tmp/home/.ros/log \
    CCACHE_DIR=/ws/.ccache
RUN mkdir -p /tmp/home && chmod 1777 /tmp/home \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /etc/bash.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /etc/bash.bashrc \
    && echo 'export PATH=/ws/install/bagbridge/lib/bagbridge:/ws/install/bagbridge_viz/lib/bagbridge_viz:/ws/install/bagbridge_eval/lib/bagbridge_eval:$PATH' >> /etc/bash.bashrc
WORKDIR /ws

FROM dev AS desktop
ARG ROS_DISTRO
# xvfb lets RViz run (and be screenshotted) on headless machines too.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 ros-${ROS_DISTRO}-image-transport-plugins xvfb \
    && rm -rf /var/lib/apt/lists/*
