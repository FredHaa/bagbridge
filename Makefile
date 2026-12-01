# Developer entry points. Everything runs inside the ROS 2 container, so the host only needs Docker.
#
#   make image                 build the dev image (ROS_DISTRO=jazzy|lyrical)
#   make build                 colcon build
#   make test                  colcon test + results
#   make shell                 interactive shell in the workspace
#   make convert BAG=... OUT=...
#   make render  IN=...  OUT=video.mp4
#
# DATA is mounted read-only at /data inside the container.

ROS_DISTRO ?= jazzy
IMAGE      ?= bagbridge:$(ROS_DISTRO)
DATA       ?= $(CURDIR)/data
BUILD_TYPE ?= RelWithDebInfo
CMAKE_ARGS ?=
JOBS       ?= $(shell nproc)

DOCKER_RUN = docker run --rm --init $(DOCKER_TTY) \
	--user $(shell id -u):$(shell id -g) \
	-v $(CURDIR):/ws -v $(DATA):/data:ro \
	--network host --ipc host \
	-e ROS_DOMAIN_ID -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
	$(IMAGE)
DOCKER_TTY := $(shell [ -t 0 ] && echo -it)
IN_WS = bash -c 'source /opt/ros/$(ROS_DISTRO)/setup.bash && [ ! -f install/setup.bash ] || source install/setup.bash; $(1)'

.PHONY: image image-desktop build test shell clean format tidy convert render

image:
	docker build --target dev --build-arg ROS_DISTRO=$(ROS_DISTRO) -t $(IMAGE) .

image-desktop:
	docker build --target desktop --build-arg ROS_DISTRO=$(ROS_DISTRO) -t bagbridge-desktop:$(ROS_DISTRO) .

build:
	$(DOCKER_RUN) $(call IN_WS,colcon build --symlink-install --parallel-workers $(JOBS) \
	  --cmake-args -DCMAKE_BUILD_TYPE=$(BUILD_TYPE) -DCMAKE_CXX_COMPILER_LAUNCHER=ccache $(CMAKE_ARGS))

test: build
	$(DOCKER_RUN) $(call IN_WS,colcon test --event-handlers console_direct- && colcon test-result --verbose)

shell:
	$(DOCKER_RUN) bash

clean:
	rm -rf build install log

format:
	$(DOCKER_RUN) bash -c 'find src -name "*.cpp" -o -name "*.hpp" | xargs clang-format -i'

tidy: build
	$(DOCKER_RUN) bash -c 'find src -name "*.cpp" -path "*/src/*" | xargs -P$(JOBS) -n1 clang-tidy -p build --quiet'

convert:
	$(DOCKER_RUN) $(call IN_WS,ros2 run bagbridge bagbridge convert $(BAG) -o $(OUT) $(ARGS))

render:
	$(DOCKER_RUN) $(call IN_WS,ros2 run bagbridge_viz bag_render $(IN) -o $(OUT) $(ARGS))
