# COIN-BIEVR (mwlasiuk/mw-COIN-BIEVR-extended) for the LVIO benchmark (see NOTES.md).
# Follows the fork's own docker/Dockerfile_ros1 and the scripts it runs (docker/scripts/), with these differences:
#   - the fork is cloned at a pinned commit instead of COPY of the build context, and the scripts are run from that
#     clone;
#   - everything runs as root in /catkin_ws (as the benchmark's other images), instead of a host-matching user in its
#     home; sudo is still installed because install_livox_ros1.sh calls it.
# No source changes.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t coin-bievr_noetic .
#
# Run COIN-BIEVR by hand (README "Run data", offline: process_bag reads the bag itself, as fast as it can):
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_BAGS:/root/data coin-bievr_noetic
#   roslaunch coin_bievr_ros process_bag.launch sensor_config:=ncd rosbag:=/root/data/<bag> rviz:=true

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
# The fork's scripts read CATKIN_WS (its Dockerfile: ENV CATKIN_WS, ENV SCRIPTS_PATH).
ENV CATKIN_WS=/catkin_ws
ENV COIN_BIEVR_SRC=/catkin_ws/src/COIN-BIEVR
ENV SCRIPTS_PATH=/catkin_ws/src/COIN-BIEVR/docker/scripts

SHELL ["/bin/bash", "-c"]

# The fork's Dockerfile installs sudo first; git for the clone below.
RUN apt-get update && \
    apt-get install -y --no-install-recommends sudo git ca-certificates && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Clone mw-COIN-BIEVR-extended (pinned) into the catkin workspace
# (where the fork's Dockerfile COPYs it: catkin_ws/src/COIN-BIEVR)
# ============================================================

ARG COIN_BIEVR_COMMIT=e271d72a209142463471f4282f5d82b624cdbe9f
RUN mkdir -p ${CATKIN_WS}/src && \
    git clone https://github.com/mwlasiuk/mw-COIN-BIEVR-extended.git ${COIN_BIEVR_SRC} && \
    cd ${COIN_BIEVR_SRC} && \
    git checkout "$COIN_BIEVR_COMMIT" && \
    chmod a+x -R ${SCRIPTS_PATH}


# ============================================================
# The fork's Dockerfile_ros1 steps, in its order
# ============================================================

# General and ROS dependencies (python3-catkin-tools, python3-vcstool, glog, git)
RUN ${SCRIPTS_PATH}/install_deps_ros1.sh

# Ceres 2.2.0 from source into /usr/local
RUN ${SCRIPTS_PATH}/install_ceres.sh

# catkin workspace (Release, merged devel)
RUN ${SCRIPTS_PATH}/setup_workspace_ros1.sh

# Livox-SDK + livox_ros_driver (gen1) and Livox-SDK2 + livox_ros_driver2 (its default WITH_LIVOX=true).
# BUNKER uses the gen1 CustomMsg (/lvio/livox/lidar), which enables COIN_BIEVR_WITH_LIVOX.
RUN ${SCRIPTS_PATH}/install_livox_ros1.sh

# COIN-BIEVR itself: catkin build coin_bievr_ros -DROS_EDITION=ROS1
RUN ${SCRIPTS_PATH}/build_ros1.sh && \
    test -x ${CATKIN_WS}/devel/lib/coin_bievr_ros/process_bag


# ============================================================
# Start in the workspace (setup_workspace_ros1.sh already sources it in ~/.bashrc)
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
