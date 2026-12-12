# MINS (mwlasiuk/mw-MINS) for the LVIO benchmark (see NOTES.md).
# Follows the fork's own Dockerfile_noetic_20_04 (ROS Noetic on Ubuntu 20.04, perception packages,
# python3-catkin-tools, `catkin build` of the whole repository), with these differences:
#   - ubuntu:20.04 + ros-noetic-desktop-full (which includes the perception packages) instead of the
#     ros:noetic-perception-focal image, so that RViz is available (the benchmark's default LVIO_RVIZ=1);
#   - the repository is cloned at a pinned commit instead of COPY of a checkout (its submodule
#     mins_data/GroundTruths, KAIST ground truth, is not fetched: not used);
#   - the benchmark's offline wrapper and input converter (lvio/, in /opt/lvio).
# No source changes.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t mins_noetic .
#
# Run MINS by hand (README: "Directly reading the ros bag file"; it reads the bag itself):
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data mins_noetic
#   roslaunch mins rosbag.launch config:=kaist/kaist_LC path_gt:=urban30.txt path_bag:=/root/data/urban30.bag

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/catkin_ws
ENV MINS_SRC=/catkin_ws/src/MINS

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages
# ============================================================

RUN echo 'Etc/UTC' > /etc/timezone && \
    ln -sf /usr/share/zoneinfo/Etc/UTC /etc/localtime && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        tzdata \
        ca-certificates \
        curl \
        gnupg2 \
        lsb-release \
        git \
        build-essential \
        cmake \
        python3 \
        python-is-python3 && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS Noetic (desktop-full: perception packages as the fork's
# ros:noetic-perception-focal base, plus RViz) and catkin tools
# (the fork's Dockerfile: python3-catkin-tools)
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - && \
    echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros1.list

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-noetic-desktop-full \
        python3-catkin-tools && \
    rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc


# ============================================================
# Clone mw-MINS (pinned) into the catkin workspace
# ============================================================

ARG MINS_COMMIT=62e1b047962c708a040a877f090d0cc7dca66678
RUN mkdir -p ${CATKIN_WS}/src && \
    git clone https://github.com/mwlasiuk/mw-MINS.git ${MINS_SRC} && \
    cd ${MINS_SRC} && \
    git checkout "$MINS_COMMIT"


# ============================================================
# Build (the fork's Dockerfile: catkin build of the workspace;
# MINS's CMakeLists sets -O3 itself)
# ============================================================

RUN source /opt/ros/noetic/setup.bash && \
    catkin build --workspace ${CATKIN_WS} && \
    test -x ${CATKIN_WS}/devel/lib/mins/bag


# ============================================================
# LVIO benchmark addition (see NOTES.md): the launch-prefix of
# MINS's bag node (writes trajectory_tum.txt after the run) and
# the input converter it uses on BUNKER (Livox IMU g -> m/s^2)
# ============================================================

COPY lvio/mins_offline.sh lvio/mins_input_bag.py /opt/lvio/
RUN chmod +x /opt/lvio/mins_offline.sh


# ============================================================
# Automatically source ROS + workspace; start in workspace
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
