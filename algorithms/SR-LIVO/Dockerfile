# SR-LIVO (mwlasiuk/mw-sr_livo) for the LVIO benchmark (see NOTES.md).
# Requirements from its README, "Have Tested On": Ubuntu 20.04, GCC 9.4, CMake 3.16, Eigen 3.3.7, OpenCV 4.2,
# PCL 1.10, Ceres 1.14, ROS (Noetic) and livox_ros_driver. All come from Ubuntu 20.04 / ROS Noetic apt packages,
# except Livox-SDK and livox_ros_driver, which are built as in ../Omni-LIVO/Dockerfile.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t sr-livo_noetic .
#
# Run SR-LIVO by hand (its launch files write to $(find sr_livo)/output, which must exist):
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data sr-livo_noetic
#   mkdir -p src/sr_livo/output && roslaunch sr_livo livo_r3live_compressed.launch
#   rosbag play /root/data/SEQUENCE_NAME.bag --clock -d 1.0

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages
#
# python-is-python3: the IMU relay script (lvio/, BUNKER only)
# starts with "#!/usr/bin/env python", and Noetic ships only
# python3.
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg2 \
        lsb-release \
        git \
        build-essential \
        cmake \
        python3 \
        python3-pip \
        python3-dev \
        python-is-python3 \
        wget \
        unzip \
        pkg-config && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS Noetic repository
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
    | apt-key add -

RUN echo "deb http://packages.ros.org/ros/ubuntu focal main" \
    > /etc/apt/sources.list.d/ros.list


# ============================================================
# ROS Noetic (desktop-full: pcl_ros, cv_bridge, tf, rviz,
# topic_tools)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-noetic-desktop-full \
        python3-rosdep && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Libraries
#
# Ubuntu 20.04 provides Eigen 3.3.7, PCL 1.10, OpenCV 4.2 and
# Ceres 1.14 (with glog / gflags): the versions SR-LIVO was
# tested with.
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libeigen3-dev \
        libpcl-dev \
        libopencv-dev \
        libceres-dev \
        libgoogle-glog-dev \
        libgflags-dev \
        libboost-all-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Livox SDK (needed by livox_ros_driver)
# ============================================================

WORKDIR /root

RUN git clone https://github.com/Livox-SDK/Livox-SDK.git && \
    cd Livox-SDK/build && \
    cmake .. && \
    make -j"$(nproc)" && \
    make install


# ============================================================
# Catkin workspace: livox_ros_driver and mw-sr_livo (pinned)
#
# SR-LIVO's CMakeLists.txt finds livox_ros_driver (its Livox
# front end reads livox_ros_driver/CustomMsg), as its README
# requires.
# ============================================================

RUN mkdir -p ${CATKIN_WS}/src

WORKDIR ${CATKIN_WS}/src

RUN git clone https://github.com/Livox-SDK/livox_ros_driver.git

ARG SR_LIVO_COMMIT=97a26660ca0d3723e1556b447d3b7d34f2866555
RUN git clone https://github.com/mwlasiuk/mw-sr_livo.git sr_livo && \
    cd sr_livo && \
    git checkout "$SR_LIVO_COMMIT"


# ============================================================
# Build (catkin_make, as the README)
#
# Neither sr_livo's package.xml nor its target declares the
# livox_ros_driver dependency, so a parallel build could compile
# livo_node before CustomMsg.h exists: the message headers are
# generated first (as for lviorf / CLIC). No source change.
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release livox_ros_driver_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" && \
    test -x devel/lib/sr_livo/livo_node


# ============================================================
# LVIO benchmark addition (see NOTES.md): IMU relay used on
# BUNKER to convert the Livox acceleration from g to m/s^2 (our
# LVI-SAM's adapter, run with an identity rotation). Placed in
# the sr_livo package so roslaunch can start it.
# ============================================================

COPY lvio/lvio_imu_virtual_frame.py ${CATKIN_WS}/src/sr_livo/scripts/lvio_imu_virtual_frame.py
RUN chmod +x ${CATKIN_WS}/src/sr_livo/scripts/lvio_imu_virtual_frame.py


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
