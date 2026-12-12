# OKVIS2-X (mwlasiuk/mw-OKVIS2-X) for the LVIO benchmark (see NOTES.md).
# Follows the README ("Building the project (no ROS2)": pure CMake, apt dependencies, Release), on Ubuntu 20.04
# (tested there per the README) with ROS Noetic for the benchmark's ROS 1 harness (roslaunch, rosbag Python):
#   - cmake >= 3.17, which the README requires on 20.04 for the bundled Ceres (from pip; 20.04 ships 3.16);
#   - the supereight2 submodule URL is SSH (git@github.com:...): fetched over HTTPS by a git url rewrite;
#   - -DBUILD_ROS2=OFF -DUSE_NN=OFF -DHAVE_LIBREALSENSE=OFF -DUSE_COLIDMAP=OFF (no ROS 2, no LibTorch: the LiDAR
#     configs use no CNN, no RealSense; the README: the LiDAR path does not support colour fusion);
#   - xvfb: the app always opens an OpenCV window (submap top view); headless runs get a virtual display;
#   - the benchmark's offline wrapper (lvio/): a tiny catkin package whose node converts the common bag into the
#     app's extended EuRoC folder, runs okvis2x_app_synchronous and converts its outputs.
# No source changes.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t okvis2-x_noetic .
#
# Run OKVIS2-X by hand (README, Example 1: Visual-Inertial-LiDAR):
#   docker run -it --rm -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DATASETS:/root/data okvis2-x_noetic
#   cd /opt/okvis2x/build && OMP_NUM_THREADS=2 ./okvis2x_app_synchronous ../src/config/vbr/okvis2-lidar-driving.yaml \
#       ../src/config/vbr/se2-lidar-driving.yaml /root/data/campus0/ /root/data/out/

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
# Silences the ROS 1 end-of-life notice printed by ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/catkin_ws
ENV OKVIS2X_SRC=/opt/okvis2x/src
ENV OKVIS2X_BUILD=/opt/okvis2x/build

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages and the README's dependencies
# (glog, BLAS/LAPACK, Eigen, SuiteSparse, Boost, OpenCV,
# GeographicLib (Ubuntu 20/22 package name), PCL), plus xvfb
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
        python3-pip \
        python3-numpy \
        python-is-python3 \
        libgoogle-glog-dev \
        libgflags-dev \
        libatlas-base-dev \
        liblapack-dev \
        libeigen3-dev \
        libsuitesparse-dev \
        libboost-dev \
        libboost-filesystem-dev \
        libopencv-dev \
        libgeographic-dev \
        libpcl-dev \
        xvfb && \
    rm -rf /var/lib/apt/lists/*

# README: "In Ubuntu 20.04, please upgrade your cmake >= 3.17" (bundled Ceres). A 3.x release: the submodules'
# old cmake_minimum_required values are refused by cmake 4.
RUN pip3 install --no-cache-dir "cmake==3.31.6" && \
    hash -r && cmake --version


# ============================================================
# ROS Noetic (ros-base: roslaunch and the rosbag Python API for
# the benchmark's wrapper; OKVIS2-X itself does not use ROS)
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - && \
    echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros1.list

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-noetic-ros-base && \
    rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc


# ============================================================
# Clone mw-OKVIS2-X (pinned) with its submodules
# (the fork has no commits of its own: = ethz-mrl/OKVIS2-X)
# ============================================================

ARG OKVIS2X_COMMIT=f5eede2a728919511108caf7b0abe14ee1720af1
RUN git config --global url."https://github.com/".insteadOf "git@github.com:" && \
    git clone https://github.com/mwlasiuk/mw-OKVIS2-X.git ${OKVIS2X_SRC} && \
    cd ${OKVIS2X_SRC} && \
    git checkout "$OKVIS2X_COMMIT" && \
    git submodule update --init --recursive


# ============================================================
# Build (README: Release, no ROS 2, no LibTorch, no RealSense;
# USE_COLIDMAP off for LiDAR). The apps and the DBoW2 vocabulary
# (small_voc.yml.gz, read next to the executable) land in the
# build folder.
# ============================================================

RUN cmake -S ${OKVIS2X_SRC} -B ${OKVIS2X_BUILD} \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_ROS2=OFF \
        -DUSE_NN=OFF \
        -DHAVE_LIBREALSENSE=OFF \
        -DUSE_COLIDMAP=OFF && \
    cmake --build ${OKVIS2X_BUILD} -j"$(nproc)" && \
    test -x ${OKVIS2X_BUILD}/okvis2x_app_synchronous && \
    test -f ${OKVIS2X_BUILD}/small_voc.yml.gz


# ============================================================
# LVIO benchmark addition (see NOTES.md): catkin package
# lvio_okvis2x whose node is the offline wrapper (bag -> EuRoC
# folder, okvis2x_app_synchronous, outputs -> TUM / PCD)
# ============================================================

COPY lvio/lvio_okvis2x ${CATKIN_WS}/src/lvio_okvis2x
COPY lvio/okvis2x_offline.sh lvio/bag_to_okvis2x.py lvio/okvis2x_outputs.py ${CATKIN_WS}/src/lvio_okvis2x/scripts/
RUN chmod +x ${CATKIN_WS}/src/lvio_okvis2x/scripts/* && \
    source /opt/ros/noetic/setup.bash && \
    cd ${CATKIN_WS} && \
    catkin_make


# ============================================================
# Automatically source ROS + workspace; start in the build folder
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc

WORKDIR ${OKVIS2X_BUILD}

CMD ["/bin/bash"]
