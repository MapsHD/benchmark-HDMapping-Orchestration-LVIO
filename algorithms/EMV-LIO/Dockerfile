# For clean, no cache environment:
# docker system prune -a && sudo docker-clean --all
#
# Build docker image
# docker build --no-cache -t emv-lio_melodic .
# (the benchmark builds it with steps/2_build_images/build_images.sh)
#
# Give docker access to display:
# xhost +local:docker
#
# Run docker image:
# docker run -it --rm \
#     --net=host \
#     --privileged \
#     -e DISPLAY=$DISPLAY \
#     -e QT_X11_NO_MITSHM=1 \
#     -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#     -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data \
#     emv-lio_melodic
#
# Run EMV-LIO:
# docker terminal : roslaunch emv_lio run.launch
# docker terminal : rosbag play /root/data/DATASET.bag
#
# Follows the upstream README (Ubuntu 18.04, ROS Melodic, Ceres 1.14, GTSAM 4.0, catkin_make). Upstream ships no
# Dockerfile; the recipe is that of lviorf_melodic (both are LVI-SAM-based), without GeographicLib and
# imu_filter_madgwick, which EMV-LIO does not use (its ImuTracker builds the orientation). The README builds GTSAM
# from its (dead) bitbucket default branch; the borglab 4.0 PPA is LVI-SAM's README choice. See NOTES.md.

FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=melodic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages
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
        python \
        dirmngr \
        software-properties-common \
        wget \
        unzip \
        libatlas-base-dev \
        libsuitesparse-dev \
        libgoogle-glog-dev \
        libgflags-dev \
        libeigen3-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# GTSAM 4.0 (README: ppa:borglab/gtsam-release-4.0)
# ============================================================

RUN add-apt-repository ppa:borglab/gtsam-release-4.0 && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        libgtsam-dev \
        libgtsam-unstable-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS Melodic repository
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
    | apt-key add -

RUN echo "deb http://packages.ros.org/ros/ubuntu bionic main" \
    > /etc/apt/sources.list.d/ros1.list


# ============================================================
# ROS Melodic (desktop-full: RViz, PCL, OpenCV, cv_bridge,
# image_transport compressed plugins, xacro, robot_state_publisher)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-melodic-desktop-full && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS environment
# ============================================================

RUN echo "source /opt/ros/melodic/setup.bash" >> /root/.bashrc


# ============================================================
# Ceres Solver 1.14.0 (README)
# ============================================================

WORKDIR /opt/ceres_build

RUN wget -O ceres.zip https://github.com/ceres-solver/ceres-solver/archive/1.14.0.zip && \
    unzip -q ceres.zip && \
    cd ceres-solver-1.14.0 && mkdir ceres-bin && cd ceres-bin && \
    cmake .. -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF && \
    make install -j"$(nproc)"


# ============================================================
# Clone mw-EMV-LIO (pinned) into the catkin workspace
# (the fork has no commits of its own: = BingqiShen/EMV-LIO)
# ============================================================

WORKDIR ${CATKIN_WS}/src

ARG EMV_LIO_COMMIT=efc31dc812ad2d3cfcf3f6227ca921474e76f54f
RUN git clone https://github.com/mwlasiuk/mw-EMV-LIO.git emv_lio && \
    cd emv_lio && \
    git checkout "$EMV_LIO_COMMIT"


# ============================================================
# Build (catkin_make, as the README). No source change.
#
# - imuPreintegration includes utility.h only, and the three VIO
#   executables have no CMake dependency on the package's
#   generated messages, so the message headers are generated
#   first (as for lviorf / CLIC / r2live).
# - GTSAM 4.0's exported link interface names Boost::timer,
#   which EMV-LIO's CMakeLists never defines (LVI-SAM's does):
#   lvio/emv_lio_boost_timer.cmake, injected after
#   project(emv_lio), adds find_package(Boost COMPONENTS timer).
#   See NOTES.md.
# ============================================================

COPY lvio/emv_lio_boost_timer.cmake /root/lvio/emv_lio_boost_timer.cmake

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PROJECT_emv_lio_INCLUDE=/root/lvio/emv_lio_boost_timer.cmake \
        emv_lio_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PROJECT_emv_lio_INCLUDE=/root/lvio/emv_lio_boost_timer.cmake \
        -j"$(nproc)"


# ============================================================
# LVIO benchmark addition (see NOTES.md): IMU relay used on
# BUNKER to convert the Livox acceleration from g to m/s^2 (our
# LVI-SAM's adapter, run with an identity rotation). Placed in
# the emv_lio package so roslaunch can start it.
# ============================================================

COPY lvio/lvio_imu_virtual_frame.py ${CATKIN_WS}/src/emv_lio/scripts/lvio_imu_virtual_frame.py
RUN chmod +x ${CATKIN_WS}/src/emv_lio/scripts/lvio_imu_virtual_frame.py


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
