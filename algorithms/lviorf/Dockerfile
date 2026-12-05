# For clean, no cache environment:
# docker system prune -a && sudo docker-clean --all
#
# Build docker image
# docker build --no-cache -t lviorf_melodic .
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
#     lviorf_melodic
#
# Run lviorf:
# docker terminal : roslaunch lviorf run_lvi_sam_dataset.launch
# docker terminal : rosbag play /root/data/DATASET.bag
#
# Follows the upstream README (ROS Melodic, GTSAM 4.0 PPA, Ceres 1.14, catkin_make). Upstream ships no
# Dockerfile; the recipe is that of lvi-sam_melodic (lviorf is LVI-SAM-based), plus GeographicLib, which
# lviorf's CMakeLists requires. See NOTES.md.

FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=melodic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages (+ GeographicLib: find_package(GeographicLib)
# in lviorf's CMakeLists, module path /usr/share/cmake/geographiclib)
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
        libeigen3-dev \
        libgeographic-dev && \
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
# image_transport compressed plugins) + imu_filter_madgwick
# (the LVIO benchmark's IMU orientation, see NOTES.md)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-melodic-desktop-full \
        ros-melodic-imu-filter-madgwick && \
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
# Clone mw-lviorf (pinned) into the catkin workspace
# ============================================================

WORKDIR ${CATKIN_WS}/src

ARG LVIORF_COMMIT=ebe25407bc0c72886ebce77bce9c2ab67d7e0cbc
RUN git clone https://github.com/mwlasiuk/mw-lviorf.git lviorf && \
    cd lviorf && \
    git checkout "$LVIORF_COMMIT"


# ============================================================
# Build (catkin_make, as the README)
#
# imuPreintegration and the three VIO executables have no CMake
# dependency on lviorf's generated messages, so the message
# headers are generated first (as for CLIC / r2live). No source
# change.
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release lviorf_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"


# ============================================================
# LVIO benchmark addition (see NOTES.md): IMU relay used on
# BUNKER to convert the Livox acceleration from g to m/s^2 (our
# LVI-SAM's adapter, run with an identity rotation). Placed in
# the lviorf package so roslaunch can start it.
# ============================================================

COPY lvio/lvio_imu_virtual_frame.py ${CATKIN_WS}/src/lviorf/scripts/lvio_imu_virtual_frame.py
RUN chmod +x ${CATKIN_WS}/src/lviorf/scripts/lvio_imu_virtual_frame.py


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
