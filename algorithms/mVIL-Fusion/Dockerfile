# For clean, no cache environment:
# docker system prune -a && sudo docker-clean --all
#
# Build docker image
# docker build --no-cache -t mvil-fusion_melodic .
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
#     mvil-fusion_melodic
#
# Run mVIL-Fusion (README):
# docker terminal : roslaunch vils_estimator mynteye_leishen_outdoor.launch
# docker terminal : rosbag play /root/data/DATASET.bag
#
# Follows the upstream README: gcc 7 (Ubuntu 18.04's default), catkin_make. Upstream ships no Dockerfile and
# names no ROS, Ceres or GTSAM version: ROS Melodic (gcc 7; vils_mapping needs C++17 and CMake >= 3.8),
# the distribution's Ceres, and GTSAM 4.0 from its PPA (as lvi-sam_melodic). See NOTES.md.

FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=melodic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws
ENV MVIL_SRC=/root/catkin_ws/src/mVIL-Fusion

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages (+ Ceres: find_package(Ceres) in
# camera_model, vils_estimator and vils_mapping)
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
        libeigen3-dev \
        libceres-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# GTSAM 4.0 (vils_mapping: find_package(GTSAM); the PPA used by
# lvi-sam_melodic / lviorf_melodic)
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
# image_transport compressed plugins)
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
# Clone mw-mVIL-Fusion (pinned) into the catkin workspace
# ============================================================

WORKDIR ${CATKIN_WS}/src

ARG MVIL_FUSION_COMMIT=3dcb644e34f5c5908b46c78fb87505e9a800e803
RUN git clone https://github.com/mwlasiuk/mw-mVIL-Fusion.git mVIL-Fusion && \
    cd mVIL-Fusion && \
    git checkout "$MVIL_FUSION_COMMIT"


# ============================================================
# fast_gicp (static library)
#
# vils_estimator and vils_mapping (global_octree, global_ikdtree)
# link vils_estimator/src/lidar_functions/fast_gicp/build/
# libfast_gicp.a, which the repository does not contain. The repo
# ships its source as lidar_functions/fast_gicp-master.zip
# (SMRT-AIST fast_gicp 7798ac5) and keeps, in lidar_functions/
# fast_gicp/, only the headers, which the authors edited
# (EIGEN_MAKE_ALIGNED_OPERATOR_NEW). The library is built from
# the zip's src/ and CMakeLists.txt against those headers:
# - ROS not sourced, so catkin is not found and add_library()
#   stays static (catkin would turn BUILD_SHARED_LIBS on);
# - BUILD_apps OFF (the zip's demo programs).
# The zip's package.xml is not copied, so catkin does not see a
# fast_gicp package. No source change.
# ============================================================

RUN cd ${MVIL_SRC}/vils_estimator/src/lidar_functions && \
    unzip -q fast_gicp-master.zip -d /tmp/fast_gicp_zip && \
    cp -r /tmp/fast_gicp_zip/fast_gicp-master/src /tmp/fast_gicp_zip/fast_gicp-master/CMakeLists.txt fast_gicp/ && \
    rm -rf /tmp/fast_gicp_zip && \
    mkdir -p fast_gicp/build && cd fast_gicp/build && \
    env -u CMAKE_PREFIX_PATH cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_apps=OFF && \
    make -j"$(nproc)" && \
    test -f libfast_gicp.a


# ============================================================
# Build (catkin_make, as the README)
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" && \
    test -x devel/lib/vils_estimator/vils_estimator && \
    test -x devel/lib/vils_mapping/global_octree && \
    test -x devel/lib/vils_mapping/global_ikdtree


# ============================================================
# LVIO benchmark addition (see NOTES.md): IMU relay used on
# BUNKER to convert the Livox acceleration from g to m/s^2 (our
# LVI-SAM's adapter, run with an identity rotation). Placed in
# the vils_estimator package so roslaunch can start it.
# ============================================================

COPY lvio/lvio_imu_virtual_frame.py ${MVIL_SRC}/vils_estimator/scripts/lvio_imu_virtual_frame.py
RUN chmod +x ${MVIL_SRC}/vils_estimator/scripts/lvio_imu_virtual_frame.py


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
