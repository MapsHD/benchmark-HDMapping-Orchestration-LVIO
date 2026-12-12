# For clean, no cache environment:
# docker system prune -a && sudo docker-clean --all
#
# Build docker image
# docker build --no-cache -t r2live_melodic .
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
#     r2live_melodic
#
# Run R2LIVE:
# docker terminal 1 : roslaunch r2live demo.launch
# docker terminal 2 : rosbag play root/data/DATASET.bag
#
# Follows upstream docker/Dockerfile (ROS Melodic, Ceres 1.14.0, Livox-SDK v2.3.0,
# livox_ros_driver v2.6.0, the flann lz4 header workaround, catkin_make). See NOTES.md.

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
        python3 \
        dirmngr \
        wget \
        unzip \
        libatlas-base-dev \
        libgoogle-glog-dev \
        libeigen3-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS Melodic repository
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
    | apt-key add -

RUN echo "deb http://packages.ros.org/ros/ubuntu bionic main" \
    > /etc/apt/sources.list.d/ros1.list


# ============================================================
# ROS Melodic (desktop-full: RViz, perception, image_transport
# plugins) + the packages upstream's Dockerfile installs
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-melodic-desktop-full \
        ros-melodic-cv-bridge \
        ros-melodic-tf \
        ros-melodic-message-filters \
        ros-melodic-image-transport \
        ros-melodic-pcl-conversions \
        ros-melodic-pcl-ros \
        ros-melodic-perception \
        python-catkin-tools \
        python-rosdep && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS environment
# ============================================================

RUN echo "source /opt/ros/melodic/setup.bash" >> /root/.bashrc


# ============================================================
# Ceres Solver 1.14.0 (upstream Dockerfile)
# ============================================================

WORKDIR /opt/ceres_build

RUN wget -O ceres.zip https://github.com/ceres-solver/ceres-solver/archive/1.14.0.zip && \
    unzip -q ceres.zip && \
    cd ceres-solver-1.14.0 && mkdir ceres-bin && cd ceres-bin && \
    cmake .. && \
    make install -j"$(nproc)"


# ============================================================
# Livox-SDK v2.3.0 (upstream Dockerfile; needed by livox_ros_driver)
# ============================================================

WORKDIR /opt/livox_build

RUN wget -O livox.zip https://github.com/Livox-SDK/Livox-SDK/archive/refs/tags/v2.3.0.zip && \
    unzip -q livox.zip && \
    cd Livox-SDK-2.3.0/build && \
    cmake .. && \
    make -j"$(nproc)" && \
    make install


# ============================================================
# flann lz4 workaround (upstream Dockerfile): flann's bundled
# lz4 headers clash with the system lz4 used by rosbag
# ============================================================

RUN mv /usr/include/flann/ext/lz4.h /usr/include/flann/ext/lz4.h.bak && \
    mv /usr/include/flann/ext/lz4hc.h /usr/include/flann/ext/lz4hc.h.bak && \
    ln -s /usr/include/lz4.h /usr/include/flann/ext/lz4.h && \
    ln -s /usr/include/lz4hc.h /usr/include/flann/ext/lz4hc.h


# ============================================================
# livox_ros_driver v2.6.0 in its own workspace (upstream
# Dockerfile): r2live's package.xml does not declare it, so in a
# shared workspace catkin may configure r2live first. The r2live
# workspace below extends this one.
# ============================================================

WORKDIR /opt/livox_build

RUN wget -O livox_ros_driver.zip https://github.com/Livox-SDK/livox_ros_driver/archive/refs/tags/v2.6.0.zip && \
    mkdir -p ws_livox/src && \
    unzip -q livox_ros_driver.zip -d ws_livox/src && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    cd ws_livox && \
    catkin_make


# ============================================================
# Clone mw-r2live (pinned)
# ============================================================

WORKDIR ${CATKIN_WS}/src


ARG R2LIVE_COMMIT=e719ca266ab53ca8915ca4e1416152993f2a55d7
RUN git clone https://github.com/mwlasiuk/mw-r2live.git && \
    cd mw-r2live && \
    git checkout "$R2LIVE_COMMIT"


# ============================================================
# LVIO benchmark patches (see NOTES.md)
#
# 1. lvio/patch_r2live.py: Lidar_offset_to_IMU, a compile-time
#    constant upstream (Livox Avia), is read from
#    LVIO_LIDAR_OFFSET_TO_IMU (set by each dataset's launch file;
#    default: the Ouster value used for COCO). As in r3live.
# 2. Livox Mid-360 tags: the Livox front end keeps only points
#    with tag & 0x30 == 0x10 (Avia "return 1"). Mid-360 points
#    (BUNKER) carry 0x00, so accept both, as in Coco-LIC.
#    The Ouster path (COCO) is not affected.
# ============================================================

COPY lvio/patch_r2live.py /tmp/patch_r2live.py
RUN python3 /tmp/patch_r2live.py ${CATKIN_WS}/src/mw-r2live/r2live && \
    grep -q 'LVIO_LIDAR_OFFSET_TO_IMU' ${CATKIN_WS}/src/mw-r2live/r2live/src/fast_lio/include/common_lib.h

RUN f=${CATKIN_WS}/src/mw-r2live/r2live/src/fast_lio/feature_extract.cpp && \
    sed -i 's#((msg->points\[i\].tag & 0x30) == 0x10)#(((msg->points[i].tag \& 0x30) == 0x10) || ((msg->points[i].tag \& 0x30) == 0x00) /* LVIO benchmark: Mid-360 */)#' "$f" && \
    grep -q 'LVIO benchmark: Mid-360' "$f"


# ============================================================
# Build R2LIVE (catkin_make, as upstream), on top of ws_livox:
# its devel/setup.bash then also sources ws_livox and ROS.
#
# r2live's executables include its generated messages
# (r2live/Pose6D.h, States.h) without a CMake dependency on
# them, so the message headers are generated first.
#
# LVIO benchmark build flag (NOTES.md): SOPHUS_DISABLE_ENSURES,
# Sophus's own switch. The bundled Sophus checks are always on;
# SO3(const Matrix3d&) aborts when R*R^T deviates from I by more
# than 1e-10 (Frobenius). VINS's marginalization
# (estimator_optimization.cpp:263-302) builds SO3 from products
# of accumulated rotation matrices, which drift past that
# (measured 3e-11 per entry on reg-1), and r2live aborted a few
# seconds after the VIO started. No source change.
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/livox_build/ws_livox/devel/setup.bash && \
    catkin_make -DCMAKE_CXX_FLAGS=-DSOPHUS_DISABLE_ENSURES r2live_generate_messages_cpp && \
    catkin_make -DCMAKE_CXX_FLAGS=-DSOPHUS_DISABLE_ENSURES -j"$(nproc)"

# R2LIVE writes debug files (mat_pre.txt, mat_out.txt) to <package>/Log/
RUN mkdir -p ${CATKIN_WS}/src/mw-r2live/r2live/Log


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR /root/catkin_ws

CMD ["/bin/bash"]
