# For clean, no cache environment:
# docker system prune -a && sudo docker-clean --all
#
# Build docker image
# docker build --no-cache -t clic_melodic .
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
#     clic_melodic
#
# Run CLIC (it reads the bag itself; set bag_path in the yaml):
# docker terminal : roslaunch clic odometry.launch config_path:=/config/ct_odometry_ntu.yaml
#
# Follows upstream README (ROS Melodic, Ceres 1.14, OpenCV, yaml-cpp, livox_ros_driver,
# catkin_make). Upstream ships no Dockerfile; the dependency recipe is the one of
# r2live_melodic (Ceres 1.14.0, Livox-SDK v2.3.0, livox_ros_driver v2.6.0). See NOTES.md.

FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=melodic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_clic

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
        libsuitesparse-dev \
        libgoogle-glog-dev \
        libgflags-dev \
        libyaml-cpp-dev \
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
# ROS Melodic (desktop-full: RViz, PCL, OpenCV, cv_bridge;
# python rosbag + cv2 + numpy for the LVIO input converter)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-melodic-desktop-full \
        ros-melodic-cv-bridge \
        ros-melodic-tf \
        ros-melodic-eigen-conversions \
        ros-melodic-image-transport \
        ros-melodic-pcl-conversions \
        ros-melodic-pcl-ros \
        python-catkin-tools && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS environment
# ============================================================

RUN echo "source /opt/ros/melodic/setup.bash" >> /root/.bashrc


# ============================================================
# Ceres Solver 1.14.0 (README: "Ceres 1.14")
# ============================================================

WORKDIR /opt/ceres_build

RUN wget -O ceres.zip https://github.com/ceres-solver/ceres-solver/archive/1.14.0.zip && \
    unzip -q ceres.zip && \
    cd ceres-solver-1.14.0 && mkdir ceres-bin && cd ceres-bin && \
    cmake .. -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF && \
    make install -j"$(nproc)"


# ============================================================
# Livox-SDK v2.3.0 (needed by livox_ros_driver)
# ============================================================

WORKDIR /opt/livox_build

RUN wget -O livox.zip https://github.com/Livox-SDK/Livox-SDK/archive/refs/tags/v2.3.0.zip && \
    unzip -q livox.zip && \
    cd Livox-SDK-2.3.0/build && \
    cmake .. && \
    make -j"$(nproc)" && \
    make install


# ============================================================
# Catkin workspace with livox_ros_driver (README: cloned next
# to clic in the same workspace), pinned to v2.6.0
# ============================================================

WORKDIR ${CATKIN_WS}/src

RUN wget -O /tmp/livox_ros_driver.zip https://github.com/Livox-SDK/livox_ros_driver/archive/refs/tags/v2.6.0.zip && \
    unzip -q /tmp/livox_ros_driver.zip -d ${CATKIN_WS}/src && \
    rm /tmp/livox_ros_driver.zip


# ============================================================
# Clone mw-clic (pinned)
# ============================================================

ARG CLIC_COMMIT=ae5ce9de3d8751b4ca18c82ee7bf3c8c99c439f6
RUN git clone https://github.com/mwlasiuk/mw-clic.git clic && \
    cd clic && \
    git checkout "$CLIC_COMMIT"


# ============================================================
# LVIO benchmark patches (see NOTES.md)
#
# 1. Trajectory::ToTUMTxt (src/spline/trajectory.cpp) adds the
#    NTU-VIRAL Leica prism lever arm to every saved position;
#    its own comment says "uncomment this line for VIRAL
#    dataset". It is left enabled upstream, so every position
#    of the TUM file would be off by ~0.40 m (body frame).
#    Commented out: the file then holds the IMU pose.
# 2. Livox Mid-360 tags: the Livox front end keeps only points
#    with tag & 0x30 == 0x10 (Avia "return 1"), in two places.
#    Mid-360 points (BUNKER) mostly carry 0x00, so accept both,
#    as in Coco-LIC and r2live. The Ouster path (COCO) is not
#    affected.
# 3. NextMsgs::CheckData (src/estimator/msg_manager.h:81-83), a
#    debug check that only prints, calls GetCloudMaxTime on the
#    surf, corner and raw clouds of the next 120 ms segment. That
#    asserts on an empty cloud, and the asserts are on in Release
#    (CMakeLists sets CMAKE_CXX_FLAGS_RELEASE without -DNDEBUG).
#    A segment can end with a thin slice of a scan with no surf
#    points: reg-1 aborted at 118 s (gdb: CheckData, surf cloud).
#    An empty cloud now counts as "max time = the segment's", so
#    nothing is printed; the clouds themselves are not changed.
# ============================================================

RUN f=${CATKIN_WS}/src/clic/src/spline/trajectory.cpp && \
    sed -i 's|^\(\s*\)p = (q.toRotationMatrix() \* Eigen::Vector3d(-0.293656, -0.012288, -0.273095) + p).eval();|\1// LVIO benchmark: NTU-VIRAL prism lever arm off: p = (q.toRotationMatrix() * Eigen::Vector3d(-0.293656, -0.012288, -0.273095) + p).eval();|' "$f" && \
    grep -q 'LVIO benchmark: NTU-VIRAL prism lever arm off' "$f" && \
    ! grep -q '^\s*p = (q.toRotationMatrix() \* Eigen::Vector3d(-0.293656' "$f"

RUN f=${CATKIN_WS}/src/clic/src/lidar_odometry/livox_feature_extraction.cpp && \
    sed -i 's|((lidar_msg->points\[i\].tag & 0x30) == 0x10) &&|(((lidar_msg->points[i].tag \& 0x30) == 0x10) \|\| ((lidar_msg->points[i].tag \& 0x30) == 0x00)) \&\& /* LVIO benchmark: Mid-360 */|' "$f" && \
    [ "$(grep -c 'LVIO benchmark: Mid-360' "$f")" = 2 ]

RUN f=${CATKIN_WS}/src/clic/src/estimator/msg_manager.h && \
    sed -i 's|max_time\[\([012]\)\] = pcl::GetCloudMaxTime(\(lidar_[a-z]*_cloud\));|max_time[\1] = \2->empty() ? lidar_max_timestamp /* LVIO benchmark: empty cloud */ : pcl::GetCloudMaxTime(\2);|' "$f" && \
    [ "$(grep -c 'LVIO benchmark: empty cloud' "$f")" = 3 ]


# ============================================================
# flann lz4 workaround (as r2live_melodic / upstream r2live's
# Dockerfile): flann's bundled lz4 headers clash with the system
# lz4 used by rosbag ("conflicting declaration LZ4_stream_t" in
# recovery_vlp16_timestamp.cpp, first build). No source change.
# ============================================================

RUN mv /usr/include/flann/ext/lz4.h /usr/include/flann/ext/lz4.h.bak && \
    mv /usr/include/flann/ext/lz4hc.h /usr/include/flann/ext/lz4hc.h.bak && \
    ln -s /usr/include/lz4.h /usr/include/flann/ext/lz4.h && \
    ln -s /usr/include/lz4hc.h /usr/include/flann/ext/lz4hc.h


# ============================================================
# Build (catkin_make, as the README)
#
# clic's executables include its own generated messages
# (clic/feature_cloud.h) and livox_ros_driver/CustomMsg.h
# without a CMake dependency on them, so the message headers
# are generated first (as for r2live). No source change.
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release clic_generate_messages_cpp livox_ros_driver_generate_messages_cpp && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"


# ============================================================
# LVIO benchmark input adapter (NOTES.md): the launch-prefix
# of odometry_node. It writes a temporary bag with the topics
# CLIC reads (images decompressed; Livox IMU g -> m/s^2), then
# runs the node on it.
# ============================================================

COPY lvio/clic_input_bag.py lvio/clic_offline.sh /opt/lvio/
RUN chmod +x /opt/lvio/clic_offline.sh


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source ${CATKIN_WS}/devel/setup.bash" >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR ${CATKIN_WS}

CMD ["/bin/bash"]
