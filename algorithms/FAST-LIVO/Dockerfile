# FAST-LIVO (v1, mwlasiuk/mw-FAST-LIVO) for the LVIO benchmark (see NOTES.md).
# The repo has no Dockerfile: this one follows ../FAST-LIVO2/Dockerfile (same Sophus, ROS Noetic) with the
# dependencies of FAST-LIVO's README: uzh-rpg/rpg_vikit (not FAST-LIVO2's fork) and livox_ros_driver.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t fast-livo_noetic .
#
# Run FAST-LIVO by hand:
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data fast-livo_noetic
#   roslaunch fast_livo mapping_avia.launch
#   rosbag play /root/data/DATASET.bag

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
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
        python3-pip \
        python3-dev \
        wget \
        unzip \
        pkg-config \
        libatlas-base-dev \
        libgoogle-glog-dev \
        libgflags-dev \
        libboost-all-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Python tools
# ============================================================

# empy pinned: empy 4.x (PyPI default) would shadow apt's 3.3.4 and
# breaks catkin's template expansion (no em.RAW_OPT).
RUN pip3 install --no-cache-dir \
        catkin-tools \
        empy==3.3.4


# ============================================================
# ROS Noetic repository
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
    | apt-key add -

RUN echo "deb http://packages.ros.org/ros/ubuntu focal main" \
    > /etc/apt/sources.list.d/ros.list


# ============================================================
# ROS Noetic + development tools
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-noetic-desktop-full \
        python3-rosdep \
        python3-rosinstall \
        python3-rosinstall-generator \
        python3-wstool && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# PCL (>= 1.6; Ubuntu 20.04: 1.10), Eigen (>= 3.3.4; 3.3.7),
# OpenCV (>= 3.2; 4.2.0)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libpcl-dev \
        ros-noetic-pcl-ros \
        ros-noetic-pcl-conversions \
        libeigen3-dev \
        libopencv-dev \
        python3-opencv \
        ros-noetic-cv-bridge \
        ros-noetic-image-transport \
        ros-noetic-topic-tools && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS environment, rosdep
# ============================================================

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc

RUN rosdep init || true
RUN rosdep update


# ============================================================
# Sophus a621ff (non-templated, FAST-LIVO README), with the
# Eigen 3.3.7 compatibility patch of ../FAST-LIVO2/Dockerfile:
#     unit_complex_.real() = 1.;  ->  unit_complex_.real(1.);
#     unit_complex_.imag() = 0.;  ->  unit_complex_.imag(0.);
# ============================================================

WORKDIR /root

RUN git clone https://github.com/strasdat/Sophus.git && \
    cd Sophus && \
    git checkout a621ff && \
    sed -i 's/unit_complex_\.real() = 1\./unit_complex_.real(1.)/' sophus/so2.cpp && \
    sed -i 's/unit_complex_\.imag() = 0\./unit_complex_.imag(0.)/' sophus/so2.cpp && \
    mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && \
    make -j"$(nproc)" && \
    make install && \
    ldconfig


# ============================================================
# Livox SDK (needed by livox_ros_driver)
# ============================================================

RUN git clone https://github.com/Livox-SDK/Livox-SDK.git && \
    cd Livox-SDK/build && \
    cmake .. && \
    make -j"$(nproc)" && \
    make install


# ============================================================
# Catkin workspace: livox_ros_driver, rpg_vikit, mw-FAST-LIVO
# ============================================================

RUN mkdir -p ${CATKIN_WS}/src

WORKDIR ${CATKIN_WS}/src

RUN git clone https://github.com/Livox-SDK/livox_ros_driver.git

# uzh-rpg/rpg_vikit, as FAST-LIVO's README (FAST-LIVO2 uses a fork). OpenCV 4 removed the C
# constants it still uses; their C++ names are identical in value.
RUN git clone https://github.com/uzh-rpg/rpg_vikit.git && \
    cd rpg_vikit/vikit_common/src && \
    sed -i 's/CV_INTER_LINEAR/cv::INTER_LINEAR/' pinhole_camera.cpp && \
    sed -i 's/CV_WINDOW_AUTOSIZE/cv::WINDOW_AUTOSIZE/' img_align.cpp && \
    sed -i 's/CV_RANSAC/cv::RANSAC/' homography.cpp && \
    ! grep -n 'CV_INTER_LINEAR\|CV_WINDOW_AUTOSIZE\|CV_RANSAC' pinhole_camera.cpp img_align.cpp homography.cpp

ARG FAST_LIVO_COMMIT=f7e1af5b10c89ba38c5e2c5e4d458195c58eba6b
RUN git clone https://github.com/mwlasiuk/mw-FAST-LIVO.git && \
    cd mw-FAST-LIVO && \
    git checkout "$FAST_LIVO_COMMIT"


# ============================================================
# LVIO benchmark patch (lvio/patch_fast_livo.py, see NOTES.md):
# the TUM output (pose_output_en) writes the IMU pose at the
# scan end instead of the camera pose at the scan start.
# ============================================================

COPY lvio/patch_fast_livo.py /tmp/patch_fast_livo.py
RUN python3 /tmp/patch_fast_livo.py ${CATKIN_WS}/src/mw-FAST-LIVO && \
    grep -q 'trajectory_imu.txt' ${CATKIN_WS}/src/mw-FAST-LIVO/src/laserMapping.cpp && \
    grep -q '<< lidar_end_time << " "' ${CATKIN_WS}/src/mw-FAST-LIVO/src/laserMapping.cpp


# ============================================================
# ROS dependencies and build
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    rosdep install \
        --from-paths src \
        --ignore-src \
        --rosdistro ${ROS_DISTRO} \
        -r -y

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release


# ============================================================
# Output files into the run's output directory
#
# FAST-LIVO writes its TUM trajectory and debug logs to Log/ under
# ROOT_DIR, the source directory fixed at compile time. Link Log/ to
# result/ in the output directory that common/docker_ros1_session.sh
# mounts at /lvio/out (run.sh creates it through LVIO_OUTPUT_SUBDIRS).
# ============================================================

RUN rm -rf ${CATKIN_WS}/src/mw-FAST-LIVO/Log && \
    ln -s /lvio/out/result ${CATKIN_WS}/src/mw-FAST-LIVO/Log


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo 'source "/opt/ros/noetic/setup.bash"' >> /root/.bashrc && \
    echo 'source "/root/catkin_ws/devel/setup.bash"' >> /root/.bashrc && \
    echo 'export LD_LIBRARY_PATH=/usr/local/lib/:$LD_LIBRARY_PATH' >> /root/.bashrc

WORKDIR /root/catkin_ws

CMD ["/bin/bash"]
