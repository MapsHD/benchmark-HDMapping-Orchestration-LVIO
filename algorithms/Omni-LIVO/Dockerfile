# Omni-LIVO (mwlasiuk/mw-Omni-LIVO) for the LVIO benchmark (see NOTES.md).
# Omni-LIVO extends FAST-LIVO2 to several cameras and has the same requirements (its README): Ubuntu 20.04,
# ROS Noetic, PCL, Eigen, OpenCV and Sophus a621ff. This Dockerfile follows ../Instant-LIVO/Dockerfile.
# Omni-LIVO bundles its own rpg_vikit, so vikit is not cloned separately. Unlike FAST-LIVO2 it builds against
# the livox_ros_driver package (CustomMsg), which is built here as in ../FAST-LIVO/Dockerfile.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t omni-livo_noetic .
#
# Run Omni-LIVO by hand (Log/result links to /lvio/out/result, see below, so create it first):
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data omni-livo_noetic
#   mkdir -p /lvio/out/result && roslaunch omni_livo mapping_NCD1.launch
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
# PCL
#
# PCL >= 1.8
# Ubuntu 20.04 provides PCL 1.10
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libpcl-dev \
        ros-noetic-pcl-ros \
        ros-noetic-pcl-conversions && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Eigen
#
# Eigen >= 3.3.4
# Ubuntu 20.04 provides Eigen 3.3.7
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libeigen3-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# OpenCV
#
# OpenCV >= 4.2
# Ubuntu 20.04 provides OpenCV 4.2.0 (Omni-LIVO's CMakeLists.txt
# points OpenCV_DIR at /usr/lib/x86_64-linux-gnu/cmake/opencv4)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libopencv-dev \
        python3-opencv \
        ros-noetic-cv-bridge \
        ros-noetic-image-transport && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS environment
# ============================================================

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc


# ============================================================
# rosdep
# ============================================================

RUN rosdep init || true
RUN rosdep update


# ============================================================
# Sophus
#
# Required version:
# commit a621ff
# ============================================================

WORKDIR /root

RUN git clone https://github.com/strasdat/Sophus.git && \
    cd Sophus && \
    git checkout a621ff


# ============================================================
# Sophus compatibility patch
#
# The a621ff version uses Eigen's real()/imag() accessors
# as assignable references. With the Eigen version supplied
# by Ubuntu 20.04 this does not compile.
#
# Change:
#
#     unit_complex_.real() = 1.;
#     unit_complex_.imag() = 0.;
#
# to:
#
#     unit_complex_.real(1.);
#     unit_complex_.imag(0.);
# ============================================================

WORKDIR /root/Sophus

RUN sed -i \
        's/unit_complex_\.real() = 1\./unit_complex_.real(1.)/' \
        sophus/so2.cpp && \
    sed -i \
        's/unit_complex_\.imag() = 0\./unit_complex_.imag(0.)/' \
        sophus/so2.cpp


# ============================================================
# Build Sophus
#
# Installed to /usr/local: Omni-LIVO's CMakeLists.txt links
# /usr/local/lib/libSophus.so.
# ============================================================

RUN mkdir build && \
    cd build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release && \
    make -j"$(nproc)" && \
    make install && \
    ldconfig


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
# Create catkin workspace
# ============================================================

RUN mkdir -p ${CATKIN_WS}/src

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin init && \
    catkin config --extend /opt/ros/${ROS_DISTRO} && \
    catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release


# ============================================================
# livox_ros_driver (Omni-LIVO's package.xml depends on it)
# ============================================================

WORKDIR ${CATKIN_WS}/src

RUN git clone https://github.com/Livox-SDK/livox_ros_driver.git


# ============================================================
# Clone mw-Omni-LIVO (pinned)
#
# The repository holds Omni-LIVO/ (package omni_livo) and its
# own copy of rpg_vikit/ (vikit_common, vikit_ros, vikit_py).
# ============================================================

ARG OMNI_LIVO_COMMIT=8c7a154ffca9f0a67e6bebfba31dd0863492947f
RUN git clone https://github.com/mwlasiuk/mw-Omni-LIVO.git && \
    cd mw-Omni-LIVO && \
    git checkout "$OMNI_LIVO_COMMIT"


# ============================================================
# Install ROS dependencies
# ============================================================

WORKDIR ${CATKIN_WS}

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    rosdep install \
        --from-paths src \
        --ignore-src \
        --rosdistro ${ROS_DISTRO} \
        -r -y


# ============================================================
# Build Omni-LIVO
#
# Output folders under Log/ (the code opens files there without
# creating them; PCD and Colmap are the paths LIVMapper.cpp uses).
# ============================================================

RUN mkdir -p ${CATKIN_WS}/src/mw-Omni-LIVO/Omni-LIVO/Log/{result,PCD,Colmap/sparse/0} && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make \
        -DCMAKE_BUILD_TYPE=Release && \
    test -x devel/lib/omni_livo/fastlivo_mapping


# ============================================================
# Native trajectory output into the run's output directory
#
# With evo/pose_output_en, Omni-LIVO writes its TUM trajectory to
# Log/result/<evo/seq_name>.txt under ROOT_DIR, the source directory
# fixed at compile time (as FAST-LIVO2). The repository commits an
# old Log/result/frame_pose.txt; the folder is replaced by a link to
# result/ in the output directory that common/docker_ros1_session.sh
# mounts at /lvio/out (run.sh creates it through LVIO_OUTPUT_SUBDIRS).
# ============================================================

RUN rm -rf ${CATKIN_WS}/src/mw-Omni-LIVO/Omni-LIVO/Log/result && \
    ln -s /lvio/out/result ${CATKIN_WS}/src/mw-Omni-LIVO/Omni-LIVO/Log/result


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo 'source "/opt/ros/noetic/setup.bash"' >> /root/.bashrc && \
    echo 'source "/root/catkin_ws/devel/setup.bash"' >> /root/.bashrc && \
    echo 'export LD_LIBRARY_PATH=/usr/local/lib/:$LD_LIBRARY_PATH' >> /root/.bashrc


# ============================================================
# Start in workspace
# ============================================================

WORKDIR /root/catkin_ws

CMD ["/bin/bash"]
