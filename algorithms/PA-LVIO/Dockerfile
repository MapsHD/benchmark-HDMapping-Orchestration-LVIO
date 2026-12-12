# PA-LVIO (mwlasiuk/mw-PA-LVIO) for the LVIO benchmark (see NOTES.md).
# Follows the fork's own docker/Dockerfile (Ubuntu 20.04, ROS Noetic, and the library tarballs vendored in the
# fork under docker/libraries/: Livox-SDK 2.3.0, abseil-cpp 20260107.1, oneTBB 2023.1.0, Ceres 2.2.0,
# OpenCV 4.12.0 + contrib with CUDA), with these differences:
#   - base nvidia/cuda:12.8.1-devel-ubuntu20.04 instead of nvidia/cudagl:11.4.2-devel-ubuntu20.04: PA-LVIO's
#     visual front end runs only on the GPU (cv::cuda), and CUDA 11.4 cannot build code for the benchmark
#     machine's RTX 5070 Ti (compute capability 12.0, which needs CUDA >= 12.8);
#   - OpenCV is built for OPENCV_CUDA_ARCH_BIN only (default 12.0, the benchmark GPU);
#   - no mainland-China apt/pip mirrors, no extra user, no zsh;
#   - RViz added (for the benchmark's default LVIO_RVIZ=1);
#   - the benchmark's IMU relay script (lvio/, BUNKER only).
# The runtime needs the NVIDIA GPU: run.sh sets LVIO_GPU=1 (docker run --gpus all).
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t pa-lvio_noetic .
#   docker build --build-arg OPENCV_CUDA_ARCH_BIN=8.6 -t pa-lvio_noetic .   # for another GPU
#
# Run PA-LVIO by hand (README section 4: it reads the bag itself, without RViz):
#   docker run -it --rm --gpus all -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data pa-lvio_noetic
#   roslaunch pa_lvio lvio_play.launch configfile:=/root/workspace/src/PA-LVIO/config/lvio_r3live.yaml \
#       bagfile:=/root/data/SEQUENCE_NAME.bag      (set outputpath in the yaml first)

FROM nvidia/cuda:12.8.1-devel-ubuntu20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV PA_LVIO_SRC=/root/workspace/src/PA-LVIO
ENV LIBS=/root/workspace/src/PA-LVIO/docker/libraries

SHELL ["/bin/bash", "-c"]


# ============================================================
# Basic Ubuntu packages (the fork's Dockerfile: cmake, gcc,
# g++, build-essential, git; timezone UTC)
#
# python-is-python3: the IMU relay script (lvio/, BUNKER only)
# starts with "#!/usr/bin/env python", and Noetic ships only
# python3.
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
        gcc \
        g++ \
        python3 \
        python3-pip \
        python-is-python3 \
        pkg-config && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# ROS Noetic (the fork's Dockerfile: ros-core, ros-base,
# catkin, perception for PCL, rosdep, catkin-tools)
# ============================================================

RUN curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - && \
    echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros.list

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3-rosdep \
        python3-rosinstall \
        ros-noetic-ros-core \
        ros-noetic-ros-base \
        ros-noetic-catkin \
        ros-noetic-perception \
        python3-catkin-tools \
        libyaml-cpp-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# PA-LVIO source (pinned). Cloned first: the libraries below
# are built from the tarballs in its docker/libraries/.
# ============================================================

ARG PA_LVIO_COMMIT=5746618b31748b0e62d8d6fabd6cf2fe91601c93
RUN mkdir -p /root/workspace/src && \
    git clone https://github.com/mwlasiuk/mw-PA-LVIO.git ${PA_LVIO_SRC} && \
    cd ${PA_LVIO_SRC} && \
    git checkout "$PA_LVIO_COMMIT"


# ============================================================
# Libraries, as the fork's Dockerfile (same tarballs, same
# cmake options; make -j$(nproc) instead of -j15)
# ============================================================

WORKDIR /root

# Livox SDK 2.3.0
RUN tar -xf ${LIBS}/Livox-SDK-2.3.0.tar.gz && \
    cd Livox-SDK-2.3.0/build && \
    cmake -DCMAKE_BUILD_TYPE=Release .. && \
    make install -j"$(nproc)" && \
    rm -rf /root/Livox-SDK-2.3.0

# abseil-cpp 20260107.1
RUN tar -xf ${LIBS}/abseil-cpp-20260107.1.tar.gz && \
    cd abseil-cpp-20260107.1 && mkdir build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-fPIC" -DCMAKE_CXX_STANDARD=17 .. && \
    make install -j"$(nproc)" && \
    rm -rf /root/abseil-cpp-20260107.1

# oneTBB 2023.1.0
RUN tar -xf ${LIBS}/oneTBB-2023.1.0.tar.gz && \
    cd oneTBB-2023.1.0 && mkdir build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release -DTBB_TEST=false .. && \
    make install -j"$(nproc)" && \
    rm -rf /root/oneTBB-2023.1.0

# Ceres Solver 2.2.0
RUN apt-get update && \
    apt-get install -y --no-install-recommends libatlas-base-dev libeigen3-dev libsuitesparse-dev libgoogle-glog-dev && \
    rm -rf /var/lib/apt/lists/* && \
    tar -xf ${LIBS}/ceres-solver-2.2.0.tar.gz && \
    cd ceres-solver-2.2.0 && mkdir build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=true -DBUILD_TESTING=false -DBUILD_EXAMPLES=false .. && \
    make install -j"$(nproc)" && \
    rm -rf /root/ceres-solver-2.2.0

# OpenCV 4.12.0 + contrib with CUDA (the fork's options, plus CUDA_ARCH_BIN / CUDA_ARCH_PTX)
ARG OPENCV_CUDA_ARCH_BIN=12.0
RUN tar -xf ${LIBS}/opencv-4.12.0.tar.gz && \
    tar -xf ${LIBS}/opencv_contrib-4.12.0.tar.gz && \
    cd opencv-4.12.0 && mkdir build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release -DOPENCV_EXTRA_MODULES_PATH=/root/opencv_contrib-4.12.0/modules \
        -DWITH_CUDA=true -DWITH_TBB=true -DBUILD_opencv_python2=false -DBUILD_opencv_python3=false -DBUILD_JAVA=false \
        -DBUILD_opencv_dnn=false -DOPENCV_DNN_CUDA=false -DBUILD_PERF_TESTS=false -DBUILD_TESTS=false \
        -DBUILD_EXAMPLES=false -DBUILD_opencv_sfm=false -DBUILD_opencv_xfeatures2d=false -DBUILD_opencv_xphoto=false \
        -DBUILD_opencv_objdetect=false -DBUILD_opencv_cudaobjdetect=false -DBUILD_opencv_stitching=false \
        -DWITH_QT=true -DWITH_NVCUVID=OFF -DWITH_NVCUVENC=OFF \
        -DCUDA_ARCH_BIN="${OPENCV_CUDA_ARCH_BIN}" -DCUDA_ARCH_PTX="" .. && \
    make install -j"$(nproc)" && \
    ldconfig && \
    rm -rf /root/opencv-4.12.0 /root/opencv_contrib-4.12.0


# ============================================================
# livox_ros_driver in its own workspace (~/catkin_ws), as the
# fork's Dockerfile; PA-LVIO's workspace overlays it.
# ============================================================

RUN mkdir -p /root/catkin_ws/src && \
    cd /root/catkin_ws/src && \
    git clone https://github.com/Livox-SDK/livox_ros_driver.git && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    cd /root/catkin_ws && \
    catkin_make -DCMAKE_BUILD_TYPE=Release


# ============================================================
# PA-LVIO (README section 2.2: catkin_make Release in
# ~/workspace). OpenCV_DIR points at the CUDA build, not the
# apt OpenCV 4.2 that ros-noetic-perception installs.
# ============================================================

WORKDIR /root/workspace

RUN source /root/catkin_ws/devel/setup.bash && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=/usr/local/lib/cmake/opencv4 -j"$(nproc)" && \
    test -x devel/lib/pa_lvio/pa_lvio_ros


# ============================================================
# LVIO benchmark additions (see NOTES.md)
#
# - RViz (not in the fork's image), installed after OpenCV so
#   that OpenCV is configured as in the fork's image.
# - IMU relay used on BUNKER: rotates the Livox IMU into
#   PA-LVIO's front-right-down frame and converts g to m/s^2
#   (our LVI-SAM's adapter, as lviorf / SR-LIVO). Placed in the
#   pa_lvio package so roslaunch can start it.
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends ros-noetic-rviz && \
    rm -rf /var/lib/apt/lists/*

COPY lvio/lvio_imu_virtual_frame.py ${PA_LVIO_SRC}/scripts/lvio_imu_virtual_frame.py
RUN chmod +x ${PA_LVIO_SRC}/scripts/lvio_imu_virtual_frame.py


# ============================================================
# Automatically source ROS + workspaces
# ============================================================

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "source /root/workspace/devel/setup.bash" >> /root/.bashrc

WORKDIR /root/workspace

CMD ["/bin/bash"]
