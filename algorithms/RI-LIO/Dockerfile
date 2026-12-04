# RI-LIO (mwlasiuk/mw-RI-LIO) for the LVIO benchmark (see NOTES.md).
# The repo has no Dockerfile. This one installs the README prerequisites (ROS Noetic, Eigen >= 3.4.0,
# PCL, OpenCV) on ros:noetic-ros-base, plus jsoncpp (used by the code) and RViz.
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t ri-lio_noetic .
#
# Run RI-LIO by hand (Log/ links to /lvio/out/result, see below, so create it first):
#   docker run -it --rm --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#       -v PATH_TO_DIRECTORY_CONTAINING_DATASET_BAGS:/root/data ri-lio_noetic
#   mkdir -p /lvio/out/result && roslaunch rilio mapping_ouster128.launch
#   rosbag play /root/data/DATASET.bag

FROM ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
# Silences the ROS 1 end-of-life notice printed by RViz and other ROS tools.
ENV DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws

SHELL ["/bin/bash", "-c"]

# ============================================================
# Packages: PCL (>= 1.8; 1.10), OpenCV (>= 3.2; 4.2), the ROS
# packages of package.xml / CMakeLists.txt, jsoncpp (read by
# preprocess.cpp), RViz, numpy (input adapter)
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        git \
        cmake \
        build-essential \
        libpcl-dev \
        libopencv-dev \
        libjsoncpp-dev \
        ros-noetic-pcl-ros \
        ros-noetic-cv-bridge \
        ros-noetic-image-transport \
        ros-noetic-eigen-conversions \
        ros-noetic-tf \
        ros-noetic-rviz \
        python3-numpy && \
    rm -rf /var/lib/apt/lists/*

# ============================================================
# Eigen 3.4.0 (README: "EIGEN >= 3.4.0"; Ubuntu 20.04 has 3.3.7)
#
# Header-only. Installed over the system headers (prefix /usr):
# RI-LIO gets Eigen through -isystem /usr/include/eigen3 (catkin /
# PCL), so a copy elsewhere would not reliably be the one used.
# This way RI-LIO, PCL and ROS headers all see the same version.
# ============================================================

ARG EIGEN_VERSION=3.4.0
RUN git clone --depth 1 --branch ${EIGEN_VERSION} https://gitlab.com/libeigen/eigen.git /tmp/eigen && \
    cmake -S /tmp/eigen -B /tmp/eigen/build -DCMAKE_INSTALL_PREFIX=/usr -DBUILD_TESTING=OFF > /dev/null && \
    cmake --install /tmp/eigen/build > /dev/null && \
    rm -rf /tmp/eigen && \
    grep -q '#define EIGEN_WORLD_VERSION 3' /usr/include/eigen3/Eigen/src/Core/util/Macros.h && \
    grep -q '#define EIGEN_MAJOR_VERSION 4' /usr/include/eigen3/Eigen/src/Core/util/Macros.h

# ============================================================
# Clone mw-RI-LIO (pinned) with its ikd-Tree submodule
# ============================================================

ARG RI_LIO_COMMIT=8473df6dd20cbc437c869d63512b16ced9aad516
RUN mkdir -p ${CATKIN_WS}/src && \
    cd ${CATKIN_WS}/src && \
    git clone https://github.com/mwlasiuk/mw-RI-LIO.git && \
    cd mw-RI-LIO && \
    git checkout "$RI_LIO_COMMIT" && \
    git submodule update --init --recursive && \
    git submodule status

# ============================================================
# LVIO benchmark fix: the offline calibration tool only
#
# CorrectProjection unwraps an azimuth bias only when it is beyond
# +-floor(W/1000)*1000 = +-1000 px. The Newer College Ouster's
# offset is ~31 px, so a sample across the image seam gives -993
# and is averaged in as is (rings: -16..31 px instead of ~31).
# Unwrap at +-W/2. The odometry (rilio_mapping) is not changed.
# ============================================================

RUN cd ${CATKIN_WS}/src/mw-RI-LIO/src && \
    sed -i 's#floor(width / 1000) \* 1000#(width / 2)#g' CorrectProjection.cpp && \
    test "$(grep -c '(width / 2)' CorrectProjection.cpp)" = 2 && \
    ! grep -q 'floor(width / 1000)' CorrectProjection.cpp

# ============================================================
# Build
#
# CMakeLists.txt does not link jsoncpp, which preprocess.cpp and
# CorrectProjection.cpp use (undefined reference to Json::Value).
# CMAKE_CXX_STANDARD_LIBRARIES appends it to every link line.
# ============================================================

WORKDIR ${CATKIN_WS}
RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    catkin_make -DCMAKE_CXX_STANDARD_LIBRARIES=-ljsoncpp && \
    test -x devel/lib/rilio/rilio_mapping && \
    test -x devel/lib/rilio/CorrectProjection

# ============================================================
# LVIO benchmark input adapter (lvio/, see NOTES.md):
# Newer College's 16-bit reflectivity -> 8 bit. Next to the
# package, so roslaunch finds it as pkg="rilio".
# ============================================================

COPY lvio/lvio_ouster_reflectivity8.py ${CATKIN_WS}/src/mw-RI-LIO/lvio/
RUN chmod +x ${CATKIN_WS}/src/mw-RI-LIO/lvio/lvio_ouster_reflectivity8.py

# ============================================================
# Output files into the run's output directory
#
# RI-LIO writes its logs (pos_log.txt, rilio_time_log.csv, ...) to
# Log/ under ROOT_DIR, the source directory fixed at compile time,
# and crashes if Log/ does not exist (fopen without a check). Link
# Log/ to result/ in the output directory that
# common/docker_ros1_session.sh mounts at /lvio/out (run.sh creates
# it through LVIO_OUTPUT_SUBDIRS).
# ============================================================

RUN rm -rf ${CATKIN_WS}/src/mw-RI-LIO/Log && \
    ln -s /lvio/out/result ${CATKIN_WS}/src/mw-RI-LIO/Log

# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo 'source "/opt/ros/noetic/setup.bash"' >> /root/.bashrc && \
    echo 'source "/root/catkin_ws/devel/setup.bash"' >> /root/.bashrc

WORKDIR /root/catkin_ws

CMD ["/bin/bash"]
