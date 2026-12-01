# SE(3)-LIVOM (mwlasiuk/mw-se3-livom-comfort) for the LVIO benchmark (see NOTES.md).
#
# Base and dependencies follow the repo's own docker/Dockerfile (ros:noetic-perception, GTSAM 4.1,
# Sophus a621ff2, pip packages). Differences:
#   - the repo is cloned at a pinned commit and its Python binding (se3_lio) is built into the image
#     (upstream builds it at run time into the mounted repo);
#   - rviz, for the benchmark's default RViz view;
#   - the catkin package se3_livom_lvio (lvio/): the runner that reads the benchmark's common bag.
#     SE(3)-LIVOM has no ROS node, so roslaunch starts this runner (config/se3_livom.launch).
#
# Build (the benchmark builds it with steps/2_build_images/build_images.sh):
#   docker build -t se3-livom_noetic .

FROM ros:noetic-perception

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=noetic \
    DISABLE_ROS1_EOL_WARNINGS=1
ENV CATKIN_WS=/root/catkin_ws

SHELL ["/bin/bash", "-c"]


# ============================================================
# Build tools and libraries (as upstream) + rviz
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        build-essential git cmake ninja-build \
        python3-pip python3-dev \
        libeigen3-dev libboost-all-dev libomp-dev \
        ros-noetic-rviz && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# GTSAM 4.1 (pose graph of the online backend), as upstream
# ============================================================

RUN apt-get update && \
    apt-get install -y --no-install-recommends software-properties-common && \
    add-apt-repository -y ppa:borglab/gtsam-release-4.1 && \
    apt-get update && \
    apt-get install -y --no-install-recommends libgtsam-dev libgtsam-unstable-dev && \
    rm -rf /var/lib/apt/lists/*


# ============================================================
# Sophus non-templated (a621ff2), as upstream
#
# so2.cpp fails with an lvalue error on recent Eigen, so it is patched. This version's
# make install does not install headers or SophusConfig.cmake, so source and build dirs
# stay under /opt and only the config is registered.
# ============================================================

RUN git clone https://github.com/strasdat/Sophus.git /opt/Sophus && \
    cd /opt/Sophus && \
    git checkout a621ff2e56c56c839a6c40418d42c3c254424b5c && \
    sed -i 's/unit_complex_.real() = 1.;/unit_complex_.real(1.);/; s/unit_complex_.imag() = 0.;/unit_complex_.imag(0.);/' sophus/so2.cpp && \
    mkdir build && cd build && \
    cmake .. && \
    make -j"$(nproc)" && \
    make install && \
    mkdir -p /usr/local/lib/cmake/Sophus && \
    cp SophusConfig.cmake /usr/local/lib/cmake/Sophus/ && \
    ldconfig


# ============================================================
# Python build tools and runtime packages, as upstream
# ============================================================

RUN pip3 install --no-cache-dir "pip>=21.3,<25" && \
    pip3 install --no-cache-dir scikit-build-core pybind11 ninja "cmake<4" \
        numpy "pydantic>=2" pyyaml tqdm "rosbags>=0.9" evo


# ============================================================
# Clone mw-se3-livom-comfort (pinned) and build the se3_lio binding
# ============================================================

ARG SE3LIVOM_REPO=https://github.com/mwlasiuk/mw-se3-livom-comfort.git
ARG SE3LIVOM_COMMIT=d5ce356249df1ca7575b5f6d49ae1568a167ed42

RUN git clone "$SE3LIVOM_REPO" /root/mw-se3-livom-comfort && \
    cd /root/mw-se3-livom-comfort && \
    git checkout "$SE3LIVOM_COMMIT"

RUN pip3 install --no-cache-dir --no-build-isolation /root/mw-se3-livom-comfort/src/se3-lio/python && \
    cd / && python3 -c "import se3_lio.pybind.se3_lio_pybind, se3_lio.datasets.comfort_offline; print('se3_lio binding OK')"


# ============================================================
# LVIO benchmark runner (catkin package se3_livom_lvio, see NOTES.md)
# ============================================================

RUN mkdir -p ${CATKIN_WS}/src
COPY lvio ${CATKIN_WS}/src/se3_livom_lvio
RUN chmod +x ${CATKIN_WS}/src/se3_livom_lvio/scripts/*.py && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    cd ${CATKIN_WS} && \
    catkin_make


# ============================================================
# Automatically source ROS + workspace
# ============================================================

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc

WORKDIR /root/catkin_ws

CMD ["/bin/bash"]
