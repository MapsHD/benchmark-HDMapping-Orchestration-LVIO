# Helper image lvio-registration for Step 7: HDMapping's session_to_session_rigid_registration, the
# tool of the LIO benchmark's Step 7 (registration_step7/Dockerfile there), plus Python to write each
# run's HDMapping session.
#
# Built by register_maps.sh:
#   docker build --build-arg BUILD_JOBS=2 -t lvio-registration steps/7_register_maps
#
# Same base, packages, CMake and build target as the LIO benchmark. HDMapping is pinned to a commit
# (the LIO benchmark builds its default branch) whose registration app is identical to the current one.
# register_maps.py, the shared Python modules and the run results are mounted at run time, so editing
# the scripts needs no rebuild.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    git \
    wget \
    pkg-config \
    python3 \
    python3-venv \
    libproj-dev \
    libopencv-dev \
    libopencv-contrib-dev \
    libgl1-mesa-dev \
    libglu1-mesa-dev \
    mesa-common-dev \
    xorg-dev \
    libglut-dev \
    libwayland-dev \
    libxkbcommon-dev \
    liblz4-dev \
    && rm -rf /var/lib/apt/lists/*

RUN wget https://github.com/Kitware/CMake/releases/download/v4.0.0/cmake-4.0.0-linux-x86_64.sh && \
    chmod +x cmake-4.0.0-linux-x86_64.sh && \
    ./cmake-4.0.0-linux-x86_64.sh --prefix=/usr/local --skip-license && \
    rm cmake-4.0.0-linux-x86_64.sh

ARG BUILD_JOBS=2
# 2026-11-05 "Console tools: default to 10 s chunks"; relative session paths are resolved.
ARG HDMAPPING_REF=b27187c771f03afb5be5ddc1dc11ac87a72a3d3a

WORKDIR /workspace

# Avoid HTTP/2 authentication errors when fetching public submodules in Docker.
RUN git config --global http.version HTTP/1.1 && \
    git clone https://github.com/MapsHD/HDMapping.git && \
    cd HDMapping && \
    git checkout "$HDMAPPING_REF" && \
    git submodule update --init --recursive

WORKDIR /workspace/HDMapping

RUN mkdir -p build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo && \
    cmake --build . --target session_to_session_rigid_registration -j"$BUILD_JOBS" && \
    test -x bin/session_to_session_rigid_registration && \
    git -C .. rev-parse HEAD > /workspace/hdmapping_commit.txt

# Session writer (LAZ through laspy + lazrs, as the LIO benchmark's PIN-SLAM converter) and the shared
# lvio_py modules (numpy, PyYAML; versions of the lvio-eval image).
RUN python3 -m venv /opt/venv && \
    /opt/venv/bin/pip install --no-cache-dir \
        numpy==2.5.4 \
        PyYAML==6.0.2 \
        laspy==2.7.0 \
        lazrs==0.8.2 && \
    /opt/venv/bin/pip freeze > /pip-freeze.txt

ENV PATH="/opt/venv/bin:/workspace/HDMapping/build/bin:${PATH}" \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1

WORKDIR /app
CMD ["python3", "/app/register_maps.py", "--help"]
