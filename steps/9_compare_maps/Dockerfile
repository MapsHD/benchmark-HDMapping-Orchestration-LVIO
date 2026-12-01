# Helper image lvio-compare for Step 9: cloud_visual_compare, the renderer of the LIO benchmark's Step 9
# (point_cloud_compare_step9/Dockerfile there, copied; the renderer is pinned to a commit of the same
# branch instead of the branch itself, and the scripts are mounted at run time).
# https://github.com/MapsHD/HDMapping-benchmark-pointcloud-visual-inspection.git
#
# Built by compare_maps.sh:
#   docker build --build-arg BUILD_JOBS=2 -t lvio-compare steps/9_compare_maps

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

# OpenCL drivers: PoCL (CPU), Intel compute runtime (Intel GPUs) and Mesa Rusticl
# (AMD GPUs). NVIDIA's driver library is mounted by the NVIDIA container runtime.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    git \
    pocl-opencl-icd \
    intel-opencl-icd \
    mesa-opencl-icd \
    && rm -rf /var/lib/apt/lists/*

# The NVIDIA container runtime mounts libnvidia-opencl.so.1 but does not reliably
# add its ICD entry; without it the loader never sees the NVIDIA GPU.
# /etc/OpenCL/select/<mode> holds the drivers the OpenCL loader may use for each
# compare_maps.sh --opencl mode (selected through OCL_ICD_VENDORS). Mesa's
# legacy Clover driver (mesa.icd) is never selected. A missing optional driver
# leaves its mode empty, which compare_maps.sh reports; PoCL is required.
RUN mkdir -p /etc/OpenCL/vendors && \
    echo "libnvidia-opencl.so.1" > /etc/OpenCL/vendors/nvidia.icd && \
    select_icds() { \
        dir="/etc/OpenCL/select/$1"; shift; mkdir -p "$dir"; \
        for icd in "$@"; do \
            if [ -f "/etc/OpenCL/vendors/$icd" ]; then cp "/etc/OpenCL/vendors/$icd" "$dir/"; fi; \
        done; \
    } && \
    select_icds auto nvidia.icd intel.icd rusticl.icd pocl.icd && \
    select_icds nvidia nvidia.icd && \
    select_icds intel intel.icd && \
    select_icds amd rusticl.icd && \
    select_icds cpu pocl.icd && \
    test -f /etc/OpenCL/select/cpu/pocl.icd

ARG BUILD_JOBS=2
# Head of mw/cpu-by-default (the branch the LIO benchmark builds) on 2026-11-21:
# 2026-11-20 "Select by highest single buffer allocation"
ARG CVC_REF=d3f768be7ed2e48ebb7d7cc28cf537ed631fe6b4

WORKDIR /workspace

# Avoid HTTP/2 authentication errors when fetching public submodules in Docker.
# Only the submodules used by the headless CMake build are fetched (no glfw).
RUN git config --global http.version HTTP/1.1 && \
    git clone https://github.com/mwlasiuk/mw-HDMapping-benchmark-pointcloud-visual-inspection.git --branch=mw/cpu-by-default && \
    cd mw-HDMapping-benchmark-pointcloud-visual-inspection && \
    git checkout "$CVC_REF" && \
    git submodule update --init \
        external/OpenCL-Headers \
        external/OpenCL-ICD-Loader \
        external/zlib-ng \
        external/happly \
        external/stb \
        external/glm \
        external/CLI11 && \
    git rev-parse HEAD > /workspace/cvc_commit.txt

WORKDIR /workspace/mw-HDMapping-benchmark-pointcloud-visual-inspection

RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && \
    cmake --build build --target cloud_visual_compare -j"$BUILD_JOBS"

# HOME and the PoCL cache point to /tmp so OpenCL kernel caching works when the
# container runs as the invoking (non-root) user. Rusticl exposes AMD GPUs only
# when enabled for radeonsi. compare_maps.sh overrides OCL_ICD_VENDORS.
ENV PATH="/workspace/mw-HDMapping-benchmark-pointcloud-visual-inspection/build/bin:${PATH}" \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility \
    OCL_ICD_VENDORS=/etc/OpenCL/select/auto \
    RUSTICL_ENABLE=radeonsi \
    POCL_CACHE_DIR=/tmp/pocl-cache \
    HOME=/tmp

WORKDIR /app
CMD ["cloud_visual_compare", "--help"]
