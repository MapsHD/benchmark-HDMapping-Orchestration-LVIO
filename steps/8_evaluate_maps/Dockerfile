# Helper image lvio-maps for Step 8: the point-cloud metrics of the LIO benchmark's Step 8
# (point_cloud_evaluation_step8/Dockerfile there): MapsHD point_clouds_evaluation (pointcloud_metrics.py:
# open3d 0.19, scipy) installed with uv from its lock file, plus Python for the reference and the
# registered maps.
#
# Built by evaluate_maps.sh:
#   docker build -t lvio-maps steps/8_evaluate_maps
#
# Same metric code and environment as the LIO benchmark, pinned to a commit (LIO clones the default
# branch). HDMapping's laz_to_ply is not needed: the LAZ files are read with laspy and the FARO
# reference with numpy (its PCD holds the same points as its LAZ). evaluate_maps.py and the shared
# Python modules are mounted at run time, so editing them needs no rebuild.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

# libgomp1, libglib2.0 and libgl1: open3d's runtime libraries (LIO gets them with HDMapping's build deps)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    git \
    python3 \
    python3-venv \
    libgomp1 \
    libglib2.0-0t64 \
    libgl1 \
    && rm -rf /var/lib/apt/lists/*

# 2026-10-12 "Merge pull request #1 from mwlasiuk/mw/shared-kd-trees-reuse" (the default branch today)
ARG METRICS_REF=24f210d7b6d71ea0f0a541dc525da96c60def10d

WORKDIR /workspace

RUN python3 -m venv /opt/uv && \
    /opt/uv/bin/pip install --no-cache-dir uv==0.13.7

# Avoid HTTP/2 authentication errors in Docker, as the LIO benchmark.
RUN git config --global http.version HTTP/1.1 && \
    git clone https://github.com/MapsHD/point_clouds_evaluation.git && \
    cd point_clouds_evaluation && \
    git checkout "${METRICS_REF}" && \
    git rev-parse HEAD > /workspace/metrics_commit.txt

WORKDIR /workspace/point_clouds_evaluation

RUN /opt/uv/bin/uv sync --locked --no-dev --python /usr/bin/python3 && \
    .venv/bin/python -c "import open3d, scipy, pointcloud_metrics; print('open3d', open3d.__version__)"

# evaluate_maps.py (reference crop, LAZ -> PLY, reports): numpy and scipy as in the metric lock file
RUN python3 -m venv /opt/venv && \
    /opt/venv/bin/pip install --no-cache-dir \
        numpy==2.4.2 \
        scipy==1.17.1 \
        PyYAML==6.0.2 \
        laspy==2.7.0 \
        lazrs==0.8.2 && \
    /opt/venv/bin/pip freeze > /pip-freeze.txt

# One thread per BLAS/OpenMP pool, as the LIO benchmark (open3d and scipy use their own threads).
ENV PATH="/opt/venv/bin:${PATH}" \
    METRICS_PYTHON=/workspace/point_clouds_evaluation/.venv/bin/python \
    METRICS_DIR=/workspace/point_clouds_evaluation \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    OMP_NUM_THREADS=1 \
    OPENBLAS_NUM_THREADS=1 \
    MKL_NUM_THREADS=1 \
    NUMEXPR_NUM_THREADS=1

WORKDIR /app
CMD ["python3", "/app/evaluate_maps.py", "--help"]
