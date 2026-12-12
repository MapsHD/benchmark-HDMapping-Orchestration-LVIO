#!/bin/bash
# Step 9: renders the FARO reference and every map evaluated in Step 8 from the same 14 orthographic
# views, with cloud_visual_compare, as the LIO benchmark's Step 9 (see README.md, Step 9).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=../../algos_lib.sh
source "$SCRIPT_DIR/../../algos_lib.sh"

IMAGE_NAME="lvio-compare"   # cloud_visual_compare + OpenCL drivers, built from this folder
RESULTS_DIR="$LVIO_ROOT/results"
BUILD_JOBS="${HDMAPPING_BUILD_JOBS:-2}"
OPENCL=auto
RESOLUTION=8192

usage() {
    cat <<EOF
Usage: $0 [--results-dir DIR] [--resolution PX] [--opencl auto|nvidia|intel|amd|cpu]

For every sequence evaluated in Step 8, renders its reference (results/<sequence>/evaluation/maps/
reference/faro.ply) and every map with Step 8 status ok (maps/<id>/registered.ply, in algorithms.conf
order) from the same 14 orthographic views, and builds per-view mosaics: cloud_visual_compare with its
default options except --resolution, as the LIO benchmark's Step 9. No metrics.
Writes results/<sequence>/evaluation/visual/{full,tile,mosaic,compare.log} (replaced on every run).

  --results-dir DIR   results of Steps 3-8                                  (default: results)
  --resolution PX     size of each render in full/ along its longer side,
                      1024-65535 (mosaics are not affected)                 (default: 8192, as LIO)
  --opencl MODE       OpenCL device (default: auto):
                        auto    NVIDIA GPU if a test container starts with the NVIDIA runtime,
                                otherwise Intel or AMD GPUs from /dev/dri, otherwise the PoCL CPU
                                device (slower)
                        nvidia  NVIDIA GPU only (NVIDIA Container Toolkit and a loaded driver)
                        intel   Intel GPU only (Intel compute runtime, /dev/dri)
                        amd     AMD GPU only (Mesa Rusticl, /dev/dri)
                        cpu     PoCL CPU device only, no GPU passed to the container
                      Explicit modes fail instead of falling back to another device.

The first run builds the image $IMAGE_NAME (about 1 min); HDMAPPING_BUILD_JOBS sets the compile jobs
(default: 2, as LIO). ONLY_ALGOS limits the maps rendered, ONLY_SEQUENCES the sequences.
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --results-dir) RESULTS_DIR="${2:?--results-dir needs a value}"; shift 2 ;;
        --resolution)
            if [[ $# -lt 2 || ! "$2" =~ ^[1-9][0-9]*$ ]] || (( ${#2} > 5 || $2 < 1024 || $2 > 65535 )); then
                echo "ERROR: --resolution requires an integer from 1024 to 65535" >&2; exit 1
            fi
            RESOLUTION="$2"; shift 2 ;;
        --opencl)
            if [[ $# -lt 2 || ! "$2" =~ ^(auto|nvidia|intel|amd|cpu)$ ]]; then
                echo "ERROR: --opencl requires auto, nvidia, intel, amd or cpu" >&2; exit 1
            fi
            OPENCL="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *)         echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 1 ;;
    esac
done

if [[ ! "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo "ERROR: HDMAPPING_BUILD_JOBS must be a positive integer, got '$BUILD_JOBS'" >&2; exit 1
fi
check_only_algos
check_only_sequences
RESULTS_DIR="$(realpath -m "$RESULTS_DIR")"
if [ ! -d "$RESULTS_DIR" ]; then
    echo "ERROR: no results directory $RESULTS_DIR (run Steps 3-8)" >&2; exit 1
fi

echo "Building helper image '$IMAGE_NAME' ($BUILD_JOBS compile jobs; cached after the first build)..."
docker build -q --build-arg "BUILD_JOBS=$BUILD_JOBS" -t "$IMAGE_NAME" "$SCRIPT_DIR" >/dev/null || exit 1

# ------------------------------------------------------------------ OpenCL device (as LIO Step 9)
# cloud_visual_compare takes the first GPU of any OpenCL platform, otherwise any device. The container
# only sees the devices passed below and the drivers in /etc/OpenCL/select/<mode> (OCL_ICD_VENDORS).
# Unlike LIO, the NVIDIA runtime is tried with a test container first: it can be registered while
# its driver is not loaded, and then every container start fails.
nvidia_args() {
    local runtimes
    runtimes="$(docker info --format '{{json .Runtimes}}' 2>/dev/null || true)"
    if [[ "$runtimes" == *'"nvidia"'* ]] && docker run --rm --runtime=nvidia -e NVIDIA_VISIBLE_DEVICES=all \
            -e NVIDIA_DRIVER_CAPABILITIES=compute,utility "$IMAGE_NAME" true >/dev/null 2>&1; then
        DEVICE_ARGS=(--runtime=nvidia --env NVIDIA_VISIBLE_DEVICES=all --env NVIDIA_DRIVER_CAPABILITIES=compute,utility)
        echo "OpenCL: NVIDIA GPU through the nvidia runtime"
    elif docker run --rm --gpus all "$IMAGE_NAME" true >/dev/null 2>&1; then
        DEVICE_ARGS=(--gpus all)
        echo "OpenCL: NVIDIA GPU through --gpus all"
    else
        return 1
    fi
}

# Intel and AMD: pass the DRM render nodes and their group, since the container runs as the invoking
# user. NVIDIA_VISIBLE_DEVICES=void keeps a default nvidia runtime from adding the NVIDIA GPU.
dri_args() {
    local nodes=(/dev/dri/renderD*) gid
    if [[ ! -e "${nodes[0]}" ]]; then
        return 1
    fi
    DEVICE_ARGS=(--device /dev/dri --env NVIDIA_VISIBLE_DEVICES=void)
    for gid in $(stat -c %g "${nodes[@]}" | sort -u); do
        DEVICE_ARGS+=(--group-add "$gid")
    done
    echo "OpenCL: GPUs from /dev/dri (${nodes[*]##*/})"
}

DEVICE_ARGS=()
case "$OPENCL" in
    auto)
        if ! nvidia_args && ! dri_args; then
            DEVICE_ARGS=(--env NVIDIA_VISIBLE_DEVICES=void)
            echo "WARNING: no GPU available to Docker; rendering on the PoCL CPU device (slower)."
        fi ;;
    nvidia)
        if ! nvidia_args; then
            echo "ERROR: --opencl nvidia needs a working NVIDIA Container Toolkit and driver" >&2; exit 1
        fi ;;
    intel|amd)
        if ! dri_args; then
            echo "ERROR: --opencl $OPENCL needs GPU render nodes in /dev/dri" >&2; exit 1
        fi ;;
    cpu)
        DEVICE_ARGS=(--env NVIDIA_VISIBLE_DEVICES=void)
        echo "OpenCL: PoCL CPU device only" ;;
esac
DEVICE_ARGS+=(--env "OCL_ICD_VENDORS=/etc/OpenCL/select/$OPENCL")

# ------------------------------------------------------------------ one render per sequence
rendered=0
failed=0
while IFS=$'\t' read -r -u 3 seq dataset _bag; do
    maps="$RESULTS_DIR/$seq/evaluation/maps"
    reference="$maps/reference/faro.ply"
    if [ ! -s "$reference" ]; then
        echo "=== $seq ($dataset): n/a, no Step 8 reference (datasets without a reference map are not evaluated)"
        continue
    fi
    compare_args=()
    names=()
    while IFS=$'\t' read -r -u 4 _distro _dir id _input _datasets; do
        ply="$maps/$id/registered.ply"
        if grep -q '"status": "ok"' "$maps/$id/metrics.json" 2>/dev/null && [ -s "$ply" ]; then
            compare_args+=(--compare "/results/$seq/evaluation/maps/$id/registered.ply")
            names+=("$id")
        fi
    done 4< <(algo_rows)
    if [ ${#compare_args[@]} -eq 0 ]; then
        echo "=== $seq: SKIP, no map evaluated in Step 8"
        continue
    fi
    out="$RESULTS_DIR/$seq/evaluation/visual"
    rm -rf -- "${out:?}/full" "$out/tile" "$out/mosaic" "$out/compare.log"
    mkdir -p "$out"
    echo "=== $seq: FARO + ${names[*]} at $RESOLUTION px -> ${out#"$LVIO_ROOT"/}"
    started=$SECONDS
    docker run --rm --init "${DEVICE_ARGS[@]}" --user "$(id -u):$(id -g)" \
        -v "$RESULTS_DIR":/results \
        "$IMAGE_NAME" sh -c '
            set -e
            if ! ls "$OCL_ICD_VENDORS"/*.icd >/dev/null 2>&1; then
                echo "ERROR: this image has no OpenCL driver for the selected mode: $OCL_ICD_VENDORS" >&2; exit 1
            fi
            echo "OpenCL drivers: $(cd "$OCL_ICD_VENDORS" && echo *.icd); cloud_visual_compare $(cat /workspace/cvc_commit.txt)"
            exec cloud_visual_compare "$@"' -- \
            --reference "/results/$seq/evaluation/maps/reference/faro.ply" \
            "${compare_args[@]}" \
            --resolution "$RESOLUTION" \
            --output-dir "/results/$seq/evaluation/visual" 2>&1 | tee "$out/compare.log"
    status=${PIPESTATUS[0]}
    if [ "$status" -eq 0 ]; then
        echo "=== $seq: rendered in $((SECONDS - started)) s"
        rendered=$((rendered + 1))
    else
        echo "=== $seq: FAILED (exit $status, see ${out#"$LVIO_ROOT"/}/compare.log)" >&2
        failed=$((failed + 1))
    fi
done 3< <(seq_rows)

echo "==========================================="
echo "Rendered $rendered sequence(s), $failed failed: results/<sequence>/evaluation/visual/{full,tile,mosaic}"
[ "$failed" -eq 0 ]
