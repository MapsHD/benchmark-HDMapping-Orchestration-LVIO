#!/bin/bash
# Step 7: register every run's map to the ground-truth frame with HDMapping's
# session_to_session_rigid_registration, as the LIO benchmark's Step 7 (see README.md, Step 7).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=../../algos_lib.sh
source "$SCRIPT_DIR/../../algos_lib.sh"

IMAGE_NAME="lvio-registration"   # HDMapping + Python, built from this folder
DATA_DIR="$LVIO_DATASETS_DIR"
RESULTS_DIR="$LVIO_ROOT/results"
CALIBRATION_DIR="$LVIO_ROOT/steps/1_prepare_data"   # <dataset>_calibration.yaml: ground_truth.session, base_frame
BUCKET_SIZE="0.05"
BUILD_JOBS="${HDMAPPING_BUILD_JOBS:-2}"

usage() {
    cat <<EOF
Usage: $0 [--results-dir DIR] [--data-dir DIR] [--bucket-size METERS]

Writes each run (Step 4 map + trajectory) as an HDMapping session and registers it to the dataset's
ground-truth session (ground_truth.session in steps/1_prepare_data/<dataset>_calibration.yaml; BUNKER
only) with HDMapping's session_to_session_rigid_registration, as the LIO benchmark's Step 7: one rigid
transform fitted to the trajectory nodes paired with the ground truth by stamp, applied to the map.
Writes results/<sequence>/evaluation/registration/<id>/ (registered.laz, registration.log,
registration.json, the session) and results/evaluation/registration_summary.{csv,md}.

  --results-dir DIR     results of Steps 3-5                        (default: results)
  --data-dir DIR        folder holding the dataset folders          (default: datasets)
  --bucket-size METERS  downsampling bucket of both sessions        (default: 0.05, as LIO)

The first run builds the image $IMAGE_NAME (HDMapping from source, ~6 min with 2 jobs, 9.7 GB);
HDMAPPING_BUILD_JOBS sets the compile jobs (default: 2, as LIO; a different value rebuilds).
Set ONLY_ALGOS / ONLY_SEQUENCES to redo only those runs; the summary always covers every run
registered so far. Selected registrations are always redone (they take seconds).
EOF
}

positive_number() { [[ "$1" =~ ^[0-9]*\.?[0-9]+$ ]] && awk -v v="$1" 'BEGIN { exit !(v > 0) }'; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --results-dir) RESULTS_DIR="${2:?--results-dir needs a value}"; shift 2 ;;
        --data-dir)    DATA_DIR="${2:?--data-dir needs a value}"; shift 2 ;;
        --bucket-size) BUCKET_SIZE="${2:?--bucket-size needs a value}"; shift 2 ;;
        -h|--help)     usage; exit 0 ;;
        *)             echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 1 ;;
    esac
done

if ! positive_number "$BUCKET_SIZE"; then
    echo "ERROR: --bucket-size must be a positive number, got '$BUCKET_SIZE'" >&2; exit 1
fi
if [[ ! "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo "ERROR: HDMAPPING_BUILD_JOBS must be a positive integer, got '$BUILD_JOBS'" >&2; exit 1
fi
check_only_algos
check_only_sequences

RESULTS_DIR="$(realpath -m "$RESULTS_DIR")"
DATA_DIR="$(realpath -m "$DATA_DIR")"
if [ ! -d "$RESULTS_DIR" ]; then
    echo "ERROR: no results directory $RESULTS_DIR (run Steps 3 and 4)" >&2; exit 1
fi
if [ ! -d "$DATA_DIR" ]; then
    echo "ERROR: no datasets directory $DATA_DIR (see datasets/README.md)" >&2; exit 1
fi

# Every sequence (id=DATASET) and algorithm (id=dir=DATASETS) in conf order (for the summary), and the selected ones.
ALL_SEQS=()
while IFS=$'\t' read -r seq dataset _bag; do ALL_SEQS+=("$seq=$dataset"); done < <(ONLY_SEQUENCES='' seq_rows)
mapfile -t SEL_SEQS < <(seq_rows | cut -f1)
ALL_ALGOS=()
while IFS=$'\t' read -r _distro dir id _input datasets; do ALL_ALGOS+=("$id=$dir=$datasets"); done < <(ONLY_ALGOS='' algo_rows)
mapfile -t SEL_ALGOS < <(algo_rows | cut -f3)
while IFS=$'\t' read -r seq dataset _bag; do
    if [ ! -f "$(dataset_calibration "$dataset")" ]; then
        echo "ERROR: $seq: missing $(dataset_calibration "$dataset")" >&2; exit 1
    fi
done < <(seq_rows)

echo "Building helper image '$IMAGE_NAME' (HDMapping, $BUILD_JOBS compile jobs; cached after the first build)..."
docker build --build-arg "BUILD_JOBS=$BUILD_JOBS" -t "$IMAGE_NAME" "$SCRIPT_DIR" || exit 1

docker run --rm --init --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$RESULTS_DIR":/results \
    -v "$DATA_DIR":/datasets:ro \
    -v "$LVIO_ROOT/algorithms":/algorithms:ro \
    -v "$CALIBRATION_DIR":/calibration:ro \
    -v "$SCRIPT_DIR":/app:ro \
    -v "$LVIO_ROOT/common/lvio_py":/lvio_py:ro -e PYTHONPATH=/lvio_py \
    "$IMAGE_NAME" python3 /app/register_maps.py \
        --results /results --datasets /datasets --algorithms /algorithms \
        --calibration-dir /calibration \
        --sequences "${ALL_SEQS[@]}" --algos "${ALL_ALGOS[@]}" \
        --select-sequences "${SEL_SEQS[@]}" --select-algos "${SEL_ALGOS[@]}" \
        --bucket-size "$BUCKET_SIZE"
status=$?
echo "==========================================="
echo "Summary: $RESULTS_DIR/evaluation/registration_summary.md"
if [ "$status" -ne 0 ]; then
    echo "FAILED: some registrations failed (see the [register] FAILED lines)" >&2
    exit "$status"
fi
echo "DONE"
