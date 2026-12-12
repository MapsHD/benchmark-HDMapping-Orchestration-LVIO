#!/bin/bash
# Step 8: point-cloud metrics of every registered map (Step 7) against the reference map, with the LIO
# benchmark's metric code (see README.md, Step 8).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=../../algos_lib.sh
source "$SCRIPT_DIR/../../algos_lib.sh"

IMAGE_NAME="lvio-maps"   # MapsHD point_clouds_evaluation (open3d) + Python, built from this folder
DATA_DIR="$LVIO_DATASETS_DIR"
RESULTS_DIR="$LVIO_ROOT/results"
CALIBRATION_DIR="$LVIO_ROOT/steps/1_prepare_data"   # <dataset>_calibration.yaml: ground_truth.reference_map
VOXEL_SIZE="0.05"
THRESHOLD="0.05"
REFERENCE_RADIUS="20"

usage() {
    cat <<EOF
Usage: $0 [--results-dir DIR] [--data-dir DIR] [--voxel-size METERS] [--threshold METERS]
          [--reference-radius METERS]

Compares every registered map (Step 7) with the reference map of its dataset (ground_truth.reference_map
in steps/1_prepare_data/<dataset>_calibration.yaml; BUNKER: the FARO scan) using MapsHD
point_clouds_evaluation, as the LIO benchmark's Step 8: Chamfer, Hausdorff, precision, recall, F-score,
RMSE. Writes results/<sequence>/evaluation/maps/ (reference/faro.ply, <id>/metrics.json) and
results/evaluation/map_summary.{csv,md,tex}.

  --results-dir DIR          results of Steps 3-7                            (default: results)
  --data-dir DIR             folder holding the dataset folders              (default: datasets)
  --voxel-size METERS        voxel filter of both clouds, 0 = none            (default: 0.05, as LIO)
  --threshold METERS         precision/recall distance (strict <)            (default: 0.05, as LIO)
  --reference-radius METERS  keep the reference points within this distance of the ground-truth
                             path, 0 = all (as LIO)                           (default: 20)

The reference PLY is made once per sequence and reused while its inputs are unchanged.
Set ONLY_ALGOS / ONLY_SEQUENCES to redo only those runs; the summary always covers every run
evaluated so far. Selected runs are always re-evaluated (about a minute each).
EOF
}

non_negative_number() { [[ "$1" =~ ^[0-9]*\.?[0-9]+$ ]]; }
positive_number() { non_negative_number "$1" && awk -v v="$1" 'BEGIN { exit !(v > 0) }'; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --results-dir)      RESULTS_DIR="${2:?--results-dir needs a value}"; shift 2 ;;
        --data-dir)         DATA_DIR="${2:?--data-dir needs a value}"; shift 2 ;;
        --voxel-size)       VOXEL_SIZE="${2:?--voxel-size needs a value}"; shift 2 ;;
        --threshold)        THRESHOLD="${2:?--threshold needs a value}"; shift 2 ;;
        --reference-radius) REFERENCE_RADIUS="${2:?--reference-radius needs a value}"; shift 2 ;;
        -h|--help)          usage; exit 0 ;;
        *)                  echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 1 ;;
    esac
done

if ! non_negative_number "$VOXEL_SIZE" || ! non_negative_number "$REFERENCE_RADIUS"; then
    echo "ERROR: --voxel-size and --reference-radius must be non-negative numbers" >&2; exit 1
fi
if ! positive_number "$THRESHOLD"; then
    echo "ERROR: --threshold must be a positive number, got '$THRESHOLD'" >&2; exit 1
fi
check_only_algos
check_only_sequences

RESULTS_DIR="$(realpath -m "$RESULTS_DIR")"
DATA_DIR="$(realpath -m "$DATA_DIR")"
if [ ! -d "$RESULTS_DIR" ]; then
    echo "ERROR: no results directory $RESULTS_DIR (run Steps 3-7)" >&2; exit 1
fi
if [ ! -d "$DATA_DIR" ]; then
    echo "ERROR: no datasets directory $DATA_DIR (see datasets/README.md)" >&2; exit 1
fi

# Every sequence (id=DATASET) and algorithm (id=DATASETS) in conf order (for the summary), and the selected ones.
ALL_SEQS=()
while IFS=$'\t' read -r seq dataset _bag; do ALL_SEQS+=("$seq=$dataset"); done < <(ONLY_SEQUENCES='' seq_rows)
mapfile -t SEL_SEQS < <(seq_rows | cut -f1)
ALL_ALGOS=()
while IFS=$'\t' read -r _distro _dir id _input datasets; do ALL_ALGOS+=("$id=$datasets"); done < <(ONLY_ALGOS='' algo_rows)
mapfile -t SEL_ALGOS < <(algo_rows | cut -f3)

echo "Building helper image '$IMAGE_NAME' (first build: about 2 min, open3d)..."
docker build -q -t "$IMAGE_NAME" "$SCRIPT_DIR" >/dev/null || exit 1

docker run --rm --init --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$RESULTS_DIR":/results \
    -v "$DATA_DIR":/datasets:ro \
    -v "$CALIBRATION_DIR":/calibration:ro \
    -v "$SCRIPT_DIR":/app:ro \
    -v "$LVIO_ROOT/common/lvio_py":/lvio_py:ro -e PYTHONPATH=/lvio_py \
    "$IMAGE_NAME" python3 /app/evaluate_maps.py \
        --results /results --datasets /datasets --calibration-dir /calibration \
        --sequences "${ALL_SEQS[@]}" --algos "${ALL_ALGOS[@]}" \
        --select-sequences "${SEL_SEQS[@]}" --select-algos "${SEL_ALGOS[@]}" \
        --voxel-size "$VOXEL_SIZE" --threshold "$THRESHOLD" --reference-radius "$REFERENCE_RADIUS"
status=$?
echo "==========================================="
echo "Summary: $RESULTS_DIR/evaluation/map_summary.md"
if [ "$status" -ne 0 ]; then
    echo "FAILED: some evaluations failed (see the [maps] FAILED lines)" >&2
    exit "$status"
fi
echo "DONE"
