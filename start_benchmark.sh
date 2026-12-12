#!/bin/bash
# Runs validate.sh, then Steps 1-10 in order (see README.md): prepare common bags, build images,
# run algorithms, export trajectories (TUM) and maps (PLY), evaluate the trajectories against the
# ground truth (evo) and their coverage of it, register the maps to the ground-truth frame (HDMapping),
# evaluate them against the reference map, render the visual comparison (as LIO Steps 7-9) and
# write the report results/RAPORT.pdf (and RAPORT.md).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=algos_lib.sh
source "$ROOT/algos_lib.sh"

usage() {
    cat <<EOF
Usage: $0 [--force] [--no-rviz] [--rate RATE] [--bucket-size METERS] [--voxel-size METERS]
          [--threshold METERS] [algorithm-id ...]

          validate.sh                               (Docker and every dataset; stops on failure)
  Step 1  steps/1_prepare_data/prepare_data.sh      (existing common bags are kept)
  Step 2  steps/2_build_images/build_images.sh
  Step 3  steps/3_run_benchmark/run_benchmark.sh    (--force/--no-rviz/--rate are passed here)
  Step 4  steps/4_export/export.sh                  (existing exports are kept; runs even if a
                                                     Step 3 run failed, not after Ctrl-C)
  Step 5  steps/5_evaluate_trajectories/evaluate_trajectories.sh   (APE / RPE with evo)
  Step 6  steps/6_overlap/overlap.sh                (ground-truth coverage)
  Step 7  steps/7_register_maps/register_maps.sh    (maps to the ground-truth frame with HDMapping;
                                                     --bucket-size is passed here)
  Step 8  steps/8_evaluate_maps/evaluate_maps.sh    (maps against the reference map;
                                                     --voxel-size/--threshold are passed here)
  Step 9  steps/9_compare_maps/compare_maps.sh      (renders of the reference and the maps; OpenCL auto)
  Step 10 steps/10_create_raport/create_raport.sh   (results/RAPORT.md and the self-contained
                                                     results/RAPORT.pdf: every result, data only;
                                                     always covers every algorithm and sequence)

Steps 7-9 run on datasets with a ground-truth session and a reference map (BUNKER, the default
dataset); the others are listed as n/a. RViz is shown for every run by default (X session needed);
--no-rviz runs headless.

Algorithm ids (the id column of algorithms.conf) restrict Steps 2-9, e.g.:
  $0 fast-livo2 r3live
ONLY_SEQUENCES="reg-1" restricts Steps 1 and 3-9 (reg-1 is the LIO benchmark's sequence).
EOF
}

STEP3_ARGS=()
STEP7_ARGS=()
STEP8_ARGS=()
ALGOS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --force)       STEP3_ARGS+=(--force); shift ;;
        --no-rviz)     STEP3_ARGS+=(--no-rviz); export LVIO_RVIZ=0; shift ;;
        --rate)        STEP3_ARGS+=(--rate "${2:?--rate needs a value}"); shift 2 ;;
        --bucket-size) STEP7_ARGS+=(--bucket-size "${2:?--bucket-size needs a value}"); shift 2 ;;
        --voxel-size)  STEP8_ARGS+=(--voxel-size "${2:?--voxel-size needs a value}"); shift 2 ;;
        --threshold)   STEP8_ARGS+=(--threshold "${2:?--threshold needs a value}"); shift 2 ;;
        -h|--help)     usage; exit 0 ;;
        -*)            echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 1 ;;
        *)             ALGOS+=("$1"); shift ;;
    esac
done
if [ ${#ALGOS[@]} -gt 0 ]; then
    export ONLY_ALGOS="${ALGOS[*]}"
fi

# Fail now, not after Steps 1-2, if RViz (the default) has no display.
check_rviz_display
echo "########## Validate"
"$ROOT/validate.sh"
echo "########## Step 1: prepare common bags"
"$ROOT/steps/1_prepare_data/prepare_data.sh"
echo "########## Step 2: build images"
"$ROOT/steps/2_build_images/build_images.sh"
echo "########## Step 3: run algorithms"
step3_status=0
"$ROOT/steps/3_run_benchmark/run_benchmark.sh" "${STEP3_ARGS[@]}" || step3_status=$?
if [ "$step3_status" -eq 130 ]; then
    exit 130  # Ctrl-C: stop here
fi
# A failed run is skipped by Steps 4-10 (listed as missing); the other runs go on.
declare -A status
run_step() {   # run_step <number> <title> <script> [args...]
    local number="$1" title="$2"
    shift 2
    echo "########## Step $number: $title"
    status[$number]=0
    "$@" || status[$number]=$?
    if [ "${status[$number]}" -eq 130 ]; then
        exit 130
    fi
}
run_step 4 "export trajectories and maps" "$ROOT/steps/4_export/export.sh"
run_step 5 "evaluate trajectories" "$ROOT/steps/5_evaluate_trajectories/evaluate_trajectories.sh"
run_step 6 "ground-truth coverage" "$ROOT/steps/6_overlap/overlap.sh"
run_step 7 "register maps to the ground-truth frame" "$ROOT/steps/7_register_maps/register_maps.sh" "${STEP7_ARGS[@]}"
run_step 8 "evaluate maps against the reference map" "$ROOT/steps/8_evaluate_maps/evaluate_maps.sh" "${STEP8_ARGS[@]}"
run_step 9 "render the visual comparison" "$ROOT/steps/9_compare_maps/compare_maps.sh"
run_step 10 "write the report" "$ROOT/steps/10_create_raport/create_raport.sh"

failures="Step 3 exit $step3_status"
failed=$((step3_status != 0))
for number in 4 5 6 7 8 9 10; do
    failures+=", Step $number exit ${status[$number]}"
    if [ "${status[$number]}" -ne 0 ]; then
        failed=1
    fi
done
if [ "$failed" -ne 0 ]; then
    echo "Finished with failures: $failures" >&2
    exit 1
fi
echo "Results: results/RAPORT.pdf, results/RAPORT.md, results/evaluation/{trajectory,overlap,registration,map}_summary.md," \
     "results/<sequence>/evaluation/visual/mosaic/"
