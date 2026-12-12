#!/bin/bash
# Run COIN-BIEVR on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
# COIN-BIEVR's process_bag node reads the bag itself, as fast as it can (offline mode; the authors' choice for
# evaluation), and writes <output_dir>/trajectory.tum (debug.trajectory_path in the sensor config).
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/catkin_ws/devel/setup.bash
export LVIO_MODE=offline
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/coin_bievr.launch ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/coin_bievr.launch ;;
    *)      echo "ERROR: COIN-BIEVR has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RESULT_GLOB="trajectory.tum"   # the run fails if COIN-BIEVR wrote no trajectory

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
