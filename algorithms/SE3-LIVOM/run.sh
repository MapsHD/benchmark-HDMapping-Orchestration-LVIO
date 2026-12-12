#!/bin/bash
# Run SE(3)-LIVOM on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=offline                           # the runner reads the bag itself (no ROS node upstream)
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/se3_livom.launch ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/se3_livom.launch ;;
    *)      echo "ERROR: SE3-LIVOM has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_OUTPUT_SUBDIRS="result"
export LVIO_RESULT_GLOB="result/trajectory_imu.tum"   # the run fails if the runner wrote no trajectory

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
