#!/bin/bash
# Run MINS on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
# MINS's ROS 1 `bag` node reads the bag itself (offline mode; its ROS 1 `subscribe` node does not start ROS since
# the ROS 2 port). Its launch-prefix (mins_offline.sh, in the image) converts the BUNKER bag in the container
# (Livox IMU g -> m/s^2) and writes <output_dir>/trajectory_tum.txt after the run.
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/catkin_ws/devel/setup.bash
export LVIO_MODE=offline
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/mins.launch ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/mins.launch ;;
    *)      echo "ERROR: MINS has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RESULT_GLOB="trajectory_tum.txt"   # the run fails if MINS wrote no trajectory

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
