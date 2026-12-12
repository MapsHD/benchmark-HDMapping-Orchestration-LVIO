#!/bin/bash
# Run OKVIS2-X on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows OKVIS2-X's windows; LVIO_RVIZ=0 to run headless)
# OKVIS2-X has no ROS 1 interface: offline mode. The node (lvio_okvis2x/okvis2x_offline.sh, in the image) writes the
# bag as OKVIS2-X's extended EuRoC folder inside the container, runs okvis2x_app_synchronous and converts its
# outputs to <output_dir>/okvis2x_*trajectory_tum.txt and okvis2x_map.pcd.
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/catkin_ws/devel/setup.bash
export LVIO_MODE=offline
export LVIO_NEEDS_DISPLAY=1                    # the app always opens an OpenCV window (submap top view)
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/okvis2x.launch ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/okvis2x.launch ;;
    *)      echo "ERROR: OKVIS2-X has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RESULT_GLOB="okvis2x_trajectory_tum.txt"   # the run fails if no causal trajectory was written

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
