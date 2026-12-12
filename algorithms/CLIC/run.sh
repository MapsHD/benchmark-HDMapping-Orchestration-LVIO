#!/bin/bash
# Run CLIC on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
# CLIC reads a bag itself (offline mode). Its launch-prefix (clic_offline.sh, in the image) first converts the
# common bag in the container; the TUM trajectory lands in <output_dir>/data/.
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_clic/devel/setup.bash
export LVIO_MODE=offline
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/clic.launch ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/clic.launch ;;
    *)      echo "ERROR: CLIC has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_OUTPUT_SUBDIRS="data"
export LVIO_RESULT_GLOB="data/*_odom_*.txt"   # the run fails if CLIC wrote no trajectory

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
