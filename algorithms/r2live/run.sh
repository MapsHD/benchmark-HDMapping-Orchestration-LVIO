#!/bin/bash
# Run R2LIVE on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/r2live.launch
            export LVIO_PLAY_TOPICS="/os_cloud_node/points /os_cloud_node/imu /alphasense_driver_ros/cam0/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/r2live.launch
            export LVIO_PLAY_TOPICS="/lvio/livox/lidar /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: R2LIVE has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
# /r2live/odometry: camera-rate pose of the VIO thread (image time), recorded for diagnostics only
export LVIO_RECORD_TOPICS="/aft_mapped_to_init /cloud_registered /r2live/odometry"
# R2LIVE saves nothing on shutdown, and its VIO thread never exits (while(true)), so stop it quickly.
export LVIO_SHUTDOWN_TIMEOUT=20

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
