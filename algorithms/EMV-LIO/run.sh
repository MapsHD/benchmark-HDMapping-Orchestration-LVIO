#!/bin/bash
# Run EMV-LIO on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/emv_lio.launch
            export LVIO_PLAY_TOPICS="/lvio/points_xyzirt /os_cloud_node/imu /alphasense_driver_ros/cam0/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/emv_lio.launch
            export LVIO_PLAY_TOPICS="/lvio/points_xyzirt /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: EMV-LIO has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
# The mapping odometry (LiDAR pose after scan-to-map, every scan) and each scan's registered, downsampled cloud.
# No map file: savePCD cannot work in EMV-LIO's ikd-Tree mode (NOTES.md).
export LVIO_RECORD_TOPICS="/emv_lio/lidar/mapping/odometry /emv_lio/lidar/mapping/cloud_registered"

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
