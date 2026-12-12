#!/bin/bash
# Run SR-LIVO on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/sr_livo.launch
            export LVIO_PLAY_TOPICS="/os_cloud_node/points /alphasense_driver_ros/imu /lvio/cam0_rect/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/sr_livo.launch
            export LVIO_PLAY_TOPICS="/lvio/points_xyzirt /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: SR-LIVO has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RECORD_TOPICS="/Odometry_after_opt /path"
# Its own TUM trajectory (IMU pose at each sweep end), written while it runs
export LVIO_RESULT_GLOB="pose.txt"
# On SIGINT it saves rgb_map.pcd, then never exits (its colour-map thread is while (1)), so roslaunch
# escalates to SIGTERM after this timeout: long enough for the map save, short enough not to idle.
export LVIO_SHUTDOWN_TIMEOUT=60

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
