#!/bin/bash
# Run Instant-LIVO on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
# The TUM file is Log/result/<evo/seq_name>.txt; seq_name is the shipped value of each config.
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/instant_livo.launch
            export LVIO_PLAY_TOPICS="/os_cloud_node/points /alphasense_driver_ros/imu /alphasense_driver_ros/cam0/compressed"
            export LVIO_RESULT_GLOB="result/NewerCollege_collection_1.txt" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/instant_livo.launch
            export LVIO_PLAY_TOPICS="/lvio/livox/lidar /livox/imu /lvio/d455_rect/compressed"
            export LVIO_RESULT_GLOB="result/costum.txt" ;;
    *)      echo "ERROR: Instant-LIVO has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RECORD_TOPICS="/aft_mapped_to_init /cloud_registered"
export LVIO_OUTPUT_SUBDIRS="result"   # Log/result/ in the image links here (Dockerfile)

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
