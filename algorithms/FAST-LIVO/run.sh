#!/bin/bash
# Run FAST-LIVO (v1) on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/fast_livo.launch
            export LVIO_PLAY_TOPICS="/os_cloud_node/points /alphasense_driver_ros/imu /lvio/cam0_rect/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/fast_livo.launch
            export LVIO_PLAY_TOPICS="/lvio/livox/lidar /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: FAST-LIVO has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
export LVIO_RECORD_TOPICS="/aft_mapped_to_init /cloud_registered"
export LVIO_OUTPUT_SUBDIRS="result"                    # Log/ in the image links here (Dockerfile)
export LVIO_RESULT_GLOB="result/trajectory_imu.txt"   # TUM trajectory (pose_output_en, patched: lvio/patch_fast_livo.py)
# FAST-LIVO logs "catch sig 2" on SIGINT but does not exit; roslaunch escalates to SIGTERM after this timeout.
# Nothing is saved on shutdown (pcd_save_en false, the TUM file is flushed per line), so do not wait 180 s.
export LVIO_SHUTDOWN_TIMEOUT=20

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
