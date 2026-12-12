#!/bin/bash
# Run mVIL-Fusion on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
# COCO: the shipped outdoor setting, BUNKER: the shipped indoor setting (NOTES.md)
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/mvil_fusion.launch
            export LVIO_PLAY_TOPICS="/lvio/points_xyzirt /alphasense_driver_ros/imu /lvio/cam0_rect/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/mvil_fusion.launch
            export LVIO_PLAY_TOPICS="/lvio/points_xyzirt /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: mVIL-Fusion has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
# The local mapper's registered full-resolution scans (the exported map: placed with the Midend.txt poses), and for
# diagnostics the LOAM scan-to-map pose (same as Midend.txt) and the VIO window pose (same as Frontend.txt)
export LVIO_RECORD_TOPICS="/velodyne_cloud_registered /aft_mapped_to_init /vils_estimator/odometry"
# Its own TUM trajectories, written while it runs: Midend.txt (evaluated), Frontend.txt; Backend.txt and Map.pcd
# are written by the global node on shutdown
export LVIO_RESULT_GLOB="Midend.txt"

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
