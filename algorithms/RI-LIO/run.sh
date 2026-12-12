#!/bin/bash
# Run RI-LIO on one common bag (see NOTES.md).
# Usage: run.sh <common_bag> <output_dir>     (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/catkin_ws/devel/setup.bash
export LVIO_MODE=play
case "${LVIO_DATASET:-COCO}" in
    COCO) export LVIO_LAUNCH=config/ri_lio.launch
          export LVIO_PLAY_TOPICS="/os_cloud_node/points /os_cloud_node/imu" ;;
    *)    echo "ERROR: RI-LIO has no configuration for dataset '$LVIO_DATASET' (it needs an Ouster, see NOTES.md)" >&2
          exit 1 ;;
esac
# RI-LIO only logs an error and then drops every scan if a sensor file is missing, so check them here.
for f in coco_metadata.json coco_projection_calibration.json; do
    if [ ! -s "$HERE/config/$f" ]; then
        echo "ERROR: $HERE/config/$f is missing (see NOTES.md)" >&2
        exit 1
    fi
done
export LVIO_RECORD_TOPICS="/Odometry /cloud_registered"
export LVIO_OUTPUT_SUBDIRS="result"   # Log/ in the image links here (Dockerfile): RI-LIO's own logs
# RI-LIO logs "catch sig 2" on SIGINT but does not exit: its main loop sleeps on a ros::Rate, and with
# use_sim_time that sleep never returns once the bag (and /clock) has stopped. roslaunch escalates to SIGTERM
# after this timeout. Nothing is saved on shutdown (pcd_save_en false; the per-scan logs in result/ are flushed
# per line; only rilio_time_log.csv, written after the loop, is never reached), so do not wait 180 s.
export LVIO_SHUTDOWN_TIMEOUT=20

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
