#!/bin/bash
# Run PA-LVIO on one common bag (see NOTES.md).
# Usage: [LVIO_DATASET=COCO|BUNKER] run.sh <common_bag> <output_dir>   (shows RViz; LVIO_RVIZ=0 to run headless)
HERE="$(cd "$(dirname "$0")" && pwd)"

export LVIO_RUN_SCRIPT="$0"
export LVIO_SETUP=/root/workspace/devel/setup.bash
export LVIO_MODE=play
# Its visual front end runs only on the GPU (OpenCV CUDA): the container gets the NVIDIA GPU.
export LVIO_GPU=1
case "${LVIO_DATASET:-COCO}" in
    COCO)   export LVIO_LAUNCH=config/pa_lvio.launch
            export LVIO_PLAY_TOPICS="/os_cloud_node/points /alphasense_driver_ros/imu /lvio/cam0_rect/compressed" ;;
    BUNKER) export LVIO_LAUNCH=config/bunker/pa_lvio.launch
            export LVIO_PLAY_TOPICS="/lvio/livox/lidar /livox/imu /lvio/d455_rect/compressed" ;;
    *)      echo "ERROR: PA-LVIO has no configuration for dataset '$LVIO_DATASET'" >&2; exit 1 ;;
esac
# The window state after each LiDAR keyframe optimisation (diagnostics; the evaluated trajectory is trajectory.csv)
export LVIO_RECORD_TOPICS="/lidar/pose"
# Its own TUM trajectory (INS pose at every IMU sample), written while it runs
export LVIO_RESULT_GLOB="trajectory.csv"
# On SIGINT it stops the fusion thread and saves lvio_map.pcd / lvio_rgb_map.pcd, then exits by itself.
export LVIO_SHUTDOWN_TIMEOUT=120
# On SIGINT it also drops whatever it has not processed yet. On COCO it falls behind real time (up to ~7 s
# headless, ~15 s with RViz, whose shipped config keeps 200 s of its point clouds): let it catch up first.
export LVIO_DRAIN_SECONDS=60

exec "$HERE/../../common/docker_ros1_session.sh" "$HERE" "$@"
