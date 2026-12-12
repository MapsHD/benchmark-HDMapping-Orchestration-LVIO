#!/bin/bash
# Regenerate config/coco_projection_calibration.json with RI-LIO's own CorrectProjection tool (see NOTES.md).
# The committed file comes from the quad-easy common bag. Needs the ri-lio_noetic image (Step 2).
# Usage: make_calibration.sh <COCO common bag>     e.g. datasets/COCO/common-ros1/quad-easy.bag
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
BAG="$(realpath "${1:?usage: $0 <COCO common bag>}")"
OUT="$HERE/config/coco_projection_calibration.json"

# The algorithm directory is mounted as /lvio/out, so the tool reads config/coco_metadata.json and writes
# config/ here. It finishes by itself once every ring has 20000 points; the SIGINT at the end of the bag only
# matters if it has not (it then saves what it has).
docker run --rm \
    -v "$HERE":/lvio/out \
    -v "$(dirname "$BAG")":/lvio/in:ro \
    ri-lio_noetic bash -c "
        source /root/catkin_ws/devel/setup.bash
        rm -f /lvio/out/config/coco_projection_calibration.json
        roslaunch /lvio/out/config/correct_projection.launch > /tmp/calibration.log 2>&1 &
        LAUNCH=\$!
        sleep 5
        rosbag play -q -r 3 '/lvio/in/$(basename "$BAG")' --topics /os_cloud_node/points
        sleep 5
        kill -INT \$LAUNCH; wait \$LAUNCH || true
        grep -E 'Processing:|Done' /tmp/calibration.log | tail -n 2
        test -s /lvio/out/config/coco_projection_calibration.json
        chown $(id -u):$(id -g) /lvio/out/config/coco_projection_calibration.json"
echo "Written: $OUT"
