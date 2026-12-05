#!/bin/bash
# launch-prefix of CLIC's odometry_node in the LVIO benchmark (see algorithms/CLIC/NOTES.md):
#
#   clic_offline.sh <out_dir> <input_bag> <clic_input_bag.py options...> -- <node command...>
#
# 1. clic_input_bag.py writes /tmp/clic_input/<input bag name>: the topics CLIC reads, images decompressed,
#    the IMU scaled if asked (inside the container; removed again at the end).
# 2. The node runs on it: '_bag_path:=' sets its ~bag_path parameter, which CLIC prefers over the yaml's
#    bag_path. The bag name gives CLIC's output name: <out_dir>/data/<sequence>_LIC_30_4_odom_NNNN.txt.
# 3. The working directory is <out_dir>/logs/clic, so CLIC's glog files (FLAGS_log_dir = "./log") land in
#    <out_dir>/logs/clic/log/.
set -u

[ $# -ge 3 ] || { echo "usage: clic_offline.sh <out_dir> <input_bag> <converter options> -- <node command>" >&2; exit 2; }
out_dir="$1"
input="$2"
shift 2
conv=()
while [ $# -gt 0 ] && [ "$1" != -- ]; do
    conv+=("$1")
    shift
done
[ "${1:-}" = -- ] || { echo "clic_offline.sh: missing '--' before the node command" >&2; exit 2; }
shift

tmp_dir=/tmp/clic_input
mkdir -p "$tmp_dir"
bag="$tmp_dir/$(basename "$input")"
trap 'rm -f "$bag" "$bag.partial"' EXIT

python /opt/lvio/clic_input_bag.py "$input" "$bag" "${conv[@]}" || { echo "clic_offline.sh: input conversion failed" >&2; exit 1; }

mkdir -p "$out_dir/logs/clic/log"
cd "$out_dir/logs/clic" || exit 1
"$@" "_bag_path:=$bag"
