#!/bin/bash
# launch-prefix of MINS's bag node in the LVIO benchmark (see algorithms/MINS/NOTES.md):
#
#   mins_offline.sh <out_dir> <input_bag> [<mins_input_bag.py options...>] -- <node command...>
#
# 1. With converter options (BUNKER): mins_input_bag.py writes /tmp/mins_input/<input bag name>, with the topics
#    MINS reads and the IMU scaled (inside the container; removed again at the end). Without them (COCO) the
#    common bag is read as it is.
# 2. The node runs on that bag: '_sys_path_bag:=' sets its ~sys_path_bag parameter, which overrides the yaml's
#    sys/path_bag (ov_core's YamlParser reads the ROS parameter <section>_<key> first).
# 3. After the node exits, <out_dir>/trajectory_tum.txt gets the first 8 columns of MINS's trajectory file
#    <out_dir>/trajectory.txt: 't px py pz qx qy qz qw' (TUM, see NOTES.md); the other 12 columns are its
#    covariance. The exit status is the node's.
set -u

[ $# -ge 3 ] || { echo "usage: mins_offline.sh <out_dir> <input_bag> [converter options] -- <node command>" >&2; exit 2; }
out_dir="$1"
input="$2"
shift 2
conv=()
while [ $# -gt 0 ] && [ "$1" != -- ]; do
    conv+=("$1")
    shift
done
[ "${1:-}" = -- ] || { echo "mins_offline.sh: missing '--' before the node command" >&2; exit 2; }
shift

bag="$input"
if [ ${#conv[@]} -gt 0 ]; then
    tmp_dir=/tmp/mins_input
    mkdir -p "$tmp_dir"
    bag="$tmp_dir/$(basename "$input")"
    trap 'rm -f "$bag" "$bag.partial"' EXIT
    python3 /opt/lvio/mins_input_bag.py "$input" "$bag" "${conv[@]}" || { echo "mins_offline.sh: input conversion failed" >&2; exit 1; }
fi

# roslaunch stops the node by signalling its process group; let the node handle it and still write the TUM file.
trap ':' INT TERM
"$@" "_sys_path_bag:=$bag" &
node=$!
while :; do
    wait "$node"
    status=$?
    kill -0 "$node" 2>/dev/null && continue   # wait returned because of a trapped signal: keep waiting
    if [ "$status" -gt 128 ]; then            # the node may have exited during the interrupted wait
        wait "$node" 2>/dev/null
        rc=$?
        [ "$rc" -ne 127 ] && status=$rc
    fi
    break
done

traj="$out_dir/trajectory.txt"
if [ -s "$traj" ]; then
    awk '!/^#/ && NF >= 8 { print $1, $2, $3, $4, $5, $6, $7, $8 }' "$traj" > "$out_dir/trajectory_tum.txt"
    echo "mins_offline.sh: $(wc -l < "$out_dir/trajectory_tum.txt") poses -> trajectory_tum.txt"
else
    echo "mins_offline.sh: MINS wrote no trajectory ($traj)" >&2
fi
exit "$status"
