#!/bin/bash
# Node of the lvio_okvis2x package (LVIO benchmark, see algorithms/OKVIS2-X/NOTES.md): runs OKVIS2-X on one
# common bag, offline.
#
#   okvis2x_offline.sh <out_dir> <input_bag> <okvis2.yaml> <se2.yaml> <bag_to_okvis2x.py options...>
#
# (roslaunch appends __name:= / __log:= arguments: ignored.)
# 1. bag_to_okvis2x.py writes the bag as OKVIS2-X's extended EuRoC folder in /tmp/okvis2x_input (inside the
#    container; removed again at the end).
# 2. okvis2x_app_synchronous runs on it (README: OMP_NUM_THREADS set, as its launch files do) and writes its
#    outputs to <out_dir>/okvis2x/ (the trailing '/' matters: the app appends "submaps.png" without one).
# 3. okvis2x_outputs.py writes <out_dir>/okvis2x_*trajectory_tum.txt and <out_dir>/okvis2x_map.pcd.
# The exit status is the app's (1 if the conversion fails).
set -u

args=()
for a in "$@"; do
    case "$a" in __*:=*) ;; *) args+=("$a") ;; esac
done
[ ${#args[@]} -ge 4 ] || { echo "usage: okvis2x_offline.sh <out_dir> <input_bag> <okvis2.yaml> <se2.yaml> [converter options]" >&2; exit 2; }
out_dir="${args[0]}"
input="${args[1]}"
okvis_cfg="${args[2]}"
se_cfg="${args[3]}"
conv=("${args[@]:4}")

here="$(cd "$(dirname "$0")" && pwd)"
app=/opt/okvis2x/build/okvis2x_app_synchronous
data=/tmp/okvis2x_input
res="$out_dir/okvis2x/"

app_pid=""
# roslaunch stops the node with SIGINT (then SIGTERM): stop the app, which has no graceful shutdown of its own.
on_signal() {
    echo "okvis2x_offline.sh: interrupted" >&2
    [ -n "$app_pid" ] && kill -INT "$app_pid" 2>/dev/null
    interrupted=1
}
interrupted=0
trap on_signal INT TERM
trap 'rm -rf "$data"' EXIT

rm -rf "$data"
mkdir -p "$res"
echo "okvis2x_offline.sh: converting $input -> $data"
python3 "$here/bag_to_okvis2x.py" "$input" "$data" "${conv[@]}" & conv_pid=$!
wait "$conv_pid"; st=$?
if [ "$interrupted" = 1 ]; then kill "$conv_pid" 2>/dev/null; wait "$conv_pid" 2>/dev/null; exit 130; fi
[ "$st" -eq 0 ] || { echo "okvis2x_offline.sh: input conversion failed ($st)" >&2; exit 1; }
du -sh "$data" | sed 's/^/okvis2x_offline.sh: input folder /'

echo "okvis2x_offline.sh: OMP_NUM_THREADS=2 $app $okvis_cfg $se_cfg $data/ $res"
OMP_NUM_THREADS=2 "$app" "$okvis_cfg" "$se_cfg" "$data/" "$res" &
app_pid=$!
while :; do
    wait "$app_pid"
    status=$?
    kill -0 "$app_pid" 2>/dev/null && continue   # wait returned because of a trapped signal: keep waiting
    if [ "$status" -gt 128 ]; then            # the app may have exited during the interrupted wait
        wait "$app_pid" 2>/dev/null
        rc=$?
        [ "$rc" -ne 127 ] && status=$rc
    fi
    break
done
app_pid=""
echo "okvis2x_offline.sh: okvis2x_app_synchronous exited with status $status"

python3 "$here/okvis2x_outputs.py" "$res" "$out_dir" || echo "okvis2x_offline.sh: output conversion failed" >&2
[ "$interrupted" = 1 ] && exit 130
exit "$status"
