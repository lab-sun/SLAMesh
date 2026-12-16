#!/bin/bash
# Headless SLAMesh demo: KITTI odometry sequence $SEQ (default 04) with the upstream config/$CONFIG.yaml
# (kitti_odometry = benchmark settings, default; kitti_meshing = full-cover mesh, also writes $RESULT_DIR/<seq>_mesh.ply),
# then the KITTI odometry metric of the written ${SEQ}_pred.txt. Prints "[demo] RESULT: PASS|FAIL".
set -uo pipefail
DATA=${DATA:-/data}
SEQ=${SEQ:-04}
CONFIG=${CONFIG:-kitti_odometry}
MAX_TRANS_ERR=${MAX_TRANS_ERR:-1.5}
RESULT_DIR=${RESULT_DIR:-$(mktemp -d)}
HERE=$(cd "$(dirname "$0")" && pwd)
source /slamesh_ws/devel/setup.bash
export ROS_HOME=${ROS_HOME:-$(mktemp -d)}

if [ "$SEQ" = "04" ]; then DATA=$DATA "$HERE/fetch_kitti04.sh" || { echo "[demo] RESULT: FAIL (no data)"; exit 1; }; fi
nscan=$(ls "$DATA/sequences/$SEQ/velodyne" 2>/dev/null | wc -l)
echo "[demo] SLAMesh ($CONFIG.yaml) on KITTI seq $SEQ: $nscan scans, results in $RESULT_DIR (CPUs visible: $(nproc))"
mkdir -p "$RESULT_DIR"
start=$(date +%s)
# roslaunch starts its own master and exits when the node (required="true") has finished
roslaunch "$HERE/slamesh_kitti_demo.launch" seq:=/"$SEQ" data_path:="$DATA/sequences" \
  result_path:="$RESULT_DIR/kitti" config:="$CONFIG" > "$RESULT_DIR/slamesh.log" 2>&1
end=$(date +%s)
grep -E "^(TIME ALL STEPS|TRJ LENGTH|time_average|time_gp|time_compute_rt|time_update) *:" "$RESULT_DIR/slamesh.log" | sed 's/^/[slamesh] /'
steps=$(grep -c "^===STEP" "$RESULT_DIR/slamesh.log")
echo "[demo] SLAMesh processed $steps scan-to-map steps in $((end - start)) s wall time"
pred="$RESULT_DIR/${SEQ}_pred.txt"
if [ ! -s "$pred" ]; then
  tail -20 "$RESULT_DIR/slamesh.log"; echo "[demo] RESULT: FAIL (no $pred)"; exit 1
fi
echo "[demo] trajectory: $pred ($(wc -l < "$pred") poses); report: $(ls "$RESULT_DIR"/*_report.txt 2>/dev/null)"
mesh="$RESULT_DIR/${SEQ}_mesh.ply"
if [ -s "$mesh" ]; then
  echo "[demo] mesh map: $mesh ($(sed -n 's/^element face //p' "$mesh") triangles, $(du -h "$mesh" | cut -f1))"
fi
if [ ! -s "$DATA/poses/$SEQ.txt" ]; then echo "[demo] RESULT: PASS (no ground truth to evaluate)"; exit 0; fi
out=$(python3 "$HERE/eval_kitti.py" "$pred" "$DATA/poses/$SEQ.txt") || { echo "[demo] RESULT: FAIL (eval)"; exit 1; }
echo "$out" | grep "^\[eval\]"
err=$(echo "$out" | sed -n 's/^TRANS_ERR=//p')
npose=$(wc -l < "$pred")
if awk -v e="$err" -v m="$MAX_TRANS_ERR" -v p="$npose" -v n="$nscan" 'BEGIN { exit !(e != "" && e + 0 < m + 0 && p + 1 >= n) }'; then
  echo "[demo] RESULT: PASS (seq $SEQ translation error $err % < $MAX_TRANS_ERR %)"
else
  echo "[demo] RESULT: FAIL (seq $SEQ translation error $err %)"; exit 1
fi
