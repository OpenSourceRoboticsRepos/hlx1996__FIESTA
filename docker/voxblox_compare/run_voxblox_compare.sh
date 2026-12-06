#!/bin/bash
# Voxblox esdf_server on the same Cow-and-Lady portion as the FIESTA demo, then ESDF accuracy.
set -u
source /catkin_ws/devel/setup.bash
DATA=${DATA_DIR:-/data}; OUT=${OUT_DIR:-/out}; mkdir -p "$OUT"
BAG=$DATA/work/cow_partial.bag
PLAY_SECONDS=${PLAY_SECONDS:-0}; PLAY_RATE=${PLAY_RATE:-1.0}; UPDATE_ESDF_SEC=${UPDATE_ESDF_SEC:-0.1}
[ -s "$BAG" ] || { echo "[voxblox] RESULT: FAIL (no prepared bag at $BAG; run the FIESTA demo first)"; exit 1; }
LOG=$OUT/voxblox_node.log; MAP=$OUT/voxblox_cow.vxblx; rm -f "$MAP"
echo "[voxblox] host load before run: $(cut -d' ' -f1-3 /proc/loadavg)  (nproc $(nproc))"
roscore -p "$ROS_MASTER_PORT" >/dev/null 2>&1 & CORE=$!
sleep 4
roslaunch /compare/voxblox_esdf.launch update_esdf_every_n_sec:=$UPDATE_ESDF_SEC mesh_file:=$OUT/voxblox_mesh.ply > "$LOG" 2>&1 & LAUNCH=$!
for i in $(seq 60); do rosservice list 2>/dev/null | grep -q /voxblox_node/save_map && break; sleep 1; done
DUR=(); [ "$PLAY_SECONDS" != 0 ] && DUR=(-u "$PLAY_SECONDS")
rosbag play -q -r "$PLAY_RATE" "${DUR[@]}" "$BAG" \
  --topics /camera/depth_registered/points /kinect/vrpn_client/estimated_transform
echo "[voxblox] host load after play: $(cut -d' ' -f1-3 /proc/loadavg)"
sleep 5
timeout 300 rosservice call /voxblox_node/save_map "file_path: '$MAP'"
sleep 2
kill -INT $LAUNCH; wait $LAUNCH 2>/dev/null; kill -INT $CORE; wait $CORE 2>/dev/null
echo "[voxblox] pointclouds integrated: $(grep -c 'Finished integrating' "$LOG")"
echo "----- last voxblox timing table (esdf rows = per ESDF update):"
awk '/Timing/{buf=""; p=1} p{buf=buf"\n"$0} END{print buf}' "$LOG" | grep -E "^esdf|^integrate|^inserting|^ptcloud|^SM|Timing" | head -n 20
/catkin_ws/devel/lib/voxblox_esdf_eval/voxblox_esdf_eval "$MAP" 2.0 && echo "[voxblox] RESULT: PASS" || echo "[voxblox] RESULT: FAIL"
