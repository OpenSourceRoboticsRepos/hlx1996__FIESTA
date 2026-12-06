#!/bin/bash
# FIESTA headless demo on a portion of the Cow-and-Lady bag (dataset used in the README).
set -u
source /catkin_ws/devel/setup.bash
DATA=${DATA_DIR:-/data}; OUT=${OUT_DIR:-/out}; mkdir -p "$OUT"
BAG_URL=${BAG_URL:-https://www.research-collection.ethz.ch/server/api/core/bitstreams/bfb68f88-fcb2-4e09-aa53-434d9162cef5/content}
BAG_BYTES=${BAG_BYTES:-1500000000}
PLAY_SECONDS=${PLAY_SECONDS:-0}; PLAY_RATE=${PLAY_RATE:-1.0}; UPDATE_ESDF_SEC=${UPDATE_ESDF_SEC:-0.1}
BAG=$DATA/work/cow_partial.bag

echo "[demo] step 1/2: prepare Cow-and-Lady bag (first $BAG_BYTES bytes of the 4.8 GB data.bag)"
if [ ! -s "$BAG" ]; then
  mkdir -p "$DATA/work"; RAW=$DATA/cow_partial.bag
  if [ ! -s "$RAW" ] || [ "$(stat -c %s "$RAW")" -lt "$BAG_BYTES" ]; then
    curl -fL -r 0-$((BAG_BYTES-1)) -o "$RAW" "$BAG_URL" || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
  fi
  # Truncated bag: zero index_pos, then rebuild the index from the complete chunks.
  python3 /catkin_ws/src/fiesta/docker/unindex_bag.py "$RAW"
  rosbag reindex --output-dir "$DATA/work" "$RAW" 2>&1 | tr "\r" "\n" | tail -n 2
  # bz2 on-the-fly decompression plays ~3x slower than real time: decompress once (~8.9 GB).
  rosbag decompress "$BAG" 2>&1 | tr "\r" "\n" | tail -n 1 && rm -f "$DATA/work/cow_partial.orig.bag"
fi
rosbag info "$BAG" | grep -E "duration|messages|depth_registered|estimated_transform"

echo "[demo] step 2/2: FIESTA on the bag (PLAY_SECONDS=$PLAY_SECONDS (0=all), rate $PLAY_RATE, ESDF update every $UPDATE_ESDF_SEC s, 5 cm voxels)"
echo "[demo] host load before run: $(cut -d' ' -f1-3 /proc/loadavg)  (nproc $(nproc))"
LOG=$OUT/fiesta_node.log
roscore -p "$ROS_MASTER_PORT" >/dev/null 2>&1 & CORE=$!
sleep 4
roslaunch /catkin_ws/src/fiesta/docker/cow_and_lady_headless.launch \
    update_esdf_every_n_sec:=$UPDATE_ESDF_SEC > "$LOG" 2>&1 & LAUNCH=$!
for i in $(seq 60); do rostopic list 2>/dev/null | grep -q /fiesta/ESDFMap/slice && break; sleep 1; done
DUR=(); [ "$PLAY_SECONDS" != 0 ] && DUR=(-u "$PLAY_SECONDS")
rosbag play -q -r "$PLAY_RATE" "${DUR[@]}" "$BAG" \
  --topics /camera/depth_registered/points /kinect/vrpn_client/estimated_transform
echo "[demo] host load after play: $(cut -d' ' -f1-3 /proc/loadavg)"
sleep 3
# SIGINT -> fiesta_eval runs a final ESDF update, prints timings and the accuracy check.
kill -INT $(pgrep -f devel/lib/fiesta/fiesta_eval) 2>/dev/null
for i in $(seq 300); do pgrep -f devel/lib/fiesta/fiesta_eval >/dev/null || break; sleep 1; done
kill -INT $LAUNCH 2>/dev/null; wait $LAUNCH 2>/dev/null; kill -INT $CORE; wait $CORE 2>/dev/null

echo "----- FIESTA per-update ESDF timing distribution (from log):"
python3 - "$LOG" <<'PY'
import re, sys
# timing table rows: "UpdateESDF  <count>  (<mean> +- <stddev>) [<min>,<max>]"
rows = [l for l in open(sys.argv[1], errors='ignore') if l.strip().startswith(('UpdateESDF', 'raycasting'))]
for tag in ('raycasting', 'UpdateESDF'):
    r = [l for l in rows if l.strip().startswith(tag)]
    if r: print('  last', r[-1].rstrip())
PY
grep -c "Pointcloud Size" "$LOG" | sed 's/^/[demo] frames received (synchronized with pose): /'
grep -E "^\[eval\]|^UpdateESDF|^raycasting|^SM Timing" "$LOG" | tail -n 8
if grep -q "\[eval\] ACCURACY FIESTA" "$LOG" && [ "$(grep -c 'Pointcloud Size' "$LOG")" -gt 0 ]; then
  echo "[demo] RESULT: PASS"; exit 0
else
  tail -n 30 "$LOG"; echo "[demo] RESULT: FAIL"; exit 1
fi
