#!/usr/bin/env bash
# Headless DopplerTrack demo: synthetic FMCW sequence -> publisher/detector/tracker -> MOTA eval.
set -u
PKG=/catkin_ws/src/dopplertrack
PORT=${ROS_MASTER_PORT:-11384}
FRAMES=${DEMO_FRAMES:-60}
MIN_MOTA=${DEMO_MIN_MOTA:-0.3}
DEMO=/demo
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:${PORT}

rm -rf ${DEMO}; mkdir -p ${DEMO}
cp -r ${PKG}/eval ${DEMO}/eval
rm -rf ${DEMO}/eval/output/*.json ${DEMO}/eval/output/out ${DEMO}/eval/tmp

echo "[demo] generating synthetic FMCW LiDAR sequence (${FRAMES} frames)"
python3 ${PKG}/docker/gen_synthetic.py --out ${DEMO} --frames ${FRAMES} | tail -n 3 || exit 1

roscore -p ${PORT} > /tmp/roscore.log 2>&1 &
sleep 4
echo "[demo] running publisher_node -> detector_node -> tracker_node"
roslaunch -p ${PORT} ${PKG}/docker/demo_synthetic.launch > ${DEMO}/roslaunch.log 2>&1 &
LPID=$!
for i in $(seq 1 120); do
  n=$(ls ${DEMO}/eval/output/*.json 2>/dev/null | wc -l)
  [ "$n" -ge "${FRAMES}" ] && break
  sleep 1
done
sleep 2
kill -INT ${LPID} 2>/dev/null; wait ${LPID} 2>/dev/null
pkill -f roscore 2>/dev/null; pkill -f rosmaster 2>/dev/null

NJ=$(ls ${DEMO}/eval/output/*.json | wc -l)
echo "[demo] tracker wrote ${NJ}/${FRAMES} frame JSON files (SUSTechPOINTS format)"
grep -E "Frame processed in" ${DEMO}/roslaunch.log | awk '{gsub(/[^0-9]/,"",$(NF-1)); s+=$(NF-1); c++} END {if(c) printf "[demo] detector: %d frames, mean %.1f ms/frame\n", c, s/c}'
grep -E "output boxes num" ${DEMO}/roslaunch.log | tail -n 3
echo "[demo] sample tracker output (frame 30):"
python3 - <<PY
import json
for o in json.load(open("${DEMO}/eval/output/000030.json")):
    p=o["psr"]; print("   id=%s %-10s x=%7.2f y=%6.2f  l=%.2f w=%.2f  speed=%.2f" % (o["obj_id"], o["obj_type"], p["position"]["x"], p["position"]["y"], p["scale"]["x"], p["scale"]["y"], p["velocity"]["speed"]))
PY

cd ${DEMO}/eval
python3 ${PKG}/docker/eval_synthetic.py Synthetic ${FRAMES} 2>&1 | tee ${DEMO}/eval.log
MOTA=$(python3 - <<PY
import re
txt=open("${DEMO}/eval.log").read().split("[Result]")[-1].splitlines()
hdr=[l for l in txt if "MOTA" in l]
row=[l for l in txt if l.strip().startswith("Synthetic")]
if hdr and row:
    h=hdr[0].split(); r=row[0].split()[1:]
    v=r[h.index("MOTA")]
    print(float(v.rstrip("%"))/100 if v.endswith("%") else float(v))
else:
    print("nan")
PY
)
echo "[demo] MOTA=${MOTA} (threshold ${MIN_MOTA})"
if [ "${NJ}" -ge "${FRAMES}" ] && python3 -c "import sys; sys.exit(0 if float('${MOTA}')>=${MIN_MOTA} else 1)"; then
  echo "[demo] RESULT: PASS"; exit 0
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
