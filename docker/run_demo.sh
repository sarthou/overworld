#!/bin/bash
# Headless Overworld demo: Xvfb + Mesa (software OpenGL), roscore, Eve's URDF,
# Ontologenius and Overworld (docker/demo.launch), then docker/check_facts.py
# feeds fake perceptions and checks the facts written into Ontologenius.
# Environment: OWDS_DEMO_OUT (output dir, default: a new temporary dir),
# OWDS_DEMO_SECONDS (perception duration, default 20), OWDS_ROBOT_X/Y.
# shellcheck disable=SC1091
source /ws/devel/setup.bash
set -u

OUT="${OWDS_DEMO_OUT:-$(mktemp -d)}"
mkdir -p "$OUT"
export OWDS_DEMO_OUT="$OUT"
export ROS_HOME="$OUT/ros"
export ROS_LOG_DIR="$OUT/ros/log"
export DISPLAY="${DISPLAY:-:99}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
echo "[demo] output directory: $OUT"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
  sleep 3
  for pid in "${PIDS[@]}"; do kill -KILL "$pid" 2>/dev/null; done
}
trap cleanup EXIT

Xvfb "$DISPLAY" -screen 0 1280x1024x24 > "$OUT/xvfb.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 1 60); do
  [ -S "/tmp/.X11-unix/X${DISPLAY#:}" ] && break
  sleep 0.5
done
if [ ! -S "/tmp/.X11-unix/X${DISPLAY#:}" ]; then
  echo "[demo] Xvfb did not start:"; cat "$OUT/xvfb.log"
  echo "[demo] RESULT: FAIL"; exit 1
fi

roslaunch /ws/demo.launch \
  robot_x:="${OWDS_ROBOT_X:-0.0}" robot_y:="${OWDS_ROBOT_Y:-0.0}" > "$OUT/overworld.log" 2>&1 &
PIDS+=($!)

echo "[demo] waiting for Overworld to subscribe to the fake perception topics ..."
for _ in $(seq 1 180); do
  if rostopic info /overworld/fake_objects_poses 2>/dev/null | grep -q "^ \* /overworld "; then
    break
  fi
  sleep 1
done
sleep 5

python3 /usr/local/bin/check_facts.py
status=$?

echo "[demo] Overworld fact updates (from its log):"
grep "\[ADD\]\|\[DELETE\]" "$OUT/overworld.log" | head -40
if grep -q "Error: signal" "$OUT/overworld.log"; then
  echo "[demo] Overworld crashed:"
  grep -A10 "Error: signal" "$OUT/overworld.log"
  status=1
fi

if [ "$status" -eq 0 ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
exit "$status"
