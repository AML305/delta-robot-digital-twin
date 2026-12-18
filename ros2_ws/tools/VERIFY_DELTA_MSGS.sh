#!/usr/bin/env bash
set -eo pipefail

WS="$HOME/ros2_ws"
source "$WS/install/setup.bash"

echo "============================================================"
echo "VERIFY delta_msgs CONTINUOUS-CYCLE INTERFACE"
echo "============================================================"

ros2 pkg prefix delta_msgs
echo
ros2 interface show delta_msgs/msg/DigitalTwinState

echo
echo "============================================================"
echo "FIELD CHECK"
echo "============================================================"

TEXT="$(ros2 interface show delta_msgs/msg/DigitalTwinState)"

for f in cycle_id cycle_done_id cycle_start_us cycle_finish_us; do
  echo "$TEXT" | grep -Eq "^[[:space:]]*(uint32|uint64)[[:space:]]+$f$" \
    && echo "PASS: $f" \
    || { echo "FAIL: $f"; exit 1; }
done

echo
echo "VERIFY delta_msgs: PASS"
