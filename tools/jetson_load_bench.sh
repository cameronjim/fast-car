#!/usr/bin/env bash
# Jetson load bench (docs/research/PLAN_PNP.md P1): the MPPI solve time under load, on the car.
#
#   tools/jetson_load_bench.sh [--bundle DIR] [--container NAME] [--fast-mlp] [--float32-mlp]
#
# Run on the Jetson with car-stack up on the stand (cameras, LiDAR and the recorder running), no
# driving launch. It runs, inside the stack container,
#
#   ros2 run racer_planner mppi_bench --bundle DIR --samples 512 --solves 2000 --background-load
#
# and prints PASS or FAIL. The verdict is mppi_bench's own exit code at its default budget
# (--budget-ms 12, solve p99, and --field-budget-ms 3): 0 is PASS, 1 is FAIL (over budget), any
# other code is ERROR (the bench did not run). The script passes no budget, so the verdict is
# always the tool's default. --background-load adds one busy thread per CPU on top of the stack.
#
# DIR is a path inside the container; the default is the dynamics bundle of `profile:=lean`.
# Nothing here drives the car or publishes a topic: mppi_bench is an offline solver loop.
# Exit code: 0 PASS, 1 FAIL, 2 ERROR (or a bad argument).
set -euo pipefail

BUNDLE="/workspace/data/pnp/models/dyn-v0.1-2026-11-12"
CONTAINER="car-stack"
MLP_FLAGS=""
DOCKER="${DOCKER:-docker}"

usage() {
  sed -n '3,4p' "$0" | sed 's/^# \{0,1\}//'
}

while [ $# -gt 0 ]; do
  case "$1" in
    --bundle) BUNDLE="${2:?--bundle needs a directory}"; shift 2 ;;
    --container) CONTAINER="${2:?--container needs a name}"; shift 2 ;;
    --fast-mlp) MLP_FLAGS="$MLP_FLAGS --fast-mlp"; shift ;;
    --float32-mlp) MLP_FLAGS="$MLP_FLAGS --float32-mlp"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "jetson_load_bench: unknown argument $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [ "$("$DOCKER" inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" != "true" ]; then
  echo "ERROR: container $CONTAINER is not running (start car-stack with cameras, LiDAR and the recorder first)" >&2
  echo "VERDICT: ERROR"
  exit 2
fi

ROS="source /opt/ros/humble/setup.bash && source /workspace/ros_ws/install/setup.bash"

# What else is running: the bench is meant to share the CPUs with the stack. Reported, not judged.
NODES="$("$DOCKER" exec "$CONTAINER" bash -lc "$ROS && timeout 10 ros2 node list" 2>/dev/null || true)"
for want in rosbag2_recorder sllidar_node camera_usb; do
  if echo "$NODES" | grep -q "$want"; then
    echo "stack: $want running"
  else
    echo "stack: WARNING $want not in the graph (the load is lower than on a drive)"
  fi
done
echo "host load: $(uptime | sed 's/.*load average[s]*: //')"
echo "bundle: $BUNDLE; mlp flags:${MLP_FLAGS:- none}; budget: mppi_bench default (solve p99 12 ms, field p99 3 ms)"

set +e
"$DOCKER" exec "$CONTAINER" bash -lc \
  "$ROS && ros2 run racer_planner mppi_bench --bundle '$BUNDLE' --samples 512 --solves 2000 --background-load$MLP_FLAGS"
code=$?
set -e

case "$code" in
  0) echo "VERDICT: PASS (mppi_bench exit 0: every p99 within the budget)"; exit 0 ;;
  1) echo "VERDICT: FAIL (mppi_bench exit 1: a p99 over the budget)"; exit 1 ;;
  *) echo "VERDICT: ERROR (mppi_bench exit $code: the bench did not run)"; exit 2 ;;
esac
