#!/usr/bin/env bash
# Jetson load bench (docs/research/PLAN_PNP2.md P2): the MPPI solve time the car really gets.
#
#   tools/jetson_load_bench.sh [--bundle DIR] [--container NAME] [--samples 512] [--solves 3000]
#     [--repeats 3] [--label TEXT] [--threads 1] [--pin CPUS] [--exact-mlp] [--no-k6] [--no-rt]
#     [--stress N]
#
# Run on the Jetson with car-stack up on the stand (cameras, LiDAR and the recorder running) and NO
# driving launch: the script refuses while a planner is in the graph. By default it measures what
# the planner does on a drive, not a worst case:
#   * under SCHED_FIFO 40 (chrt -f 40, the planner's priority in config/scheduling.yaml);
#   * duty-cycled: one solve per 20 ms release (mppi_bench --period-ms 20), as the 50 Hz timer;
#   * the prototype profile: dyn-v0.11 with the fast float32 MLP, and the D v1 K6 planner
#     parameters (gate barrier on), read from pnp.launch.py's DV1_VARIANTS, not copied here;
#   * the scenes with the gate and the lap profile, plus the planner's own solve() path;
#   * no synthetic load: the stack's sensors and recorder are the load.
# --stress N adds N busy threads (the old --background-load), labelled as an overload diagnostic.
# --threads N splits each solve across N threads (PLAN_PNP2 P3, planner parameter solve_threads);
# --pin CPUS (3 or 2,3,4) pins the bench and its threads. --no-rt runs SCHED_OTHER; --no-k6 leaves the planner parameters at the solver defaults;
# --exact-mlp drops --fast-mlp --float32-mlp. --fast-mlp and --float32-mlp are accepted (default).
#
# PASS needs every repeat to exit 0 from mppi_bench with --max-over-15 0: every scene's solve p99
# within 12 ms and no solve over 15 ms (where the planner halves its samples), plus the free-space
# field build p99 within 3 ms. Each repeat's JSON and the host facts (top, sched_rt_runtime_us,
# thermal zones, the bundle's file hashes) are written under /workspace/data/bench/<stamp>-<label>/
# in the container. Run it once with USB cameras only and once with USB + CSI (--label usb,
# --label usb+csi) and write the table to docs/notes/.
# Nothing here drives the car or publishes a topic: mppi_bench is an offline solver loop.
# Exit code: 0 PASS, 1 FAIL, 2 ERROR (or a bad argument).
set -euo pipefail

BUNDLE="/workspace/data/pnp/models/dyn-v0.11-2026-12-01"
CONTAINER="car-stack"
SAMPLES=512
SOLVES=3000
REPEATS=3
LABEL="stand"
PIN=""
THREADS=1
MLP_FLAGS=" --fast-mlp --float32-mlp"
K6=1
RT=1
STRESS=0
DOCKER="${DOCKER:-docker}"

usage() {
  sed -n '3,6p' "$0" | sed 's/^# \{0,1\}//'
}

int_arg() {
  case "$2" in
    ''|*[!0-9]*) echo "jetson_load_bench: $1 needs a whole number, got '$2'" >&2; exit 2 ;;
  esac
}

while [ $# -gt 0 ]; do
  case "$1" in
    --bundle) BUNDLE="${2:?--bundle needs a directory}"; shift 2 ;;
    --container) CONTAINER="${2:?--container needs a name}"; shift 2 ;;
    --samples) int_arg "$1" "${2:-}"; SAMPLES="$2"; shift 2 ;;
    --solves) int_arg "$1" "${2:-}"; SOLVES="$2"; shift 2 ;;
    --repeats) int_arg "$1" "${2:-}"; REPEATS="$2"; shift 2 ;;
    --label)
      LABEL="${2:?--label needs text}"
      case "$LABEL" in *[!A-Za-z0-9+._-]*) echo "jetson_load_bench: --label: letters, digits and + . _ - only" >&2; exit 2 ;; esac
      shift 2 ;;
    --pin)
      PIN="${2:-}"
      case "$PIN" in ''|,*|*,|*,,*|*[!0-9,]*) echo "jetson_load_bench: --pin needs a CPU list such as 3 or 2,3,4" >&2; exit 2 ;; esac
      shift 2 ;;
    --threads) int_arg "$1" "${2:-}"; THREADS="$2"; shift 2 ;;
    --stress) int_arg "$1" "${2:-}"; STRESS="$2"; shift 2 ;;
    --exact-mlp) MLP_FLAGS=""; shift ;;
    --fast-mlp|--float32-mlp) shift ;;
    --no-k6) K6=0; shift ;;
    --no-rt) RT=0; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "jetson_load_bench: unknown argument $1" >&2; usage >&2; exit 2 ;;
  esac
done
if [ "$REPEATS" -lt 1 ] || [ "$SOLVES" -lt 1 ] || [ "$THREADS" -lt 1 ]; then
  echo "jetson_load_bench: --repeats, --solves and --threads must be at least 1" >&2
  exit 2
fi

if [ "$("$DOCKER" inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" != "true" ]; then
  echo "ERROR: container $CONTAINER is not running (start car-stack with cameras, LiDAR and the recorder first)" >&2
  echo "VERDICT: ERROR"
  exit 2
fi

ROS="source /opt/ros/humble/setup.bash && source /workspace/ros_ws/install/setup.bash"
in_container() { "$DOCKER" exec "$CONTAINER" bash -lc "$1"; }

# A live planner competes for the same core at the same priority: the numbers would be neither the
# bench's nor the drive's.
NODES="$(in_container "$ROS && timeout 10 ros2 node list" 2>/dev/null || true)"
if echo "$NODES" | grep -q "mppi_planner"; then
  echo "ERROR: a planner is running (mppi_planner in the graph); stop the driving launch first" >&2
  echo "VERDICT: ERROR"
  exit 2
fi
for want in rosbag2_recorder sllidar_node camera_usb camera_csi; do
  if echo "$NODES" | grep -q "$want"; then
    echo "stack: $want running"
  else
    echo "stack: $want not in the graph"
  fi
done

PARAMS=""
if [ "$K6" = 1 ]; then
  # The K6 planner parameters, from the launch file itself (one source).
  PARAMS="$(in_container "$ROS && python3 - <<'EOF'
import importlib.util
spec = importlib.util.spec_from_file_location('pnp_launch', '/workspace/ros_ws/src/racer_bringup/launch/pnp.launch.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
for k, v in m.DV1_VARIANTS['K6'][1].items():
    v = str(v).lower() if isinstance(v, bool) else v
    print(f' --mppi-param {k}={v}', end='')
EOF")" || { echo "ERROR: could not read the K6 parameters from pnp.launch.py" >&2; echo "VERDICT: ERROR"; exit 2; }
fi

STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="/workspace/data/bench/${STAMP}-${LABEL}"
CHRT=""
[ "$RT" = 1 ] && CHRT="chrt -f 40 "
PIN_FLAG=""
[ -n "$PIN" ] && PIN_FLAG=" --pin $PIN"
STRESS_FLAG=""
[ "$STRESS" -gt 0 ] && STRESS_FLAG=" --background-threads $STRESS"

in_container "mkdir -p '$OUT' && {
  echo '# jetson_load_bench $STAMP label $LABEL'
  echo 'bundle: $BUNDLE samples $SAMPLES threads $THREADS solves $SOLVES repeats $REPEATS rt $RT k6 $K6 stress $STRESS pin ${PIN:-none} mlp:${MLP_FLAGS:- exact}'
  echo '## sched_rt_runtime_us'; cat /proc/sys/kernel/sched_rt_runtime_us 2>/dev/null || echo unknown
  echo '## thermal (millidegrees C)'
  for z in /sys/class/thermal/thermal_zone*; do echo \"\$(cat \$z/type 2>/dev/null) \$(cat \$z/temp 2>/dev/null)\"; done
  echo '## bundle sha256'; (cd '$BUNDLE' && find . -type f | sort | xargs sha256sum)
  echo '## top'; top -b -n 1 | head -25
} > '$OUT/host.txt' 2>&1" || true
echo "bench: label $LABEL; bundle $BUNDLE; samples $SAMPLES; threads $THREADS; solves $SOLVES x $REPEATS; rt $([ "$RT" = 1 ] && echo 'FIFO 40' || echo off); period 20 ms; k6 $([ "$K6" = 1 ] && echo on || echo off); mlp:${MLP_FLAGS:- exact}; stress $STRESS"
[ "$STRESS" -gt 0 ] && echo "bench: OVERLOAD DIAGNOSTIC ($STRESS busy threads): not the car's load"
echo "bench: output $OUT (in the container)"

worst=0
for r in $(seq 1 "$REPEATS"); do
  echo "=== repeat $r of $REPEATS"
  set +e
  in_container "$ROS && ${CHRT}ros2 run racer_planner mppi_bench --bundle '$BUNDLE' --samples $SAMPLES --solves $SOLVES --threads $THREADS --period-ms 20 --scenes lap --max-over-15 0 --report-json '$OUT/repeat-$r.json'$MLP_FLAGS$PARAMS$PIN_FLAG$STRESS_FLAG"
  code=$?
  set -e
  case "$code" in
    0) ;;
    1) [ "$worst" -lt 1 ] && worst=1 ;;
    *) worst=2 ;;
  esac
done
in_container "{ echo '## top after'; top -b -n 1 | head -25; for z in /sys/class/thermal/thermal_zone*; do echo \"\$(cat \$z/type 2>/dev/null) \$(cat \$z/temp 2>/dev/null)\"; done; } >> '$OUT/host.txt' 2>&1" || true

case "$worst" in
  0) echo "VERDICT: PASS (every repeat: solve p99 within 12 ms, no solve over 15 ms, field p99 within 3 ms)"; exit 0 ;;
  1) echo "VERDICT: FAIL (a repeat had a p99 over 12 ms or a solve over 15 ms; see $OUT)"; exit 1 ;;
  *) echo "VERDICT: ERROR (mppi_bench did not run in a repeat)"; exit 2 ;;
esac
