#!/usr/bin/env bash
# Runs the simulation test many times, each time with new random ball positions,
# then writes a success-rate report (requirement R4).
# Usage (from the workspace folder):
#   ./tests/run_many.sh        20 runs (about 40 minutes)
#   ./tests/run_many.sh 3      a quick try with 3 runs
set -u

RUNS="${1:-20}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BATCH_DIR="$WS_DIR/test_logs/batch_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$BATCH_DIR"
echo "[batch] $RUNS runs. Results go to $BATCH_DIR"

for i in $(seq 1 "$RUNS"); do
  RUN_DIR="$BATCH_DIR/run_$(printf %02d "$i")"
  mkdir -p "$RUN_DIR"
  START=$(date +%s)
  LOG_DIR="$RUN_DIR" "$SCRIPT_DIR/run_sim_test.sh" > "$RUN_DIR/console.txt" 2>&1
  CODE=$?
  case $CODE in
    0) RESULT="PASS" ;;
    1) RESULT="FAIL" ;;
    *) RESULT="SETUP ERROR" ;;
  esac
  echo "[batch] Run $i of $RUNS: $RESULT ($(( $(date +%s) - START )) s)"
  sleep 5   # let Gazebo close completely before the next run
done

python3 "$SCRIPT_DIR/make_report.py" "$BATCH_DIR"