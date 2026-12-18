#!/usr/bin/env bash
# One-command simulation test.
# Starts Gazebo (no window), MoveIt (no RViz), vision and the task manager,
# puts the balls at random spots, waits for the robot to sort them,
# then prints PASS or FAIL.
#
# Usage (from the workspace folder):
#   ./tests/run_sim_test.sh                  random ball positions
#   SEED=1234 ./tests/run_sim_test.sh        repeat the layout of an earlier run
#   RANDOM_BALLS=0 ./tests/run_sim_test.sh   balls at their usual spots
set -u

# ===================== CHANGE THESE TO MATCH YOUR PROJECT =====================
LAUNCH_CMD="ros2 launch arm_bringup bringup.launch.py headless:=true use_rviz:=false"
TIMEOUT_S="${TIMEOUT_S:-300}"   # maximum seconds for one run (can be set from outside)
DONE_PATTERN="DONE"  # text your task manager logs when every ball is sorted
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
LOG_DIR="${LOG_DIR:-$WS_DIR/test_logs/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$LOG_DIR"

set +u   # ROS setup files use variables that may not exist, so relax the rule
source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

# A separate ROS "channel", so the test never talks to other ROS programs.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="$LOG_DIR/ros"
export PYTHONUNBUFFERED=1     # write Python node logs to the file immediately
export RCUTILS_LOGGING_BUFFERED_STREAM=0

echo "[test] Logs: $LOG_DIR"

# Random ball positions (the same SEED always gives the same positions)
if [ "${RANDOM_BALLS:-1}" = "1" ]; then
  SEED="${SEED:-$RANDOM}"
  POSITIONS="$(python3 "$SCRIPT_DIR/random_positions.py" --seed "$SEED")" || exit 2
  LAUNCH_CMD="$LAUNCH_CMD ball_positions:=$POSITIONS"
  echo "[test] Seed: $SEED   Ball positions: $POSITIONS"
  echo "seed=$SEED positions=$POSITIONS" > "$LOG_DIR/ball_positions.txt"
fi

echo "[test] Starting: $LAUNCH_CMD"

# Start everything in its own process group, so we can stop all of it at the end.
setsid bash -c "$LAUNCH_CMD" > "$LOG_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  echo "[test] Stopping the simulation..."
  kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  for _ in $(seq 1 10); do
    kill -0 -- -"$LAUNCH_PID" 2>/dev/null || return
    sleep 1
  done
  kill -KILL -- -"$LAUNCH_PID" 2>/dev/null
}
trap cleanup EXIT

python3 "$SCRIPT_DIR/check_sorting.py" \
  --log "$LOG_DIR/launch.log" \
  --timeout "$TIMEOUT_S" \
  --done-pattern "$DONE_PATTERN" \
  --out "$LOG_DIR/result.json"
RESULT=$?

echo "[test] Details saved in $LOG_DIR/result.json"
exit $RESULT