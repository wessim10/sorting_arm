#!/usr/bin/env bash
# R1 camera test (one command): starts Gazebo (no window) and the vision only,
# places the balls at random spots several times, and checks that the camera
# sees every ball within 1 cm of its true position. The arm never moves.
# Usage (from the workspace folder):
#   ./tests/camera_test.sh        10 layouts (about 3 minutes)
#   ./tests/camera_test.sh 3      a quick try
set -u

LAYOUTS="${1:-10}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
LOG_DIR="$WS_DIR/test_logs/camera_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

set +u   # ROS setup files use variables that may not exist, so relax the rule
source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="$LOG_DIR/ros"
export PYTHONUNBUFFERED=1

echo "[camera] Logs: $LOG_DIR"
START_CMD="ros2 launch arm_gazebo sim.launch.py headless:=true &
ros2 run arm_vision ball_detector --ros-args -p use_sim_time:=true &
wait"
setsid bash -c "$START_CMD" > "$LOG_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  echo "[camera] Stopping the simulation..."
  kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  for _ in $(seq 1 10); do
    kill -0 -- -"$LAUNCH_PID" 2>/dev/null || return
    sleep 1
  done
  kill -KILL -- -"$LAUNCH_PID" 2>/dev/null
}
trap cleanup EXIT

python3 "$SCRIPT_DIR/camera_accuracy.py" --layouts "$LAYOUTS" | tee "$LOG_DIR/result.txt"
exit "${PIPESTATUS[0]}"