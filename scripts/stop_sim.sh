#!/usr/bin/env bash
# Stop every simulation, MoveIt and bridge process from earlier runs.
pkill -f "ros2 launch"
pkill -f "gz sim"; pkill -f gz-sim; pkill -f gzserver
pkill -f move_group; pkill -f rviz2
pkill -f parameter_bridge; pkill -f robot_state_publisher
pkill -f controller_manager; pkill -f spawner
sleep 3
left=$(pgrep -af "gz|move_group|rviz2|parameter_bridge|robot_state_publisher|spawner")
if [ -n "$left" ]; then
  echo "Still running (stop with kill -9 <number>):"
  echo "$left" | cut -c1-120
else
  echo "All stopped."
fi
ros2 daemon stop > /dev/null 2>&1
