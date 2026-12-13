# sorting_arm
Simulated ROS 2 robot arm that sorts red and green balls into matching boxes (Gazebo, MoveIt 2, OpenCV)

## Running the sorting task

In separate terminals (inside the Docker image, workspace built and sourced):

```bash
ros2 launch arm_gazebo sim.launch.py                # Gazebo, arm, controllers, camera
ros2 launch arm_moveit_config moveit_gz.launch.py   # MoveIt move_group + RViz
ros2 run arm_vision ball_detector                   # red / green ball detection
ros2 launch arm_task_manager task_manager.launch.py # sorting state machine
```

The task manager waits for MoveIt, the gripper controller and `/joint_states`,
then starts on its own. Watch progress with `ros2 topic echo /task_manager/state`
and start it again after it finishes with
`ros2 service call /task_manager/start std_srvs/srv/Trigger`.
Tuning (heights, box positions, retries, timeouts) is in
`src/arm_task_manager/config/task_manager.yaml`.
