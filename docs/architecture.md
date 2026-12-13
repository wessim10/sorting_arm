# Architecture: Sorting Robot Arm

## 1. System diagram

```mermaid
flowchart LR
    CAM[Simulated Camera<br/>Gazebo] -->|/camera/image_raw| VIS[Vision Node<br/>arm_vision]
    VIS -->|/vision/red_balls<br/>/vision/green_balls| TM[Task Manager<br/>state machine]
    TM -->|pick / place goals| MOVE[Motion Planner<br/>MoveIt 2]
    TM -->|open / close| GRIP[Gripper Controller]
    MOVE -->|joint trajectories| CTRL[ros2_control]
    GRIP --> CTRL
    CTRL --> ARM[Robot Arm<br/>Gazebo]
    ARM -->|/joint_states| MOVE
```

## 2. State machine

Implemented in `arm_task_manager/state_machine.py` (pure Python, unit tested)
and driven by the `task_manager` node at 10 Hz.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SCAN: scene ready, gripper open, arm home
    SCAN --> SELECT_BALL: balls found
    SCAN --> SCAN: nothing found (first time)
    SCAN --> DONE: nothing found twice in a row
    SELECT_BALL --> MOVE_ABOVE_BALL: closest ball first
    MOVE_ABOVE_BALL --> DESCEND
    DESCEND --> GRASP
    GRASP --> LIFT: fingers stopped on the ball
    LIFT --> MOVE_TO_BOX: still holding
    MOVE_TO_BOX --> RELEASE: still holding
    RELEASE --> RETURN_HOME
    RETURN_HOME --> SCAN
    ERROR_RECOVERY --> SCAN: retry, or skip the ball after 3 retries
    ERROR_RECOVERY --> ERROR_RECOVERY: recovery move failed
    DONE --> [*]
    ABORTED --> [*]
```

Any failed command, failed check or state timeout goes to `ERROR_RECOVERY`
(open gripper, back away from the ball, move home). Each failure counts as one
attempt on the current ball. After the first try and 3 retries the ball is
skipped and an error is logged (N1). Every state has a timeout (N2). More than
`max_consecutive_failures` failures with no success in between ends in
`ABORTED`, so the task never loops forever.

How the steps work:

| State | Command |
|---|---|
| IDLE | Add table and box walls to the MoveIt planning scene, open gripper, move to `home` |
| SCAN | Wait 0.5 s, then use the latest detections. Balls inside a box or out of reach are ignored |
| MOVE_ABOVE_BALL | MoveIt plan to 12 cm above the ball, tool pointing down |
| DESCEND / LIFT | Straight line (Cartesian path) down to 2.5 cm / back up |
| GRASP | Close gripper, then check the finger positions (a 4 cm ball stops them near 1 cm) |
| MOVE_TO_BOX | MoveIt plan to 14 cm above the box of the ball's color, ball attached to the tool in the planning scene |
| RELEASE | Open gripper, detach the ball |
| RETURN_HOME | MoveIt plan to `home` |

## 3. Interfaces

| Topic / Action | Type | From | To |
|---|---|---|---|
| /camera/image_raw | sensor_msgs/Image | Camera | Vision Node |
| /vision/red_balls, /vision/green_balls | geometry_msgs/PoseArray (frame `world`, table top z = 0) | Vision Node | Task Manager |
| /joint_states | sensor_msgs/JointState | ros2_control | MoveIt 2, Task Manager (grasp check) |
| move_action | moveit_msgs/action/MoveGroup | Task Manager | move_group |
| compute_cartesian_path | moveit_msgs/srv/GetCartesianPath | Task Manager | move_group |
| execute_trajectory | moveit_msgs/action/ExecuteTrajectory | Task Manager | move_group |
| apply_planning_scene | moveit_msgs/srv/ApplyPlanningScene | Task Manager | move_group |
| /gripper_controller/follow_joint_trajectory | control_msgs/action/FollowJointTrajectory | Task Manager | Gripper controller |
| /task_manager/state | std_msgs/String | Task Manager | anyone (monitoring) |
| /task_manager/start | std_srvs/srv/Trigger | anyone | Task Manager (restart after DONE / ABORTED) |

## 4. Responsibilities

| Component | Package | Job |
|---|---|---|
| Vision Node | arm_vision | Detect balls by color, publish positions |
| Task Manager | arm_task_manager | Decide what to do next, handle retries and timeouts |
| Motion Planner | arm_moveit_config | Plan collision-free arm movements |
| Controllers | arm_description | Move the joints and gripper |
| Simulation | arm_gazebo | World, balls, boxes, camera |