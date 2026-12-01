# Architecture: Sorting Robot Arm

## 1. System diagram

```mermaid
flowchart LR
    CAM[Simulated Camera<br/>Gazebo] -->|/camera/image_raw| VIS[Vision Node<br/>arm_vision]
    VIS -->|/detected_balls| TM[Task Manager<br/>state machine]
    TM -->|pick / place goals| MOVE[Motion Planner<br/>MoveIt 2]
    TM -->|open / close| GRIP[Gripper Controller]
    MOVE -->|joint trajectories| CTRL[ros2_control]
    GRIP --> CTRL
    CTRL --> ARM[Robot Arm<br/>Gazebo]
    ARM -->|/joint_states| MOVE
```

## 2. State machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SCAN
    SCAN --> SELECT_BALL: balls found
    SCAN --> DONE: no balls left
    SELECT_BALL --> MOVE_ABOVE_BALL
    MOVE_ABOVE_BALL --> DESCEND
    DESCEND --> GRASP
    GRASP --> LIFT: grasp ok
    GRASP --> ERROR_RECOVERY: grasp failed
    LIFT --> MOVE_TO_BOX
    MOVE_TO_BOX --> RELEASE
    RELEASE --> RETURN_HOME
    RETURN_HOME --> SCAN
    ERROR_RECOVERY --> SCAN: retry or skip ball
    DONE --> [*]
```

## 3. Interfaces

| Topic / Action | Type | From | To |
|---|---|---|---|
| /camera/image_raw | sensor_msgs/Image | Camera | Vision Node |
| /detected_balls | custom list: color, x, y, z | Vision Node | Task Manager |
| /joint_states | sensor_msgs/JointState | ros2_control | MoveIt 2 |
| Pick/place goals | MoveIt 2 action | Task Manager | Motion Planner |
| Gripper command | to be defined | Task Manager | Gripper Controller |

## 4. Responsibilities

| Component | Package | Job |
|---|---|---|
| Vision Node | arm_vision | Detect balls by color, publish positions |
| Task Manager | arm_task_manager | Decide what to do next, handle retries and timeouts |
| Motion Planner | arm_moveit_config | Plan collision-free arm movements |
| Controllers | arm_description | Move the joints and gripper |
| Simulation | arm_gazebo | World, balls, boxes, camera |