# sorting_arm

[![CI](https://github.com/wessim10/sorting_arm/actions/workflows/ci.yml/badge.svg)](https://github.com/wessim10/sorting_arm/actions/workflows/ci.yml)

A simulated ROS 2 robot arm that **sees red and green balls with a camera, picks them up, and drops each one into the box of its color**. Built with ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2 and OpenCV.

![Demo: the arm sorting red and green balls](docs/media/demo.gif)

## Results

| Requirement | Test | Result |
|---|---|---|
| **R1** The camera detects red and green balls | Vision unit tests + camera-only test in Gazebo (10 random layouts) | ✅ 40/40 balls, worst error **2.6 mm** (limit 10 mm) |
| **R2** Each ball goes into the box of its color | Headless full-system test | ✅ |
| **R3** All balls are sorted without collisions | Same test: no box pushed, no ball on the floor | ✅ (see [Known limitations](#known-limitations)) |
| **R4** Success rate at least 95% over 20 runs | 20 runs, new random ball positions each run | ✅ **20/20 (100%)**, about 2 min per run |

Full report: [docs/test_reports/r4_report_2026-12-18.md](docs/test_reports/r4_report_2026-12-18.md)

## How it works

```mermaid
flowchart LR
    CAM["Overhead camera<br/>(Gazebo)"] -- "/camera/image_raw" --> VIS["ball_detector<br/>(arm_vision)"]
    VIS -- "/vision/red_balls<br/>/vision/green_balls" --> TM["task_manager<br/>(state machine)"]
    TM -- "plan and execute" --> MG["MoveIt 2<br/>move_group"]
    MG --> CTRL["ros2_control<br/>arm + gripper controllers"]
    CTRL --> SIM["Gazebo Harmonic<br/>arm, table, boxes, balls"]
    TM -- "attach / detach ball" --> SIM
```

1. The **camera** above the table sends images to the **vision node**.
2. The vision node finds red and green balls with HSV color thresholds (red uses two hue ranges because it wraps around), and converts pixel positions to table positions.
3. The **task manager** runs a state machine and picks the ball nearest to the arm:

   `IDLE → SCAN → SELECT_BALL → MOVE_ABOVE_BALL → DESCEND → GRASP → LIFT → MOVE_TO_BOX → RELEASE → RETURN_HOME → SCAN …`

   Every state has a timeout (a software watchdog). A failed pick goes to `ERROR_RECOVERY` and is retried up to 3 times. When no balls are left, the machine goes to `DONE`.
4. **MoveIt 2** plans each arm motion, and **ros2_control** moves the joints in Gazebo.

More detail: [docs/architecture.md](docs/architecture.md) · Requirements: [docs/requirements.md](docs/requirements.md)

## Run it

**Requirements:** Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (Gazebo Harmonic is installed with `ros_gz`).

```bash
# 1. Get the code and install its dependencies
git clone https://github.com/wessim10/sorting_arm.git
cd sorting_arm
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 2. Build
source /opt/ros/jazzy/setup.bash
colcon build

# 3. Run the demo (one command)
source install/setup.bash
ros2 launch arm_bringup bringup.launch.py
```

Gazebo and RViz open, and after about 25 seconds the arm starts sorting.

**Options:**

```bash
# No windows (for tests and servers)
ros2 launch arm_bringup bringup.launch.py headless:=true use_rviz:=false

# Balls at random spots (any seed number gives a new layout)
ros2 launch arm_bringup bringup.launch.py ball_positions:=$(python3 tests/random_positions.py --seed 7)
```

## Tests

| Command | What it checks | Time |
|---|---|---|
| `colcon test && colcon test-result --verbose` | Style checks (flake8, pep257, xmllint) and unit tests: color detection, pixel-to-table conversion, sorting logic, state machine | seconds |
| `./tests/run_sim_test.sh` | One full run without windows, balls at random spots; checks every ball's final position in Gazebo and prints PASS/FAIL | ~2 min |
| `./tests/run_many.sh` | 20 full runs and a success-rate report (R4) | ~45 min |
| `./tests/camera_test.sh` | Camera accuracy against Gazebo's true ball positions, arm not moving (R1) | ~3 min |

Useful options: `SEED=1234 ./tests/run_sim_test.sh` repeats the layout of an earlier run, and `RANDOM_BALLS=0` uses the default ball positions.

**Continuous integration:** every push to `main` and every pull request runs the build, the style checks and unit tests, and one headless simulation run on GitHub Actions (software rendering, no GPU needed). See [.github/workflows/ci.yml](.github/workflows/ci.yml).

## Repository layout

```
src/
  arm_description/     robot model (URDF/Xacro): 6-joint arm and two-finger gripper
  arm_gazebo/          Gazebo world (table, boxes, balls, camera) and simulation launch file
  arm_moveit_config/   MoveIt 2 configuration
  arm_vision/          ball detection with OpenCV
  arm_task_manager/    state machine, pick/place geometry, sorting logic
  arm_bringup/         one launch file for the whole system, ball placement for tests
tests/                 simulation tests, 20-run loop, report and camera test scripts
docs/                  requirements, architecture, test reports
docker/                Dockerfile with ROS 2, Gazebo and MoveIt
.github/workflows/     CI pipeline
```

## Known limitations

- **Grasping is simplified.** The gripper closes on the ball, and a Gazebo detachable joint holds it during transport, so balls cannot slip. A real gripper would need tuned friction and grip force.
- **The arm sometimes nudges balls it has not picked yet** (by up to a few centimetres). Sorting still succeeds because each ball is picked where the camera sees it at that moment, but strictly this is contact, so R3 is only partly covered by the tests.
- The camera model assumes a fixed camera looking straight down at the table.

## License

Apache-2.0