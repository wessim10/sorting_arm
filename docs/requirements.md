# Requirements: Sorting Robot Arm (Simulation)

## 1. Purpose
A simulated robot arm detects red and green balls on a table and places
each ball in the box of the same color.

## 2. Scope
- In scope: simulation in Gazebo, vision, motion planning, task logic.
- Out of scope (for now): physical hardware.

## 3. Environment
- 1 table, 1 red box, 1 green box (fixed, known positions)
- 3 red and green balls at random positions on the table
- 1 overhead simulated camera
- Ball diameter: 4 cm
- Box size: 20 x 20 x 10 cm
- Camera height: 1 m above the table

## 4. Functional Requirements

| ID | Requirement | How to verify |
|----|-------------|---------------|
| R1 | The system shall detect every ball on the table and classify its color (red or green) using the camera. | Unit test on test images + simulation check |
| R2 | The system shall place each ball in the box matching its color. | Integration test: 1 ball per color |
| R3 | The system shall sort all balls without colliding with the table, boxes or other balls. | Collision check in simulation log |
| R4 | The system shall sort correctly with a success rate of at least 90% over 20 runs with random ball positions. | Regression test (20 runs) |

## 5. Non-Functional Requirements

| ID | Requirement | How to verify |
|----|-------------|---------------|
| N1 | A failed grasp shall be retried up to 3 times, then the ball is skipped and an error is logged. | State machine unit test |
| N2 | Every state shall have a timeout so the system never hangs. | State machine unit test |
| N3 | The whole project shall build and run inside Docker. | CI pipeline |
| N4 | The system shall sort each ball in less than 30 seconds. | Timing check in simulation |

## 6. Requirements → Tests

| Requirement | Test | Status |
|-------------|------|--------|
| R1 | test_color_detection | TODO |
| R2 | test_single_ball_sorting | TODO |
| R3 | test_no_collision | TODO |
| R4 | test_regression_20_runs | TODO |
| N1 | test_grasp_retry_then_success, test_grasp_retry_limit_skips_ball_and_logs_error (arm_task_manager) | Done |
| N2 | test_state_timeouts, test_every_working_state_has_a_timeout (arm_task_manager) | Done |
| N3 | CI build job | TODO |
| N4 | The system shall sort each ball in less than 30 seconds. | Timing check in simulation |