import math

from arm_task_manager.pick_targets import (
    APPROACH_HEIGHT, arm_joints, BALL_RADIUS, BOX_WALL_HEIGHT, down_orientation,
    FINGERTIP_BELOW_TCP, in_reach, JOINT_LIMITS, pick_waypoints, place_waypoint)
import pytest

BALLS = [(0.30, 0.12), (0.36, 0.04), (0.30, -0.04), (0.37, -0.10)]
BOXES = [(-0.12, -0.30), (0.12, -0.30)]


def rotate(q, v):
    # Rotate vector v by unit quaternion q = (x, y, z, w).
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def test_gripper_points_down_everywhere():
    for x, y in BALLS + BOXES:
        assert rotate(down_orientation(x, y), (0.0, 0.0, 1.0)) == pytest.approx(
            (0.0, 0.0, -1.0), abs=1e-9)


def test_gripper_faces_the_target_like_the_arm():
    # At the zero pose bent forward, the gripper's x axis points back toward the
    # base (rotation of 180 degrees about y). It must stay that way after joint1
    # turns toward the target, so the wrist does not need to roll.
    for x, y in BALLS + BOXES:
        heading = math.atan2(y, x)
        x_axis = rotate(down_orientation(x, y), (1.0, 0.0, 0.0))
        assert x_axis == pytest.approx(
            (-math.cos(heading), -math.sin(heading), 0.0), abs=1e-9)


def test_orientation_is_a_unit_quaternion():
    for x, y in BALLS + BOXES:
        assert sum(c * c for c in down_orientation(x, y)) == pytest.approx(1.0)


def test_all_balls_and_boxes_are_in_reach():
    for x, y in BALLS + BOXES:
        assert in_reach(x, y)


def test_points_near_the_base_or_far_away_are_rejected():
    assert not in_reach(0.05, 0.05)
    assert not in_reach(0.60, 0.0)


def test_grasp_keeps_fingertips_above_the_table():
    above, grasp = pick_waypoints(0.30, 0.12)
    assert grasp[:2] == above[:2] == (0.30, 0.12)
    assert grasp[2] == pytest.approx(BALL_RADIUS)
    assert grasp[2] - FINGERTIP_BELOW_TCP > 0.0
    assert above[2] - grasp[2] == pytest.approx(APPROACH_HEIGHT)


def test_release_point_clears_the_box_walls():
    x, y, z = place_waypoint(-0.12, -0.30)
    assert (x, y) == (-0.12, -0.30)
    assert z - BALL_RADIUS > BOX_WALL_HEIGHT


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def forward_kinematics(joints):
    # TCP position and z axis from the URDF chain (independent of arm_joints).
    links = [(0.11, rot_z), (0.10, rot_y), (0.15, rot_y), (0.17, rot_z), (0.16, rot_y),
             (0.07, rot_z)]
    position, frame = [0.0, 0.0, 0.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for (offset, rotation), angle in zip(links, joints):
        position = [position[i] + frame[i][2] * offset for i in range(3)]
        frame = matmul(frame, rotation(angle))
    position = [position[i] + frame[i][2] * (0.02 + 0.09) for i in range(3)]
    return position, [frame[i][2] for i in range(3)]


def all_targets():
    targets = []
    for x, y in BALLS:
        targets.extend(pick_waypoints(x, y))
    for x, y in BOXES:
        for dx, dy in [(-0.04, 0.0), (0.04, 0.0), (0.0, 0.04), (0.0, -0.04)]:
            targets.append(place_waypoint(x + dx, y + dy))
    return targets


def test_arm_joints_reach_every_target_pointing_down():
    for target in all_targets():
        joints = arm_joints(*target)
        assert joints is not None, target
        position, z_axis = forward_kinematics(joints)
        assert position == pytest.approx(list(target), abs=1e-6)
        assert z_axis == pytest.approx([0.0, 0.0, -1.0], abs=1e-6)


def test_arm_joints_face_the_target_with_the_elbow_up_and_no_wrist_roll():
    for target in all_targets():
        j1, j2, j3, j4, j5, j6 = arm_joints(*target)
        assert j1 == pytest.approx(math.atan2(target[1], target[0]))
        assert j3 > 0.0
        assert j4 == 0.0 and j6 == 0.0
        for value, (low, high) in zip((j1, j2, j3, j4, j5, j6), JOINT_LIMITS):
            assert low <= value <= high


def test_arm_joints_reject_unreachable_points():
    assert arm_joints(0.70, 0.0, 0.10) is None
