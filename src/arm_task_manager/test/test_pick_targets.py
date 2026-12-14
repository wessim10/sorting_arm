import math

from arm_task_manager.pick_targets import (
    APPROACH_HEIGHT, BALL_RADIUS, BOX_WALL_HEIGHT, down_orientation, FINGERTIP_BELOW_TCP,
    in_reach, pick_waypoints, place_waypoint)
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
