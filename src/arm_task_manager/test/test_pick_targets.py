from arm_task_manager.pick_targets import (
    APPROACH_HEIGHT, BALL_RADIUS, BOX_WALL_HEIGHT, DOWN, FINGERTIP_BELOW_TCP,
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


def test_gripper_points_down():
    assert rotate(DOWN, (0.0, 0.0, 1.0)) == pytest.approx((0.0, 0.0, -1.0))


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
