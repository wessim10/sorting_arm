from arm_task_manager.sorting_logic import (
    BALLS, BOXES, drop_point, in_a_box, match_ball, plan_targets)
import pytest

START = [(color, x, y) for color, x, y in BALLS.values()]


def test_every_start_position_matches_its_own_ball():
    for name, (color, x, y) in BALLS.items():
        assert match_ball(color, x + 0.005, y - 0.005, BALLS) == name


def test_color_must_agree():
    # A green detection at a red ball's position is not that red ball.
    assert match_ball('green', 0.30, 0.12, BALLS) is None


def test_far_detection_matches_nothing():
    assert match_ball('red', 0.42, 0.30, BALLS) is None


def test_sorted_or_skipped_balls_are_not_candidates():
    remaining = [n for n in BALLS if n != 'ball_red_1']
    assert match_ball('red', 0.30, 0.12, remaining) is None


def test_all_four_balls_become_targets_nearest_first():
    targets = plan_targets(START, BALLS)
    assert sorted(t[0] for t in targets) == sorted(BALLS)
    distances = [(x * x + y * y) ** 0.5 for _, _, x, y in targets]
    assert distances == sorted(distances)


def test_each_ball_is_used_once():
    doubled = START + [('red', 0.301, 0.121)]
    names = [t[0] for t in plan_targets(doubled, BALLS)]
    assert len(names) == len(set(names)) == 4


def test_detections_inside_boxes_are_ignored():
    in_red_box = ('red', -0.10, -0.29)
    assert in_a_box(in_red_box[1], in_red_box[2])
    assert plan_targets([in_red_box], BALLS) == []


def test_balls_are_not_inside_boxes():
    for _, x, y in START:
        assert not in_a_box(x, y)


def test_drop_points_stay_inside_their_box():
    for color, (bx, by) in BOXES.items():
        points = [drop_point(color, n) for n in range(6)]
        assert len(set(points[:4])) == 4
        for x, y in points:
            assert abs(x - bx) < 0.07 and abs(y - by) < 0.07


def test_empty_table_gives_no_targets():
    assert plan_targets([], BALLS) == []


def test_drop_point_color():
    assert drop_point('red', 0)[0] == pytest.approx(BOXES['red'][0] - 0.04)
