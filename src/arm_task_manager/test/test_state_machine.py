from arm_task_manager.state_machine import (
    ABORTED, DESCEND, DONE, ERROR_RECOVERY, FINAL_STATES, GRASP, IDLE, LIFT,
    MOVE_ABOVE_BALL, MOVE_TO_BOX, next_state, RELEASE, RETURN_HOME, SCAN, SELECT_BALL,
    TIMEOUTS)

PICK_PATH = [MOVE_ABOVE_BALL, DESCEND, GRASP, LIFT, MOVE_TO_BOX, RELEASE]


def test_success_path_matches_the_plan():
    state, visited = IDLE, [IDLE]
    for _ in range(10):
        state = next_state(state, ok=True, has_target=True)
        visited.append(state)
        if state == SCAN and len(visited) > 2:
            break
    assert visited == [IDLE, SCAN, SELECT_BALL] + PICK_PATH + [SCAN]


def test_after_release_the_arm_scans_without_going_home():
    assert next_state(RELEASE, ok=True) == SCAN


def test_no_ball_seen_away_from_home_returns_home_for_a_final_scan():
    assert next_state(SELECT_BALL, ok=False, has_target=False, at_home=False) == RETURN_HOME
    assert next_state(RETURN_HOME, ok=True) == SCAN


def test_no_ball_left_at_home_ends_in_done():
    assert next_state(SELECT_BALL, ok=False, has_target=False, at_home=True) == DONE


def test_return_home_failure_goes_to_recovery():
    assert next_state(RETURN_HOME, ok=False) == ERROR_RECOVERY


def test_every_pick_failure_goes_to_recovery():
    for state in PICK_PATH:
        assert next_state(state, ok=False) == ERROR_RECOVERY


def test_recovery_success_scans_again():
    assert next_state(ERROR_RECOVERY, ok=True) == SCAN


def test_start_scan_or_recovery_failure_aborts():
    for state in (IDLE, SCAN, ERROR_RECOVERY):
        assert next_state(state, ok=False) == ABORTED


def test_final_states_stay_final():
    for state in FINAL_STATES:
        assert next_state(state, ok=True) == state
        assert next_state(state, ok=False) == state


def test_every_working_state_has_a_watchdog():
    for state in [IDLE, SCAN, SELECT_BALL, RETURN_HOME, ERROR_RECOVERY] + PICK_PATH:
        assert TIMEOUTS[state] > 0
