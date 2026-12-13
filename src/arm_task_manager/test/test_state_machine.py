import math

from arm_task_manager.geometry import approach_yaw, top_down_quaternion
from arm_task_manager.state_machine import (
    Config, Handle, RobotInterface, SortingStateMachine, State)
import pytest

RED_BOX = (-0.12, -0.30)
GREEN_BOX = (0.12, -0.30)


class PendingHandle(Handle):
    """A command that never finishes on its own."""

    def __init__(self):
        super().__init__(success=False)
        self.cancelled = False

    def done(self):
        return self.cancelled

    def cancel(self):
        self.cancelled = True


class FakeRobot(RobotInterface):
    """Simulated robot: balls on a table, a gripper and a camera."""

    def __init__(self, balls, grasp_results=None, hang_on=None, fail_on=None,
                 camera=True):
        # balls: list of (color, x, y)
        self.table = [list(b) for b in balls]
        self.in_boxes = []
        self.grasp_results = list(grasp_results or [])
        self.hang_on = hang_on
        self.fail_on = fail_on or set()
        self.camera = camera
        self.held = None
        self.drop_on_lift = False
        self.tool = None
        self.calls = []
        self.now = 0.0

    def _command(self, name, *args):
        self.calls.append((name,) + args)
        if name == self.hang_on:
            return PendingHandle()
        if name in self.fail_on:
            return Handle(False, f'{name} refused')
        return None

    def prepare_scene(self):
        return self._command('prepare_scene') or Handle()

    def attach_ball(self, attached):
        return self._command('attach_ball', attached) or Handle()

    def move_named(self, name):
        handle = self._command('move_named', name)
        if handle:
            return handle
        self.tool = ('home',)
        return Handle()

    def move_to_pose(self, x, y, z, yaw):
        handle = self._command('move_to_pose', round(x, 3), round(y, 3), z)
        if handle:
            return handle
        self.tool = (x, y, z)
        return Handle()

    def move_linear(self, x, y, z, yaw):
        handle = self._command('move_linear', round(x, 3), round(y, 3), z)
        if handle:
            return handle
        self.tool = (x, y, z)
        if self.held and self.drop_on_lift:
            self.table.append(self.held)
            self.held = None
        return Handle()

    def set_gripper(self, open_gripper):
        name = 'open_gripper' if open_gripper else 'close_gripper'
        handle = self._command(name)
        if handle:
            return handle
        if open_gripper:
            if self.held is not None:
                self._drop()
        else:
            self._close()
        return Handle()

    def _close(self):
        ok = self.grasp_results.pop(0) if self.grasp_results else True
        if not ok or self.tool is None or len(self.tool) != 3:
            return
        x, y, _ = self.tool
        for ball in self.table:
            if math.hypot(ball[1] - x, ball[2] - y) < 0.01:
                self.table.remove(ball)
                self.held = ball
                return

    def _drop(self):
        color, _, _ = self.held
        x, y, _ = self.tool
        self.in_boxes.append((color, x, y))
        self.held = None

    def is_holding(self):
        return self.held is not None

    def latest_detections(self, since):
        if not self.camera or self.now < since:
            return None
        result = {'red': [], 'green': []}
        for color, x, y in self.table + self.in_boxes:
            result[color].append((x, y, 0.02))
        return result


class ListLogger:

    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(('info', msg))

    def warning(self, msg):
        self.lines.append(('warning', msg))

    def error(self, msg):
        self.lines.append(('error', msg))

    def errors(self):
        return [m for level, m in self.lines if level == 'error']


def run(robot, config=None, max_time=600.0, dt=0.1):
    logger = ListLogger()
    states = []
    machine = SortingStateMachine(
        robot, config, logger=logger,
        on_transition=lambda prev, new: states.append(new))
    now = 0.0
    machine.start(now)
    while not machine.finished and now < max_time:
        now += dt
        robot.now = now
        machine.step(now)
    return machine, states, logger


def box_of(x, y):
    for color, center in (('red', RED_BOX), ('green', GREEN_BOX)):
        if math.hypot(x - center[0], y - center[1]) < 0.02:
            return color
    return None


def test_sorts_every_ball_into_matching_box():
    robot = FakeRobot([('red', 0.30, 0.12), ('green', 0.36, 0.04),
                       ('red', 0.30, -0.04), ('green', 0.37, -0.10)])
    machine, states, logger = run(robot)

    assert machine.state == State.DONE
    assert robot.table == []
    assert len(robot.in_boxes) == 4
    for color, x, y in robot.in_boxes:
        assert box_of(x, y) == color
    assert len(machine.sorted) == 4
    assert machine.skipped == []
    assert logger.errors() == []


def test_single_ball_follows_the_documented_sequence():
    robot = FakeRobot([('green', 0.30, 0.10)])
    machine, states, _ = run(robot)

    assert states[:11] == [
        State.IDLE, State.SCAN, State.SELECT_BALL, State.MOVE_ABOVE_BALL,
        State.DESCEND, State.GRASP, State.LIFT, State.MOVE_TO_BOX,
        State.RELEASE, State.RETURN_HOME, State.SCAN]
    assert states[-1] == State.DONE
    cfg = Config()
    assert ('move_to_pose', 0.30, 0.10, cfg.approach_z) in robot.calls
    assert ('move_linear', 0.30, 0.10, cfg.grasp_z) in robot.calls
    assert ('move_to_pose', GREEN_BOX[0], GREEN_BOX[1], cfg.place_z) in robot.calls


def test_grasp_retry_then_success():
    # N1: a failed grasp is retried.
    robot = FakeRobot([('red', 0.30, 0.12)], grasp_results=[False, False, True])
    machine, states, logger = run(robot)

    assert machine.state == State.DONE
    assert robot.in_boxes and robot.in_boxes[0][0] == 'red'
    assert machine.sorted[0].attempts == 2
    assert states.count(State.ERROR_RECOVERY) == 2
    assert logger.errors() == []


def test_grasp_retry_limit_skips_ball_and_logs_error():
    # N1: retried up to 3 times, then the ball is skipped and an error logged.
    # The closest ball goes first: red (0.32 m from the base) fails 4 times,
    # then green (0.36 m) is picked on the first try.
    robot = FakeRobot([('red', 0.30, 0.12), ('green', 0.36, 0.04)],
                      grasp_results=[False] * 4 + [True])
    machine, states, logger = run(robot)

    assert machine.state == State.DONE
    assert len(machine.skipped) == 1
    skipped = machine.skipped[0]
    assert skipped.color == 'red'
    assert skipped.attempts == 4  # first try + 3 retries
    assert sum(1 for c in robot.calls if c[0] == 'close_gripper') == 5
    assert [b.color for b in machine.sorted] == ['green']
    assert any('skipping red ball' in m for m in logger.errors())


@pytest.mark.parametrize('command, state', [
    ('prepare_scene', State.IDLE),
    ('move_to_pose', State.MOVE_ABOVE_BALL),
    ('move_linear', State.DESCEND),
    ('close_gripper', State.GRASP),
    ('move_named', State.IDLE),
])
def test_state_timeouts(command, state):
    # N2: a command that never finishes ends in a timeout, never a hang.
    robot = FakeRobot([('red', 0.30, 0.12)], hang_on=command)
    machine, states, logger = run(robot, max_time=2000.0)

    assert machine.finished
    assert state in states
    assert State.ERROR_RECOVERY in states or machine.state == State.ABORTED
    assert any(f'{state.value} timed out' in m for _, m in logger.lines)


def test_every_working_state_has_a_timeout():
    cfg = Config()
    working = [s for s in State if s not in (State.DONE, State.ABORTED)]
    for state in working:
        assert cfg.timeouts.get(state, 0) > 0, state


def test_timeout_cancels_the_running_command():
    robot = FakeRobot([('red', 0.30, 0.12)], hang_on='move_to_pose')
    machine = SortingStateMachine(robot)
    machine.start(0.0)
    now = 0.0
    while machine.state != State.MOVE_ABOVE_BALL:
        now += 0.1
        robot.now = now
        machine.step(now)
    machine.step(now)
    handle = machine._handle
    assert isinstance(handle, PendingHandle)
    machine.step(now + Config().timeouts[State.MOVE_ABOVE_BALL] + 0.1)
    assert handle.cancelled
    assert machine.state == State.ERROR_RECOVERY


def test_no_camera_data_aborts_after_repeated_scan_timeouts():
    robot = FakeRobot([('red', 0.30, 0.12)], camera=False)
    machine, states, logger = run(robot)

    assert machine.state == State.ABORTED
    assert 'SCAN timed out' in machine.last_failure


def test_ball_dropped_while_lifting_goes_to_recovery():
    robot = FakeRobot([('green', 0.30, 0.10)])
    robot.drop_on_lift = True
    machine = SortingStateMachine(robot)
    machine.start(0.0)
    now = 0.0
    seen = []
    while State.ERROR_RECOVERY not in seen and now < 100:
        now += 0.1
        robot.now = now
        machine.step(now)
        seen.append(machine.state)
    assert 'dropped while lifting' in machine.last_failure
    assert machine.target.attempts == 1


def test_motion_failure_counts_as_attempt_and_eventually_skips():
    robot = FakeRobot([('red', 0.30, 0.12)], fail_on={'move_to_pose'})
    machine, states, logger = run(robot)

    assert machine.state == State.DONE
    assert len(machine.skipped) == 1
    assert machine.skipped[0].attempts == 4


def test_balls_in_boxes_and_out_of_reach_are_ignored():
    robot = FakeRobot([('red', 0.30, 0.12)])
    robot.in_boxes = [('green', GREEN_BOX[0] + 0.05, GREEN_BOX[1]),
                      ('red', RED_BOX[0], RED_BOX[1] - 0.05)]
    robot.table.append(['green', 0.55, 0.30])  # beyond max_reach
    machine, states, logger = run(robot)

    assert machine.state == State.DONE
    assert [b.color for b in machine.sorted] == ['red']
    assert len(machine.unreachable) == 1
    assert any('out of reach' in m for _, m in logger.lines)


def test_empty_table_finishes_after_two_scans():
    robot = FakeRobot([])
    machine, states, _ = run(robot)

    assert machine.state == State.DONE
    assert states == [State.IDLE, State.SCAN, State.SCAN, State.DONE]


def test_restart_resets_counters():
    robot = FakeRobot([('red', 0.30, 0.12)])
    machine, _, _ = run(robot)
    assert len(machine.sorted) == 1
    machine.start(1000.0)
    assert machine.state == State.IDLE
    assert machine.sorted == []


def rotate(q, v):
    x, y, z, w = q
    # v' = q v q*, written out for a unit quaternion.
    ux, uy, uz = x, y, z
    dot_uv = ux * v[0] + uy * v[1] + uz * v[2]
    dot_uu = ux * ux + uy * uy + uz * uz
    cross = (uy * v[2] - uz * v[1], uz * v[0] - ux * v[2], ux * v[1] - uy * v[0])
    return tuple(2.0 * dot_uv * u + (w * w - dot_uu) * vi + 2.0 * w * c
                 for u, vi, c in zip((ux, uy, uz), v, cross))


@pytest.mark.parametrize('yaw', [0.0, 0.5, -1.2, math.pi / 2, 3.0])
def test_top_down_quaternion_points_tool_down(yaw):
    q = top_down_quaternion(yaw)
    assert math.isclose(sum(c * c for c in q), 1.0)
    tool_z = rotate(q, (0.0, 0.0, 1.0))
    assert tool_z == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)
    tool_x = rotate(q, (1.0, 0.0, 0.0))
    assert tool_x == pytest.approx((math.cos(yaw), math.sin(yaw), 0.0), abs=1e-9)


def test_approach_yaw():
    assert approach_yaw(1.0, 0.0) == 0.0
    assert approach_yaw(0.0, 1.0) == pytest.approx(math.pi / 2)
    assert approach_yaw(0.0, 0.0) == 0.0
