"""
Sorting state machine for the arm.

This module has no ROS dependencies so it can be unit tested on its own.
The machine talks to the robot through a small interface (see RobotInterface)
and is driven by calling step(now) at a fixed rate. Every motion or gripper
command returns a handle that the machine polls, so step() never blocks.

States (see docs/architecture.md):

    IDLE -> SCAN -> SELECT_BALL -> MOVE_ABOVE_BALL -> DESCEND -> GRASP
         -> LIFT -> MOVE_TO_BOX -> RELEASE -> RETURN_HOME -> SCAN ...
    any failure or timeout -> ERROR_RECOVERY -> SCAN (retry or skip ball)
    SCAN with nothing left to sort -> DONE
    too many failures in a row -> ABORTED
"""

from dataclasses import dataclass, field
import enum

from arm_task_manager.geometry import approach_yaw, inside_box, planar_distance


class State(enum.Enum):
    """States of the sorting task."""

    IDLE = 'IDLE'
    SCAN = 'SCAN'
    SELECT_BALL = 'SELECT_BALL'
    MOVE_ABOVE_BALL = 'MOVE_ABOVE_BALL'
    DESCEND = 'DESCEND'
    GRASP = 'GRASP'
    LIFT = 'LIFT'
    MOVE_TO_BOX = 'MOVE_TO_BOX'
    RELEASE = 'RELEASE'
    RETURN_HOME = 'RETURN_HOME'
    ERROR_RECOVERY = 'ERROR_RECOVERY'
    DONE = 'DONE'
    ABORTED = 'ABORTED'


TERMINAL_STATES = (State.DONE, State.ABORTED)

COLORS = ('red', 'green')


class Handle:
    """
    Result of an asynchronous robot command.

    Robot implementations return objects with this interface. The base class
    is also a ready-made handle for commands that finish at once.
    """

    def __init__(self, success=True, message=''):
        self._success = success
        self.message = message

    def done(self):
        """Return True once the command has finished (in any way)."""
        return True

    def succeeded(self):
        """Return True if the command finished successfully."""
        return self._success

    def cancel(self):
        """Stop the command if it is still running."""


class RobotInterface:
    """What the state machine needs from the robot. Implemented by the ROS node."""

    def prepare_scene(self):
        """Add the table and boxes to the planning scene."""
        raise NotImplementedError

    def move_named(self, name):
        """Plan and move the arm to a named joint configuration (e.g. home)."""
        raise NotImplementedError

    def move_to_pose(self, x, y, z, yaw):
        """Plan a collision-free move of the tool, pointing down, to (x, y, z)."""
        raise NotImplementedError

    def move_linear(self, x, y, z, yaw):
        """Move the tool in a straight line to (x, y, z), pointing down."""
        raise NotImplementedError

    def set_gripper(self, open_gripper):
        """Open or close the gripper."""
        raise NotImplementedError

    def attach_ball(self, attached):
        """Attach (True) or detach (False) a ball to the tool in the planning scene."""
        raise NotImplementedError

    def is_holding(self):
        """Return True when the fingers stopped on an object."""
        raise NotImplementedError

    def latest_detections(self, since):
        """
        Return the latest ball detections received at or after time `since`.

        Returns a dict {'red': [(x, y, z), ...], 'green': [...]} or None when
        no detection that recent has arrived yet.
        """
        raise NotImplementedError


DEFAULT_TIMEOUTS = {
    State.IDLE: 40.0,
    State.SCAN: 5.0,
    State.SELECT_BALL: 1.0,
    State.MOVE_ABOVE_BALL: 20.0,
    State.DESCEND: 10.0,
    State.GRASP: 5.0,
    State.LIFT: 10.0,
    State.MOVE_TO_BOX: 20.0,
    State.RELEASE: 5.0,
    State.RETURN_HOME: 20.0,
    State.ERROR_RECOVERY: 40.0,
}


@dataclass
class Config:
    """Tuning values for the sorting task. Distances in meters, times in seconds."""

    # Box centers in the arm base frame (table top is z = 0).
    boxes: dict = field(default_factory=lambda: {
        'red': (-0.12, -0.30),
        'green': (0.12, -0.30),
    })
    box_half_size: float = 0.10
    # Balls closer than this to a box footprint count as already sorted.
    box_margin: float = 0.02

    # Tool heights (tool center point between the fingertips).
    approach_z: float = 0.12
    grasp_z: float = 0.025
    place_z: float = 0.14

    # Balls outside this ring around the base cannot be reached.
    min_reach: float = 0.15
    max_reach: float = 0.42

    # Requirement N1: a failed grasp is retried up to 3 times, then skipped.
    max_retries: int = 3
    # Detections closer than this (same color) are taken to be the same ball.
    same_ball_tolerance: float = 0.03

    # Wait this long after entering SCAN so the image shows the arm at rest.
    scan_settle: float = 0.5
    # Number of empty scans in a row before the task is declared done.
    empty_scans_to_finish: int = 2
    # Give up when this many failures happen with no success in between.
    max_consecutive_failures: int = 6

    # Requirement N2: every state has a timeout.
    timeouts: dict = field(default_factory=lambda: dict(DEFAULT_TIMEOUTS))


@dataclass
class Ball:
    """A ball the task has worked on."""

    color: str
    x: float
    y: float
    z: float
    attempts: int = 0

    @property
    def xy(self):
        """Position in the table plane."""
        return (self.x, self.y)


@dataclass
class Step:
    """One command inside a state. required=False means its failure is ignored."""

    name: str
    start: object
    required: bool = True


class StepFailed(Exception):
    """Raised by a state's completion check to send the machine to recovery."""


class _NullLogger:

    def info(self, msg):
        pass

    def warning(self, msg):
        pass

    def error(self, msg):
        pass


class SortingStateMachine:
    """Pick red and green balls and drop each one in the box of its color."""

    def __init__(self, robot, config=None, logger=None, on_transition=None):
        self.robot = robot
        self.config = config or Config()
        self.log = logger or _NullLogger()
        self.on_transition = on_transition

        self.state = None
        self.entered_at = 0.0
        self.target = None
        self.candidates = []
        self.balls = []
        self.sorted = []
        self.skipped = []
        self.unreachable = []
        self.empty_scans = 0
        self.consecutive_failures = 0
        self.last_failure = ''

        self._steps = []
        self._step_index = 0
        self._handle = None

    # ------------------------------------------------------------------ API

    def start(self, now):
        """Start (or restart) the task from IDLE."""
        self.target = None
        self.candidates = []
        self.balls = []
        self.sorted = []
        self.skipped = []
        self.unreachable = []
        self.empty_scans = 0
        self.consecutive_failures = 0
        self.last_failure = ''
        self._transition(State.IDLE, now)

    @property
    def finished(self):
        """Return True once the task reached DONE or ABORTED."""
        return self.state in TERMINAL_STATES

    def step(self, now):
        """Advance the machine. Call this periodically with the current time."""
        if self.state is None or self.finished:
            return

        timeout = self.config.timeouts.get(self.state)
        if timeout is not None and now - self.entered_at > timeout:
            if self._handle is not None and not self._handle.done():
                self._handle.cancel()
            self._fail(f'{self.state.value} timed out after {timeout:.1f} s', now)
            return

        if self.state == State.SCAN:
            self._run_scan(now)
        elif self.state == State.SELECT_BALL:
            self._run_select(now)
        else:
            self._run_steps(now)

    # ---------------------------------------------------------- transitions

    def _transition(self, state, now):
        previous = self.state
        self.state = state
        self.entered_at = now
        self._handle = None
        self._step_index = 0
        self._steps = self._steps_for(state)
        if previous != state or state == State.ERROR_RECOVERY:
            self.log.info(f'{previous.value if previous else "START"} -> {state.value}')
        if self.on_transition is not None:
            self.on_transition(previous, state)
        if state == State.DONE:
            self.log.info(self.summary())
        elif state == State.ABORTED:
            self.log.error(f'task aborted: {self.last_failure}. {self.summary()}')

    def _fail(self, reason, now, count_attempt=True):
        self.last_failure = reason
        self.consecutive_failures += 1
        self.log.warning(f'{self.state.value} failed: {reason}')
        if self.consecutive_failures > self.config.max_consecutive_failures:
            self._transition(State.ABORTED, now)
            return
        if (count_attempt and self.target is not None
                and self.state != State.ERROR_RECOVERY):
            self.target.attempts += 1
        self._transition(State.ERROR_RECOVERY, now)

    def summary(self):
        """One line with what the task achieved so far."""
        red = sum(1 for b in self.sorted if b.color == 'red')
        green = sum(1 for b in self.sorted if b.color == 'green')
        text = f'sorted {len(self.sorted)} balls (red {red}, green {green})'
        if self.skipped:
            text += f', skipped {len(self.skipped)}'
        if self.unreachable:
            text += f', {len(self.unreachable)} out of reach'
        return text

    # -------------------------------------------------------- state bodies

    def _steps_for(self, state):
        robot = self.robot
        cfg = self.config
        t = self.target

        if state == State.IDLE:
            return [
                Step('prepare planning scene', robot.prepare_scene),
                Step('detach any ball', lambda: robot.attach_ball(False), required=False),
                Step('open gripper', lambda: robot.set_gripper(True)),
                Step('move home', lambda: robot.move_named('home')),
            ]
        if state == State.MOVE_ABOVE_BALL:
            return [Step('move above ball', lambda: robot.move_to_pose(
                t.x, t.y, cfg.approach_z, approach_yaw(t.x, t.y)))]
        if state == State.DESCEND:
            return [Step('descend to ball', lambda: robot.move_linear(
                t.x, t.y, cfg.grasp_z, approach_yaw(t.x, t.y)))]
        if state == State.GRASP:
            # The close command may report a failure when a ball blocks the
            # fingers; the finger positions decide if the grasp worked.
            return [Step('close gripper', lambda: robot.set_gripper(False), required=False)]
        if state == State.LIFT:
            return [
                Step('attach ball', lambda: robot.attach_ball(True), required=False),
                Step('lift ball', lambda: robot.move_linear(
                    t.x, t.y, cfg.approach_z, approach_yaw(t.x, t.y))),
            ]
        if state == State.MOVE_TO_BOX:
            bx, by = cfg.boxes[t.color]
            return [Step(f'move to {t.color} box', lambda: robot.move_to_pose(
                bx, by, cfg.place_z, approach_yaw(bx, by)))]
        if state == State.RELEASE:
            return [
                Step('open gripper', lambda: robot.set_gripper(True)),
                Step('detach ball', lambda: robot.attach_ball(False), required=False),
            ]
        if state == State.RETURN_HOME:
            return [Step('move home', lambda: robot.move_named('home'))]
        if state == State.ERROR_RECOVERY:
            return self._recovery_steps()
        return []

    def _recovery_steps(self):
        robot = self.robot
        steps = [
            Step('open gripper', lambda: robot.set_gripper(True), required=False),
            Step('detach ball', lambda: robot.attach_ball(False), required=False),
        ]
        t = self.target
        if t is not None:
            z = self.config.approach_z
            steps.append(Step('back away from ball', lambda: robot.move_linear(
                t.x, t.y, z, approach_yaw(t.x, t.y)), required=False))
        steps.append(Step('move home', lambda: robot.move_named('home')))
        return steps

    def _run_steps(self, now):
        if self._handle is None:
            if self._step_index >= len(self._steps):
                self._complete(now)
                return
            step = self._steps[self._step_index]
            self._handle = step.start()

        if not self._handle.done():
            return

        step = self._steps[self._step_index]
        handle = self._handle
        self._handle = None
        if not handle.succeeded():
            detail = f': {handle.message}' if handle.message else ''
            if step.required:
                self._fail(f'{step.name} failed{detail}', now)
                return
            self.log.warning(f'{step.name} failed{detail} (ignored)')
        self._step_index += 1
        if self._step_index >= len(self._steps):
            self._complete(now)

    def _complete(self, now):
        try:
            next_state = self._on_state_complete()
        except StepFailed as err:
            self._fail(str(err), now)
            return
        self._transition(next_state, now)

    def _on_state_complete(self):
        state = self.state
        if state == State.IDLE:
            return State.SCAN
        if state == State.MOVE_ABOVE_BALL:
            return State.DESCEND
        if state == State.DESCEND:
            return State.GRASP
        if state == State.GRASP:
            if not self.robot.is_holding():
                raise StepFailed('grasp failed: the fingers closed on nothing')
            return State.LIFT
        if state == State.LIFT:
            if not self.robot.is_holding():
                raise StepFailed('ball dropped while lifting')
            return State.MOVE_TO_BOX
        if state == State.MOVE_TO_BOX:
            if not self.robot.is_holding():
                raise StepFailed('ball dropped on the way to the box')
            return State.RELEASE
        if state == State.RELEASE:
            t = self.target
            self.sorted.append(t)
            self.consecutive_failures = 0
            self.log.info(f'placed {t.color} ball from ({t.x:.3f}, {t.y:.3f}) '
                          f'in the {t.color} box')
            self.target = None
            return State.RETURN_HOME
        if state == State.RETURN_HOME:
            return State.SCAN
        if state == State.ERROR_RECOVERY:
            self._handle_retry()
            return State.SCAN
        raise StepFailed(f'no completion rule for {state.value}')

    def _handle_retry(self):
        t = self.target
        self.target = None
        if t is None:
            return
        if t.attempts > self.config.max_retries:
            self.skipped.append(t)
            self.log.error(
                f'skipping {t.color} ball at ({t.x:.3f}, {t.y:.3f}) after '
                f'{t.attempts} failed attempts (last error: {self.last_failure})')
        else:
            self.log.info(f'will retry {t.color} ball at ({t.x:.3f}, {t.y:.3f}) '
                          f'(retry {t.attempts} of {self.config.max_retries})')

    # ---------------------------------------------------------- scan/select

    def _run_scan(self, now):
        if now - self.entered_at < self.config.scan_settle:
            return
        detections = self.robot.latest_detections(self.entered_at + self.config.scan_settle)
        if detections is None:
            return

        self.candidates = self._filter(detections)
        if self.candidates:
            self.empty_scans = 0
            self.consecutive_failures = 0
            self._transition(State.SELECT_BALL, now)
            return

        self.empty_scans += 1
        if self.empty_scans >= self.config.empty_scans_to_finish:
            self._transition(State.DONE, now)
        else:
            self._transition(State.SCAN, now)

    def _filter(self, detections):
        cfg = self.config
        candidates = []
        for color in COLORS:
            for pos in detections.get(color, []):
                x, y = pos[0], pos[1]
                z = pos[2] if len(pos) > 2 else 0.0
                if any(inside_box((x, y), c, cfg.box_half_size, cfg.box_margin)
                       for c in cfg.boxes.values()):
                    continue
                if self._near(self.skipped, color, x, y):
                    continue
                reach = planar_distance((x, y), (0.0, 0.0))
                if not cfg.min_reach <= reach <= cfg.max_reach:
                    if not self._near(self.unreachable, color, x, y):
                        self.unreachable.append(Ball(color, x, y, z))
                        self.log.warning(f'{color} ball at ({x:.3f}, {y:.3f}) is out of '
                                         f'reach ({reach:.3f} m from the base), ignoring it')
                    continue
                candidates.append(Ball(color, x, y, z))
        return candidates

    def _near(self, balls, color, x, y):
        tol = self.config.same_ball_tolerance
        for ball in balls:
            if ball.color == color and planar_distance(ball.xy, (x, y)) <= tol:
                return ball
        return None

    def _run_select(self, now):
        if not self.candidates:
            self._transition(State.SCAN, now)
            return
        # Closest ball first: shortest moves and least risk of hitting others.
        pick = min(self.candidates, key=lambda b: planar_distance(b.xy, (0.0, 0.0)))
        known = self._near(self.balls, pick.color, pick.x, pick.y)
        if known is not None:
            # Same ball as before: keep its attempt count, update its position.
            known.x, known.y, known.z = pick.x, pick.y, pick.z
            pick = known
        else:
            self.balls.append(pick)
        self.target = pick
        self.log.info(f'selected {pick.color} ball at ({pick.x:.3f}, {pick.y:.3f})')
        self._transition(State.MOVE_ABOVE_BALL, now)
