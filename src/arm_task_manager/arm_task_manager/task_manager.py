import time

from arm_task_manager import state_machine as sm
from arm_task_manager.arm_motion import ArmMotion
from arm_task_manager.pick_targets import pick_waypoints, place_waypoint
from arm_task_manager.sorting_logic import (BALLS, drop_point, parse_positions,
                                            plan_targets, set_start_positions)
from geometry_msgs.msg import PoseArray
import rclpy
from std_msgs.msg import Empty


class TaskManager(ArmMotion):
    # Sort every ball on the table into the box of its color (Phase 6).
    # Runs the state machine of state_machine.py. Each state has a watchdog
    # timeout; a failed pick goes to ERROR_RECOVERY and is retried up to
    # max_attempts times, then the ball is skipped.

    def __init__(self):
        super().__init__('task_manager')
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('scan_time', 2.0)
        self.max_attempts = int(self.get_parameter('max_attempts').value)
        # Test mode: the test runner moved the balls and tells us where they are.
        self.declare_parameter('ball_positions', '')
        positions = parse_positions(self.get_parameter('ball_positions').value)
        if positions:
            set_start_positions(positions)
            self.get_logger().info(f'test mode, ball start positions: {positions}')
        self.latest = {'red': None, 'green': None}
        self.received = {'red': 0, 'green': 0}
        for color in ('red', 'green'):
            self.create_subscription(
                PoseArray, f'/vision/{color}_balls',
                lambda msg, c=color: self.on_detections(c, msg), 10)
        self.done, self.skipped = [], []
        self.attempts = dict.fromkeys(BALLS, 0)
        self.placed = {'red': 0, 'green': 0}
        self.detections = []
        self.target = None  # (name, color, x, y)
        self.at_home = False
        self.actions = {
            sm.IDLE: self.do_idle,
            sm.SCAN: self.do_scan,
            sm.SELECT_BALL: self.do_select,
            sm.MOVE_ABOVE_BALL: self.do_move_above,
            sm.DESCEND: self.do_descend,
            sm.GRASP: self.do_grasp,
            sm.LIFT: self.do_lift,
            sm.MOVE_TO_BOX: self.do_move_to_box,
            sm.RELEASE: self.do_release,
            sm.RETURN_HOME: self.do_return_home,
            sm.ERROR_RECOVERY: self.do_recover,
        }

    def on_detections(self, color, msg):
        self.latest[color] = [(color, p.position.x, p.position.y) for p in msg.poses]
        self.received[color] += 1

    # ---------------- state actions: each returns True on success ----------------

    def do_idle(self):
        self.at_home = (self.wait_for_servers()
                        and self.wait_for_bridge()
                        and self.release_all_balls()
                        and self.gripper(self.param('open_position'), 'open gripper')
                        and self.move_home('go home'))
        return self.at_home

    def wait_for_bridge(self):
        # At start-up the Gazebo bridge can take a moment to be seen. Wait for it
        # (up to the IDLE timeout) instead of failing at once.
        while not self.watchdog_expired():
            if all(p.get_subscription_count() > 0 for p in self.detach_pubs.values()):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().error('Gazebo bridge not found: is sim.launch.py running?')
        return False

    def do_scan(self):
        # Use only images taken with the arm at home: wait for new messages on
        # both topics, then a little longer for a settled image.
        before = dict(self.received)
        while not self.watchdog_expired():
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(self.received[c] >= before[c] + 3 for c in self.received):
                break
        else:
            self.get_logger().error('no vision data: is ball_detector running?')
            return False
        self.spin_for(float(self.get_parameter('scan_time').value))
        self.detections = self.latest['red'] + self.latest['green']
        return True

    def do_select(self):
        candidates = [n for n in BALLS if n not in self.done and n not in self.skipped]
        targets = plan_targets(self.detections, candidates)
        self.get_logger().info(
            f'{len(self.detections)} detection(s), {len(targets)} ball(s) to sort')
        if not targets:
            self.target = None
            return False
        self.target = targets[0]
        name, color, x, y = self.target
        self.attempts[name] += 1
        self.get_logger().info(
            f'target {name} ({color}) at ({x:.3f}, {y:.3f}), '
            f'attempt {self.attempts[name]}/{self.max_attempts}')
        return True

    def do_move_above(self):
        self.at_home = False
        name, _, x, y = self.target
        above, _ = pick_waypoints(x, y)
        return (self.gripper(self.param('open_position'), 'open gripper')
                and self.move_to(above, f'move above {name}'))

    def do_descend(self):
        _, _, x, y = self.target
        return self.move_linear(pick_waypoints(x, y)[1], 'descend to the ball')

    def do_grasp(self):
        name = self.target[0]
        return (self.joint_command(name, True, f'attach {name}')
                and self.gripper(self.param('grip_position'), 'close gripper'))

    def do_lift(self):
        _, _, x, y = self.target
        return self.move_linear(pick_waypoints(x, y)[0], 'lift the ball')

    def do_move_to_box(self):
        color = self.target[1]
        release = place_waypoint(*drop_point(color, self.placed[color]))
        return self.move_to(release, f'move above the {color} box')

    def do_release(self):
        name, color = self.target[0], self.target[1]
        ok = (self.joint_command(name, False, f'drop {name}')
              and self.gripper(self.param('open_position'), 'open gripper'))
        if ok:
            self.done.append(name)
            self.placed[color] += 1
        return ok

    def do_return_home(self):
        self.at_home = self.move_home('return home')
        return self.at_home

    def do_recover(self):
        # Leave the arm in a known state: ball released, gripper open, arm at home.
        if self.target is not None:
            name = self.target[0]
            if name not in self.done:
                self.detach_pubs[name].publish(Empty())
                if self.attempts[name] >= self.max_attempts:
                    self.skipped.append(name)
                    self.get_logger().error(
                        f'skipping {name} after {self.attempts[name]} attempts')
        self.spin_for(0.5)
        self.gripper(self.param('open_position'), 'open gripper')
        self.at_home = (self.move_home('return home')
                        or self.move_home('return home (second try)'))
        return self.at_home

    # ---------------- state machine loop ----------------

    def run_state(self, state):
        # Run one state under its watchdog. Returns True on success.
        timeout = sm.TIMEOUTS[state]
        self.deadline = time.monotonic() + timeout
        start = time.monotonic()
        try:
            ok = bool(self.actions[state]())
        finally:
            self.deadline = None
        elapsed = time.monotonic() - start
        if elapsed >= timeout:
            self.get_logger().error(f'WATCHDOG: {state} exceeded its {timeout:.0f} s timeout')
            ok = False
        return ok, elapsed

    def run(self):
        state = sm.IDLE
        for _ in range(300):  # hard limit on transitions
            if state in sm.FINAL_STATES:
                break
            ok, elapsed = self.run_state(state)
            has_target = self.target is not None
            new_state = sm.next_state(state, ok, has_target, self.at_home)
            # rclpy needs one severity per logging call site, hence two calls.
            if ok or state == sm.SELECT_BALL:
                if state == sm.SELECT_BALL and not has_target:
                    result = ('no ball left' if self.at_home
                              else 'no ball seen, final check from home')
                else:
                    result = 'ok'
                self.get_logger().info(
                    f'STATE {state} -> {new_state} ({result}, {elapsed:.1f} s)')
            else:
                self.get_logger().warn(
                    f'STATE {state} -> {new_state} (failed, {elapsed:.1f} s)')
            state = new_state

        self.get_logger().info(
            f'{state}: sorted {len(self.done)} {self.done}, '
            f'skipped {len(self.skipped)} {self.skipped}')
        return state == sm.DONE and not self.skipped


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
