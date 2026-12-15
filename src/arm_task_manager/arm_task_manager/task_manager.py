import time

from arm_task_manager.arm_motion import ArmMotion
from arm_task_manager.pick_targets import pick_waypoints, place_waypoint
from arm_task_manager.sorting_logic import BALLS, drop_point, plan_targets
from geometry_msgs.msg import PoseArray
import rclpy
from std_msgs.msg import Empty


class TaskManager(ArmMotion):
    # Sort every ball on the table into the box of its color (Phase 6).
    # Cycle: look from home -> pick the nearest ball -> drop it in its box -> home.
    # A failed pick is retried once; a ball that fails twice is skipped.

    def __init__(self):
        super().__init__('task_manager')
        self.declare_parameter('max_attempts', 2)
        self.declare_parameter('scan_time', 2.0)
        self.max_attempts = int(self.get_parameter('max_attempts').value)
        self.latest = {'red': None, 'green': None}
        self.received = {'red': 0, 'green': 0}
        for color in ('red', 'green'):
            self.create_subscription(
                PoseArray, f'/vision/{color}_balls',
                lambda msg, c=color: self.on_detections(c, msg), 10)
        self.done, self.skipped = [], []
        self.attempts = dict.fromkeys(BALLS, 0)
        self.placed = {'red': 0, 'green': 0}

    def on_detections(self, color, msg):
        self.latest[color] = [(color, p.position.x, p.position.y) for p in msg.poses]
        self.received[color] += 1

    def scan(self):
        # Use only images taken after the arm reached home: wait for new messages
        # on both topics, then a little longer for a settled image.
        before = dict(self.received)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(self.received[c] >= before[c] + 3 for c in self.received):
                break
        else:
            self.get_logger().error('no vision data: is ball_detector running?')
            return None
        self.spin_for(float(self.get_parameter('scan_time').value))
        return self.latest['red'] + self.latest['green']

    def pick_and_place(self, name, color, x, y):
        above, grasp = pick_waypoints(x, y)
        release = place_waypoint(*drop_point(color, self.placed[color]))
        opened = self.param('open_position')
        steps = [
            lambda: self.gripper(opened, 'open gripper'),
            lambda: self.move_to(above, f'move above {name}'),
            lambda: self.move_linear(grasp, 'descend to the ball'),
            lambda: self.joint_command(name, True, f'attach {name}'),
            lambda: self.gripper(self.param('grip_position'), 'close gripper'),
            lambda: self.move_linear(above, 'lift the ball'),
            lambda: self.move_to(release, f'move above the {color} box'),
            lambda: self.joint_command(name, False, f'drop {name}'),
            lambda: self.gripper(opened, 'open gripper'),
            lambda: self.move_home('return home'),
        ]
        return all(step() for step in steps)

    def recover(self, name):
        # Leave the arm in a known state: ball released, gripper open, arm at home.
        self.get_logger().warn(f'recovering after a failed pick of {name}')
        self.detach_pubs[name].publish(Empty())
        self.spin_for(0.5)
        self.gripper(self.param('open_position'), 'open gripper')
        if not self.move_home('return home'):
            # Retry once from wherever the arm stopped.
            return self.move_home('return home (second try)')
        return True

    def run(self):
        if not self.wait_for_servers():
            return False
        if not (self.release_all_balls()
                and self.gripper(self.param('open_position'), 'open gripper')
                and self.move_home('go home')):
            return False

        for cycle in range(1, 13):
            detections = self.scan()
            if detections is None:
                return False
            candidates = [n for n in BALLS if n not in self.done and n not in self.skipped]
            targets = plan_targets(detections, candidates)
            self.get_logger().info(
                f'cycle {cycle}: {len(detections)} detection(s), '
                f'{len(targets)} ball(s) to sort')
            if not targets:
                break
            name, color, x, y = targets[0]
            self.attempts[name] += 1
            self.get_logger().info(
                f'--- {name} ({color}) at ({x:.3f}, {y:.3f}), '
                f'attempt {self.attempts[name]}/{self.max_attempts} ---')
            if self.pick_and_place(name, color, x, y):
                self.done.append(name)
                self.placed[color] += 1
                continue
            if not self.recover(name):
                self.get_logger().error('cannot return home, stopping')
                return False
            if self.attempts[name] >= self.max_attempts:
                self.skipped.append(name)
                self.get_logger().error(f'skipping {name} after {self.attempts[name]} attempts')

        self.get_logger().info(
            f'sorting finished: sorted {len(self.done)} {self.done}, '
            f'skipped {len(self.skipped)} {self.skipped}')
        return not self.skipped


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
