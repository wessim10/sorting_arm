from arm_task_manager.arm_motion import ArmMotion, BALL_NAMES
from arm_task_manager.pick_targets import in_reach, pick_waypoints, place_waypoint
import rclpy


class PickPlaceTest(ArmMotion):
    # Pick one ball at a fixed position and drop it into a box (Phase 5 test).

    def __init__(self):
        super().__init__('pick_place_test')
        self.declare_parameter('ball_name', 'ball_red_1')
        self.declare_parameter('ball_x', 0.30)
        self.declare_parameter('ball_y', 0.12)
        self.declare_parameter('box_x', -0.12)
        self.declare_parameter('box_y', -0.30)

    def run(self):
        name = str(self.get_parameter('ball_name').value)
        if name not in BALL_NAMES:
            self.get_logger().error(f'unknown ball {name}, expected one of {BALL_NAMES}')
            return False
        ball = (self.param('ball_x'), self.param('ball_y'))
        box = (self.param('box_x'), self.param('box_y'))
        for what, (x, y) in (('ball', ball), ('box', box)):
            if not in_reach(x, y):
                self.get_logger().error(f'{what} at ({x:.3f}, {y:.3f}) is out of reach')
                return False
        if not self.wait_for_servers():
            return False

        above, grasp = pick_waypoints(*ball)
        release = place_waypoint(*box)
        opened = self.param('open_position')
        grip = self.param('grip_position')
        self.get_logger().info(
            f'pick {name} at ({ball[0]:.3f}, {ball[1]:.3f}), '
            f'place at ({box[0]:.3f}, {box[1]:.3f})')

        steps = [
            self.release_all_balls,
            lambda: self.gripper(opened, 'open gripper'),
            lambda: self.move_to(above, 'move above the ball'),
            lambda: self.move_linear(grasp, 'descend to the ball'),
            lambda: self.joint_command(name, True, f'attach {name} to the gripper'),
            lambda: self.gripper(grip, 'close gripper'),
            lambda: self.move_linear(above, 'lift the ball'),
            lambda: self.move_to(release, 'move above the box'),
            lambda: self.joint_command(name, False, f'detach {name} (drop)'),
            lambda: self.gripper(opened, 'open gripper'),
            lambda: self.move_home('return home'),
        ]
        for step in steps:
            if not step():
                self.get_logger().error('pick and place stopped')
                return False
        self.get_logger().info('pick and place finished')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceTest()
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
