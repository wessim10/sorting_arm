from arm_task_manager.pick_targets import (
    down_orientation, in_reach, pick_waypoints, place_waypoint)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, MoveItErrorCodes, OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FINGER_JOINTS = ['finger_left_joint', 'finger_right_joint']
BALL_NAMES = ['ball_red_1', 'ball_red_2', 'ball_green_1', 'ball_green_2']


class PickPlaceTest(Node):
    # Pick one ball at a fixed position and drop it into a box (Phase 5 test).

    def __init__(self):
        super().__init__('pick_place_test')
        self.declare_parameter('ball_name', 'ball_red_1')
        self.declare_parameter('ball_x', 0.30)
        self.declare_parameter('ball_y', 0.12)
        self.declare_parameter('box_x', -0.12)
        self.declare_parameter('box_y', -0.30)
        self.declare_parameter('open_position', 0.02)
        self.declare_parameter('grip_position', 0.011)
        self.declare_parameter('scaling', 0.3)
        # Pilz PTP moves all joints together along a straight line in joint space,
        # so the arm goes directly to the goal. Use pipeline:=ompl to compare.
        self.declare_parameter('pipeline', 'pilz_industrial_motion_planner')
        self.declare_parameter('planner', 'PTP')
        self.scaling = float(self.get_parameter('scaling').value)

        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.exec_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        # Gazebo DetachableJoint topics, bridged from ROS in arm_gazebo/sim.launch.py.
        self.attach_pubs = {
            name: self.create_publisher(Empty, f'/sorting_arm/{name}/attach', 10)
            for name in BALL_NAMES}
        self.detach_pubs = {
            name: self.create_publisher(Empty, f'/sorting_arm/{name}/detach', 10)
            for name in BALL_NAMES}
        # Joint state reported by each DetachableJoint plugin: 'attached' or 'detached'.
        # The plugin publishes only when the state changes.
        self.state_changes = {name: [] for name in BALL_NAMES}
        for name in BALL_NAMES:
            self.create_subscription(
                String, f'/sorting_arm/{name}/state',
                lambda msg, ball=name: self.state_changes[ball].append(msg.data), 10)

    def param(self, name):
        return float(self.get_parameter(name).value)

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def send_action(self, client, goal, timeout):
        handle = self.wait(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error('goal rejected or no answer')
            return None
        response = self.wait(handle.get_result_async(), timeout)
        return None if response is None else response.result

    def pose(self, xyz):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = down_orientation(xyz[0], xyz[1])
        return pose

    def plan_request(self, goal):
        request = goal.request
        request.group_name = 'arm'
        request.pipeline_id = str(self.get_parameter('pipeline').value)
        request.planner_id = str(self.get_parameter('planner').value)
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = self.scaling
        request.max_acceleration_scaling_factor = self.scaling
        request.start_state.is_diff = True
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return request

    def run_move_goal(self, goal, label):
        result = self.send_action(self.move_client, goal, 60.0)
        ok = result is not None and result.error_code.val == MoveItErrorCodes.SUCCESS
        code = 'no result' if result is None else result.error_code.val
        self.log_step(label, ok, code)
        return ok

    def move_to(self, xyz, label):
        goal = MoveGroup.Goal()
        request = self.plan_request(goal)

        position = PositionConstraint()
        position.header.frame_id = 'world'
        position.link_name = 'tcp'
        region = SolidPrimitive()
        region.type = SolidPrimitive.SPHERE
        region.dimensions = [0.005]
        position.constraint_region.primitives.append(region)
        position.constraint_region.primitive_poses.append(self.pose(xyz))
        position.weight = 1.0

        orientation = OrientationConstraint()
        orientation.header.frame_id = 'world'
        orientation.link_name = 'tcp'
        orientation.orientation = self.pose(xyz).orientation
        orientation.absolute_x_axis_tolerance = 0.05
        orientation.absolute_y_axis_tolerance = 0.05
        orientation.absolute_z_axis_tolerance = 0.05
        orientation.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(position)
        constraints.orientation_constraints.append(orientation)
        request.goal_constraints.append(constraints)
        return self.run_move_goal(goal, label)

    def move_home(self, label):
        goal = MoveGroup.Goal()
        request = self.plan_request(goal)
        constraints = Constraints()
        for name in ARM_JOINTS:
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = 0.0
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        request.goal_constraints.append(constraints)
        return self.run_move_goal(goal, label)

    def move_linear(self, xyz, label):
        request = GetCartesianPath.Request()
        request.header.frame_id = 'world'
        request.start_state.is_diff = True
        request.group_name = 'arm'
        request.link_name = 'tcp'
        request.waypoints = [self.pose(xyz)]
        request.max_step = 0.005
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        for name in ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor'):
            if hasattr(request, name):
                setattr(request, name, self.scaling)

        response = self.wait(self.cartesian_client.call_async(request), 10.0)
        if response is None or response.fraction < 0.95:
            fraction = 'no answer' if response is None else f'{response.fraction:.2f}'
            self.log_step(label, False, f'cartesian path fraction {fraction}')
            return False

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        result = self.send_action(self.exec_client, goal, 30.0)
        ok = result is not None and result.error_code.val == MoveItErrorCodes.SUCCESS
        code = 'no result' if result is None else result.error_code.val
        self.log_step(label, ok, code)
        return ok

    def gripper(self, position, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = FINGER_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(position), float(position)]
        point.time_from_start = Duration(sec=1)
        goal.trajectory.points.append(point)
        result = self.send_action(self.gripper_client, goal, 10.0)
        if result is None:
            self.log_step(label, False, 'no result')
            return False
        ok = result.error_code == 0
        self.log_step(label, ok, result.error_code)
        return ok

    def wait_for_subscriber(self, publisher):
        for _ in range(50):
            if publisher.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return publisher.get_subscription_count() > 0

    def spin_for(self, seconds):
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def release_all_balls(self):
        # Gazebo starts every DetachableJoint attached. Free all balls before moving,
        # or the arm drags them along. A ball that is already free reports nothing.
        for name in BALL_NAMES:
            if not self.wait_for_subscriber(self.detach_pubs[name]):
                self.log_step('free all balls', False, 'no subscriber: is the bridge running?')
                return False
            self.detach_pubs[name].publish(Empty())
        self.spin_for(1.0)
        freed = [name for name in BALL_NAMES if 'detached' in self.state_changes[name]]
        self.log_step(f'free all balls (were attached: {", ".join(freed) or "none"})', True, 0)
        return True

    def joint_command(self, name, attach, label):
        publisher = self.attach_pubs[name] if attach else self.detach_pubs[name]
        expected = 'attached' if attach else 'detached'
        if not self.wait_for_subscriber(publisher):
            self.log_step(label, False, 'no subscriber: is the bridge running?')
            return False
        seen = len(self.state_changes[name])
        publisher.publish(Empty())
        # Wait for Gazebo to confirm the new joint state.
        for _ in range(60):
            rclpy.spin_once(self, timeout_sec=0.05)
            if expected in self.state_changes[name][seen:]:
                self.log_step(label, True, 0)
                return True
        self.log_step(label, False, f'Gazebo did not report {expected}')
        return False

    def log_step(self, label, ok, code):
        if ok:
            self.get_logger().info(f'[OK]   {label}')
        else:
            self.get_logger().error(f'[FAIL] {label} (code {code})')

    def wait_for_servers(self):
        for name, client in (('/move_action', self.move_client),
                             ('/execute_trajectory', self.exec_client),
                             ('gripper_controller', self.gripper_client)):
            if not client.wait_for_server(timeout_sec=30.0):
                self.get_logger().error(f'{name} not available')
                return False
        if not self.cartesian_client.wait_for_service(timeout_sec=30.0):
            self.get_logger().error('/compute_cartesian_path not available')
            return False
        return True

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
