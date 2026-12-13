"""
ROS 2 node that runs the sorting state machine.

Inputs:  /vision/red_balls, /vision/green_balls (geometry_msgs/PoseArray)
         /joint_states (sensor_msgs/JointState)
Outputs: MoveIt 2 move_group (move_action, compute_cartesian_path,
         execute_trajectory, apply_planning_scene)
         /gripper_controller/follow_joint_trajectory
         /task_manager/state (std_msgs/String)
Service: /task_manager/start (std_srvs/Trigger) restarts the task.
"""

from arm_task_manager.geometry import top_down_quaternion
from arm_task_manager.state_machine import (
    Config, DEFAULT_TIMEOUTS, Handle, RobotInterface, SortingStateMachine)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseArray
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, BoundingVolume, CollisionObject, Constraints,
    JointConstraint, MoveItErrorCodes, OrientationConstraint, PlanningScene,
    PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
FINGER_JOINTS = ['finger_left_joint', 'finger_right_joint']
GRIPPER_LINKS = ['tcp', 'gripper_base', 'finger_left', 'finger_right', 'link6']
HELD_BALL_ID = 'held_ball'


def moveit_error_name(code):
    """Turn a MoveItErrorCodes value into a readable name."""
    for name in dir(MoveItErrorCodes):
        if name.isupper() and getattr(MoveItErrorCodes, name) == code:
            return name
    return str(code)


class AsyncHandle(Handle):
    """Handle that is completed later by a ROS callback."""

    def __init__(self):
        super().__init__(success=False)
        self._done = False
        self._goal_handle = None
        self._cancelled = False

    def done(self):
        return self._done

    def finish(self, success, message=''):
        if self._done:
            return
        self._done = True
        self._success = success
        self.message = message

    def cancel(self):
        self._cancelled = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self.finish(False, 'cancelled')


def send_action(client, goal, is_success, handle=None):
    """Send an action goal and complete a handle when the result arrives."""
    handle = handle or AsyncHandle()
    if not client.server_is_ready():
        handle.finish(False, f'action server {client._action_name} not available')
        return handle

    def on_result(future):
        try:
            result = future.result().result
        except Exception as err:  # noqa: B902 - report any transport error
            handle.finish(False, f'result error: {err}')
            return
        ok, message = is_success(result)
        handle.finish(ok, message)

    def on_goal(future):
        try:
            goal_handle = future.result()
        except Exception as err:  # noqa: B902
            handle.finish(False, f'goal error: {err}')
            return
        if not goal_handle.accepted:
            handle.finish(False, 'goal rejected')
            return
        handle._goal_handle = goal_handle
        if handle._cancelled:
            goal_handle.cancel_goal_async()
            return
        goal_handle.get_result_async().add_done_callback(on_result)

    client.send_goal_async(goal).add_done_callback(on_goal)
    return handle


def moveit_result_ok(result):
    """Check a MoveGroup or ExecuteTrajectory result."""
    code = result.error_code.val
    if code == MoveItErrorCodes.SUCCESS:
        return True, ''
    return False, f'MoveIt error {moveit_error_name(code)}'


def make_pose(x, y, z, yaw):
    """Pose of the tool pointing down at (x, y, z)."""
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    qx, qy, qz, qw = top_down_quaternion(yaw)
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def box_object(object_id, frame_id, size, center):
    """Collision box with the given size (sx, sy, sz) and center (x, y, z)."""
    obj = CollisionObject()
    obj.id = object_id
    obj.header.frame_id = frame_id
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [float(v) for v in size]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
    pose.orientation.w = 1.0
    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


class TaskManager(Node, RobotInterface):
    """Connects the sorting state machine to vision, MoveIt 2 and the gripper."""

    def __init__(self):
        super().__init__('task_manager')
        p = self.declare_parameter
        p('auto_start', True)
        p('rate', 10.0)
        p('frame_id', 'world')
        p('arm_group', 'arm')
        p('tool_link', 'tcp')
        p('home_joints', [0.0] * 6)
        p('velocity_scaling', 0.3)
        p('acceleration_scaling', 0.3)
        p('planning_time', 5.0)
        p('planning_attempts', 5)
        p('position_tolerance', 0.005)
        p('orientation_tolerance', 0.05)
        p('cartesian_step', 0.005)
        p('cartesian_min_fraction', 0.95)
        p('gripper_action', '/gripper_controller/follow_joint_trajectory')
        p('gripper_open', 0.02)
        p('gripper_closed', 0.0)
        p('gripper_time', 1.0)
        # With a 4 cm ball the fingers stop near 0.01 m; empty they reach 0.
        p('holding_min', 0.004)
        p('holding_max', 0.017)
        p('ball_radius', 0.02)
        p('table_size', [1.2, 0.9, 0.04])
        p('table_center', [0.0, 0.0, -0.021])
        p('red_box', [-0.12, -0.30])
        p('green_box', [0.12, -0.30])
        p('box_size', 0.20)
        p('box_height', 0.08)
        p('box_wall', 0.01)
        defaults = Config()
        for name in ('approach_z', 'grasp_z', 'place_z', 'min_reach', 'max_reach',
                     'box_margin', 'same_ball_tolerance', 'scan_settle'):
            p(name, getattr(defaults, name))
        for name in ('max_retries', 'empty_scans_to_finish', 'max_consecutive_failures'):
            p(name, getattr(defaults, name))
        for state, seconds in DEFAULT_TIMEOUTS.items():
            p(f'timeouts.{state.value.lower()}', seconds)

        self.frame_id = self.param('frame_id')
        self.finger_positions = {}
        self.detections = {}
        self.ball_attached = False

        self.move_client = ActionClient(self, MoveGroup, 'move_action')
        self.execute_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, self.param('gripper_action'))
        self.cartesian_client = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.scene_client = self.create_client(ApplyPlanningScene, 'apply_planning_scene')

        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(
            PoseArray, '/vision/red_balls', lambda m: self.on_balls('red', m), 10)
        self.create_subscription(
            PoseArray, '/vision/green_balls', lambda m: self.on_balls('green', m), 10)
        self.state_pub = self.create_publisher(String, '/task_manager/state', 10)
        self.create_service(Trigger, '/task_manager/start', self.on_start)

        self.machine = SortingStateMachine(
            self, self.build_config(), logger=self.get_logger(),
            on_transition=self.on_transition)
        self.start_requested = self.param('auto_start')
        self.last_wait_log = None
        self.create_timer(1.0 / self.param('rate'), self.tick)
        self.get_logger().info('task_manager started, waiting for MoveIt and the gripper')

    # ------------------------------------------------------------- helpers

    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def build_config(self):
        timeouts = {state: float(self.param(f'timeouts.{state.value.lower()}'))
                    for state in DEFAULT_TIMEOUTS}
        return Config(
            boxes={'red': tuple(self.param('red_box')),
                   'green': tuple(self.param('green_box'))},
            box_half_size=self.param('box_size') / 2.0,
            box_margin=self.param('box_margin'),
            approach_z=self.param('approach_z'),
            grasp_z=self.param('grasp_z'),
            place_z=self.param('place_z'),
            min_reach=self.param('min_reach'),
            max_reach=self.param('max_reach'),
            max_retries=self.param('max_retries'),
            same_ball_tolerance=self.param('same_ball_tolerance'),
            scan_settle=self.param('scan_settle'),
            empty_scans_to_finish=self.param('empty_scans_to_finish'),
            max_consecutive_failures=self.param('max_consecutive_failures'),
            timeouts=timeouts)

    def missing_interfaces(self):
        missing = []
        for client in (self.move_client, self.execute_client, self.gripper_client):
            if not client.server_is_ready():
                missing.append(client._action_name)
        for client in (self.cartesian_client, self.scene_client):
            if not client.service_is_ready():
                missing.append(client.srv_name)
        if not all(j in self.finger_positions for j in FINGER_JOINTS):
            missing.append('/joint_states')
        return missing

    # ----------------------------------------------------------- callbacks

    def on_joint_states(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in FINGER_JOINTS:
                self.finger_positions[name] = position

    def on_balls(self, color, msg):
        balls = [(p.position.x, p.position.y, p.position.z) for p in msg.poses]
        self.detections[color] = (self.now(), balls)

    def on_start(self, request, response):
        if self.machine.state is not None and not self.machine.finished:
            response.success = False
            response.message = f'task already running (state {self.machine.state.value})'
            return response
        self.start_requested = True
        response.success = True
        response.message = 'task will start'
        return response

    def on_transition(self, previous, state):
        self.state_pub.publish(String(data=state.value))

    def tick(self):
        if self.start_requested:
            missing = self.missing_interfaces()
            if missing:
                now = self.now()
                if self.last_wait_log is None or now - self.last_wait_log > 5.0:
                    self.get_logger().info(f'waiting for: {", ".join(missing)}')
                    self.last_wait_log = now
                return
            self.start_requested = False
            self.machine.config = self.build_config()
            self.machine.start(self.now())
        self.machine.step(self.now())

    # ------------------------------------------------- RobotInterface: MoveIt

    def _motion_request(self, goal):
        req = goal.request
        req.group_name = self.param('arm_group')
        req.num_planning_attempts = int(self.param('planning_attempts'))
        req.allowed_planning_time = float(self.param('planning_time'))
        req.max_velocity_scaling_factor = float(self.param('velocity_scaling'))
        req.max_acceleration_scaling_factor = float(self.param('acceleration_scaling'))
        req.start_state.is_diff = True
        req.workspace_parameters.header.frame_id = self.frame_id
        req.workspace_parameters.min_corner.x = -1.0
        req.workspace_parameters.min_corner.y = -1.0
        req.workspace_parameters.min_corner.z = -0.1
        req.workspace_parameters.max_corner.x = 1.0
        req.workspace_parameters.max_corner.y = 1.0
        req.workspace_parameters.max_corner.z = 1.2
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return req

    def move_named(self, name):
        if name != 'home':
            return Handle(False, f'unknown named target {name}')
        goal = MoveGroup.Goal()
        req = self._motion_request(goal)
        constraints = Constraints(name='home')
        for joint, value in zip(ARM_JOINTS, self.param('home_joints')):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=joint, position=float(value),
                tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        req.goal_constraints.append(constraints)
        return send_action(self.move_client, goal, moveit_result_ok)

    def move_to_pose(self, x, y, z, yaw):
        goal = MoveGroup.Goal()
        req = self._motion_request(goal)
        pose = make_pose(x, y, z, yaw)
        tool = self.param('tool_link')

        position = PositionConstraint()
        position.header.frame_id = self.frame_id
        position.link_name = tool
        region = SolidPrimitive(type=SolidPrimitive.SPHERE,
                                dimensions=[float(self.param('position_tolerance'))])
        center = Pose()
        center.position = pose.position
        center.orientation.w = 1.0
        position.constraint_region = BoundingVolume(
            primitives=[region], primitive_poses=[center])
        position.weight = 1.0

        tol = float(self.param('orientation_tolerance'))
        orientation = OrientationConstraint()
        orientation.header.frame_id = self.frame_id
        orientation.link_name = tool
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = tol
        orientation.absolute_y_axis_tolerance = tol
        orientation.absolute_z_axis_tolerance = tol
        orientation.weight = 1.0

        req.goal_constraints.append(Constraints(
            name='tool_pose', position_constraints=[position],
            orientation_constraints=[orientation]))
        return send_action(self.move_client, goal, moveit_result_ok)

    def move_linear(self, x, y, z, yaw):
        handle = AsyncHandle()
        if not self.cartesian_client.service_is_ready():
            handle.finish(False, 'compute_cartesian_path not available')
            return handle

        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame_id
        req.start_state.is_diff = True
        req.group_name = self.param('arm_group')
        req.link_name = self.param('tool_link')
        req.waypoints = [make_pose(x, y, z, yaw)]
        req.max_step = float(self.param('cartesian_step'))
        req.avoid_collisions = True
        # Field names changed between MoveIt releases; set what this one has.
        for name, value in (('jump_threshold', 0.0),
                            ('max_velocity_scaling_factor', self.param('velocity_scaling')),
                            ('max_acceleration_scaling_factor',
                             self.param('acceleration_scaling'))):
            if hasattr(req, name):
                setattr(req, name, float(value))

        min_fraction = float(self.param('cartesian_min_fraction'))

        def on_path(future):
            if handle.done():
                return
            try:
                res = future.result()
            except Exception as err:  # noqa: B902
                handle.finish(False, f'cartesian path error: {err}')
                return
            if res.fraction < min_fraction:
                handle.finish(False, f'only {res.fraction * 100:.0f}% of the straight '
                                     'line could be planned')
                return
            goal = ExecuteTrajectory.Goal(trajectory=res.solution)
            send_action(self.execute_client, goal, moveit_result_ok, handle)

        self.cartesian_client.call_async(req).add_done_callback(on_path)
        return handle

    def _apply_scene(self, scene):
        handle = AsyncHandle()
        if not self.scene_client.service_is_ready():
            handle.finish(False, 'apply_planning_scene not available')
            return handle

        def on_done(future):
            try:
                ok = future.result().success
            except Exception as err:  # noqa: B902
                handle.finish(False, f'planning scene error: {err}')
                return
            handle.finish(ok, '' if ok else 'planning scene update refused')

        self.scene_client.call_async(
            ApplyPlanningScene.Request(scene=scene)).add_done_callback(on_done)
        return handle

    def prepare_scene(self):
        frame = self.frame_id
        objects = [box_object('table', frame, self.param('table_size'),
                              self.param('table_center'))]
        size = self.param('box_size')
        height = self.param('box_height')
        wall = self.param('box_wall')
        offset = size / 2.0 - wall / 2.0
        for color in ('red', 'green'):
            bx, by = self.param(f'{color}_box')
            z = height / 2.0
            walls = [
                ((wall, size, height), (bx + offset, by, z)),
                ((wall, size, height), (bx - offset, by, z)),
                ((size, wall, height), (bx, by + offset, z)),
                ((size, wall, height), (bx, by - offset, z)),
            ]
            for i, (dims, center) in enumerate(walls):
                objects.append(box_object(f'{color}_box_wall_{i}', frame, dims, center))
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = objects
        return self._apply_scene(scene)

    def attach_ball(self, attached):
        if not attached and not self.ball_attached:
            return Handle()
        tool = self.param('tool_link')
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        aco = AttachedCollisionObject(link_name=tool, touch_links=GRIPPER_LINKS)
        aco.object.id = HELD_BALL_ID
        aco.object.header.frame_id = tool
        if attached:
            sphere = SolidPrimitive(type=SolidPrimitive.SPHERE,
                                    dimensions=[float(self.param('ball_radius'))])
            pose = Pose()
            pose.orientation.w = 1.0
            aco.object.primitives.append(sphere)
            aco.object.primitive_poses.append(pose)
            aco.object.operation = CollisionObject.ADD
        else:
            # Detaching puts the object back in the world; remove it there too.
            aco.object.operation = CollisionObject.REMOVE
            gone = CollisionObject(id=HELD_BALL_ID, operation=CollisionObject.REMOVE)
            gone.header.frame_id = self.frame_id
            scene.world.collision_objects.append(gone)
        scene.robot_state.attached_collision_objects.append(aco)
        # Track the request: a refused detach must not be retried forever.
        self.ball_attached = attached
        return self._apply_scene(scene)

    # ------------------------------------------------ RobotInterface: gripper

    def set_gripper(self, open_gripper):
        target = float(self.param('gripper_open' if open_gripper else 'gripper_closed'))
        seconds = float(self.param('gripper_time'))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(FINGER_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [target, target]
        point.time_from_start = Duration(sec=int(seconds),
                                         nanosec=int((seconds % 1.0) * 1e9))
        goal.trajectory.points = [point]

        def ok(result):
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                return True, ''
            return False, f'gripper error {result.error_code} {result.error_string}'.strip()

        return send_action(self.gripper_client, goal, ok)

    def is_holding(self):
        low = self.param('holding_min')
        high = self.param('holding_max')
        positions = [self.finger_positions.get(j) for j in FINGER_JOINTS]
        if any(p is None for p in positions):
            return False
        return all(low <= p <= high for p in positions)

    # ------------------------------------------------- RobotInterface: vision

    def latest_detections(self, since):
        if not all(c in self.detections for c in ('red', 'green')):
            return None
        if any(self.detections[c][0] < since for c in ('red', 'green')):
            return None
        return {c: list(self.detections[c][1]) for c in ('red', 'green')}


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
