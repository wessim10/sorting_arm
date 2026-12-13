from arm_task_manager.scene_objects import FRAME_ID, SCENE_OBJECTS
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


def make_box(name, size, center, frame_id=FRAME_ID):
    obj = CollisionObject()
    obj.id = name
    obj.header.frame_id = frame_id
    obj.pose.orientation.w = 1.0

    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [float(value) for value in size]

    pose = Pose()
    pose.position.x = float(center[0])
    pose.position.y = float(center[1])
    pose.position.z = float(center[2])
    pose.orientation.w = 1.0

    obj.primitives.append(box)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


class SceneSetup(Node):

    def __init__(self):
        super().__init__('scene_setup')
        self.client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def apply(self, timeout=60.0):
        self.get_logger().info('waiting for /apply_planning_scene (move_group)...')
        if not self.client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error('/apply_planning_scene not available: is move_group running?')
            return False

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [
            make_box(name, size, center) for name, size, center in SCENE_OBJECTS]

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if not future.done() or future.result() is None:
            self.get_logger().error('no answer from /apply_planning_scene')
            return False
        if not future.result().success:
            self.get_logger().error('move_group rejected the planning scene')
            return False

        names = ', '.join(name for name, _, _ in SCENE_OBJECTS)
        self.get_logger().info(f'added collision objects: {names}')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = SceneSetup()
    ok = False
    try:
        ok = node.apply()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
