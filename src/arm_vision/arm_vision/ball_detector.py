from arm_vision.detection import CameraModel, detect_balls
import cv2
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class BallDetector(Node):

    def __init__(self):
        super().__init__('ball_detector')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('cam_x', 0.10)
        self.declare_parameter('cam_y', -0.12)
        self.declare_parameter('cam_z', 0.90)
        self.declare_parameter('hfov', 1.047)
        self.declare_parameter('ball_z', 0.02)

        self.frame_id = self.get_parameter('frame_id').value
        self.camera = None
        self.last_counts = None
        self.warned_encoding = False

        self.pub_red = self.create_publisher(PoseArray, '/vision/red_balls', 10)
        self.pub_green = self.create_publisher(PoseArray, '/vision/green_balls', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug_image', 10)
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image,
            qos_profile_sensor_data)
        self.get_logger().info('ball_detector started')

    def camera_for(self, width, height):
        if self.camera is None or self.camera.width != width or self.camera.height != height:
            self.camera = CameraModel(
                width, height,
                cam_x=self.get_parameter('cam_x').value,
                cam_y=self.get_parameter('cam_y').value,
                cam_z=self.get_parameter('cam_z').value,
                hfov=self.get_parameter('hfov').value,
                ball_z=self.get_parameter('ball_z').value)
        return self.camera

    def to_rgb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            if not self.warned_encoding:
                self.get_logger().warn(f'unsupported image encoding: {msg.encoding}')
                self.warned_encoding = True
            return None
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            img = img[:, :, ::-1]
        return np.ascontiguousarray(img)

    def on_image(self, msg):
        rgb = self.to_rgb(msg)
        if rgb is None:
            return
        camera = self.camera_for(msg.width, msg.height)
        balls = detect_balls(rgb)

        arrays = {'red': PoseArray(), 'green': PoseArray()}
        for array in arrays.values():
            array.header.stamp = msg.header.stamp
            array.header.frame_id = self.frame_id

        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for ball in balls:
            x, y, z = camera.pixel_to_world(ball['u'], ball['v'])
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.w = 1.0
            arrays[ball['color']].poses.append(pose)
            self.get_logger().debug(
                f"{ball['color']} ball at x={x:.3f} y={y:.3f} z={z:.3f} (area {ball['area']:.0f})")

            center = (int(round(ball['u'])), int(round(ball['v'])))
            cv2.drawContours(bgr, [ball['contour']], -1, (255, 255, 255), 2)
            cv2.circle(bgr, center, 3, (255, 255, 255), -1)
            cv2.putText(bgr, f'{x:.3f},{y:.3f}', (center[0] + 14, center[1] - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        self.pub_red.publish(arrays['red'])
        self.pub_green.publish(arrays['green'])

        out = Image()
        out.header = msg.header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = bgr.tobytes()
        self.pub_debug.publish(out)

        counts = (len(arrays['red'].poses), len(arrays['green'].poses))
        if counts != self.last_counts:
            self.get_logger().info(f'detected red={counts[0]} green={counts[1]}')
            self.last_counts = counts


def main(args=None):
    rclpy.init(args=args)
    node = BallDetector()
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
