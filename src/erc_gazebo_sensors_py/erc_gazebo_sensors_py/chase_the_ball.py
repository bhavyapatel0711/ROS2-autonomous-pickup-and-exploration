"""Detect a red cylinder and chase it only while the coordinator grants control."""

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool

from erc_gazebo_sensors_py.cylinder_vision import find_cylinder


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.bridge = CvBridge()
        self.chase_enabled = False
        self.detected = False
        self.picking = False
        self.suppress_current = False
        self.missing_frames = 0
        self.chase_started_at = None
        self.min_area = 350
        self.target_surface_depth = 0.205
        self.depth_image = None
        self.fx = None
        self.fy = None
        self.create_subscription(Image, '/camera/image', self.image_callback, 1)
        self.create_subscription(Image, '/camera/depth_image', self.depth_callback, 1)
        self.create_subscription(CameraInfo, '/camera/image/camera_info',
                                 self.camera_info_callback, 10)
        self.create_subscription(Bool, '/chase/enable', self.enable_callback, 10)
        self.create_subscription(Bool, '/arm_controller/picked_object',
                                 self.picked_callback, 10)
        self.velocity_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.detected_pub = self.create_publisher(Bool, '/object_detected', 10)
        self.found_pub = self.create_publisher(Bool, '/arm_controller/found_object', 10)
        self.create_timer(0.5, self.repeat_detection)

    def repeat_detection(self):
        if self.detected and not self.chase_enabled and not self.picking:
            self.detected_pub.publish(Bool(data=True))

    def depth_callback(self, msg):
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().error(f'Depth conversion failed: {exc}')

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.fy = msg.k[4]

    def enable_callback(self, msg):
        if self.chase_enabled and not msg.data:
            # One explicit stop at handoff, then leave /cmd_vel to Nav2.
            self.velocity_pub.publish(Twist())
        self.chase_enabled = msg.data

    def picked_callback(self, msg):
        if msg.data:
            # Completion is an attempt result, not proof of a physical grasp.
            self.picking = False
            self.detected = False
            self.suppress_current = True
            self.missing_frames = 0
            self.chase_started_at = None

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Camera conversion failed: {exc}')
            return
        _, target = find_cylinder(frame, self.depth_image, self.fx, self.fy,
                                  tracking=self.detected)
        if target is None:
            self.missing_frames += 1
            if self.missing_frames >= 10:
                self.suppress_current = False
                if self.detected and not self.picking:
                    self.detected = False
                    self.detected_pub.publish(Bool(data=False))
            if self.chase_enabled:
                self.velocity_pub.publish(Twist())
            return

        self.missing_frames = 0
        if self.suppress_current or self.picking:
            return
        _, center_x, center_y, depth = target
        if not self.detected:
            self.detected = True
            self.chase_started_at = self.get_clock().now()
            self.detected_pub.publish(Bool(data=True))
            self.get_logger().info('Red cylinder detected; requesting Nav2 pause')
        if (self.chase_started_at is not None and
                (self.get_clock().now() - self.chase_started_at).nanoseconds > 60_000_000_000):
            self.velocity_pub.publish(Twist())
            self.detected = False
            self.chase_started_at = None
            self.suppress_current = True
            self.detected_pub.publish(Bool(data=False))
            self.get_logger().warn('Chase timed out; exploration resumed')
            return
        if not self.chase_enabled:
            return
        error = frame.shape[1] / 2 - center_x
        if (depth is not None and depth <= self.target_surface_depth
                and abs(error) <= 20):
            self.velocity_pub.publish(Twist())
            self.picking = True
            self.found_pub.publish(Bool(data=True))
            self.get_logger().info('Cylinder in pickup range; base stopped')
            return
        command = Twist()
        if abs(error) > 20:
            command.angular.z = 0.2 if error > 0 else -0.2
        elif depth is not None:
            command.linear.x = 0.12 if depth > self.target_surface_depth else 0.0
        self.velocity_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
