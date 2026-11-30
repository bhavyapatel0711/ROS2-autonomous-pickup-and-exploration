"""Live camera view with the three diagnostic panels from the original chase UI."""

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from erc_gazebo_sensors_py.cylinder_vision import find_cylinder


class OpenCVPreview(Node):
    def __init__(self):
        super().__init__('opencv_preview')
        self.bridge = CvBridge()
        self.window = 'frame'
        self.closing = False
        self.depth_image = None
        self.fx = None
        self.fy = None
        self.create_subscription(Image, '/camera/image', self.image_callback, 1)
        self.create_subscription(Image, '/camera/depth_image',
                                 self.depth_callback, 1)
        self.create_subscription(CameraInfo, '/camera/image/camera_info',
                                 self.camera_info_callback, 10)
        self.create_timer(0.05, self.pump_gui,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window, 620, 465)
        cv2.moveWindow(self.window, 905, 40)
        self.get_logger().info('OpenCV preview ready')

    def depth_callback(self, msg):
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().error(f'Depth conversion failed: {exc}')

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.fy = msg.k[4]

    def check_close(self):
        if self.closing:
            return True
        try:
            visible = cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) >= 1
        except cv2.error:
            visible = False
        if not visible:
            self.closing = True
            self.get_logger().info('OpenCV window closed')
            rclpy.try_shutdown()
            return True
        return False

    def pump_gui(self):
        if self.closing:
            return
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            self.closing = True
            rclpy.try_shutdown()
        else:
            self.check_close()

    def image_callback(self, msg):
        if self.check_close():
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Image conversion failed: {exc}')
            return

        mask, target = find_cylinder(frame, self.depth_image, self.fx, self.fy)
        mask_view = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        contour_view = mask_view.copy()
        crosshair_view = mask_view.copy()
        if target is not None:
            contour, center_x, center_y, _ = target
            cv2.drawContours(contour_view, [contour], -1, (0, 255, 0), 3)
            u = int(center_x)
            v = int(center_y)
            cv2.circle(contour_view, (u, v), 5, (0, 255, 0), -1)
            cv2.line(crosshair_view, (u, 0),
                     (u, frame.shape[0]), (0, 0, 255), 3)
            cv2.line(crosshair_view, (0, v),
                     (frame.shape[1], v), (0, 0, 255), 3)
        cv2.line(crosshair_view, (frame.shape[1] // 2, 0),
                 (frame.shape[1] // 2, frame.shape[0]), (255, 0, 0), 3)
        preview = frame.copy()
        for index, panel in enumerate((mask_view, contour_view, crosshair_view)):
            x = 40 + index * 200
            preview[10:130, x:x + 160] = cv2.resize(panel, (160, 120))
        label = 'Pickup cylinder' if target is not None else 'No pickup target (raw red mask above)'
        cv2.putText(preview, label, (15, frame.shape[0] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        cv2.imshow(self.window, preview)


def main(args=None):
    rclpy.init(args=args)
    node = OpenCVPreview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
