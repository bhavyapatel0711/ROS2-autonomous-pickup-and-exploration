"""Coordinate Nav2 exploration and camera based cylinder chasing."""

import rclpy
from action_msgs.srv import CancelGoal
from rclpy.node import Node
from std_msgs.msg import Bool


class ExploreController(Node):
    def __init__(self):
        super().__init__('explore_controller')
        self.detected = False
        self.picking = False
        self.chase_enabled = False
        self.cancel_pending = False
        self.nav_cancelled = False
        self.explore_paused = False
        self.resume_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.chase_pub = self.create_publisher(Bool, '/chase/enable', 10)
        self.cancel_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.create_subscription(Bool, '/object_detected', self.detected_callback, 10)
        self.create_subscription(Bool, '/arm_controller/found_object',
                                 self.found_callback, 10)
        self.create_subscription(Bool, '/arm_controller/picked_object',
                                 self.picked_callback, 10)
        self.create_subscription(Bool, '/explore/paused',
                                 self.paused_callback, 10)
        self.create_timer(1.0, self.maintain_pause)

    def maintain_pause(self):
        if self.detected or self.picking:
            self.publish_state()

    def publish_state(self):
        self.resume_pub.publish(Bool(data=not (self.detected or self.picking)))
        self.chase_pub.publish(Bool(data=self.chase_enabled and not self.picking))
        if (self.detected and not self.picking and not self.chase_enabled
                and not self.nav_cancelled):
            self.cancel_navigation()

    def detected_callback(self, msg):
        if msg.data:
            if not self.detected and not self.picking:
                self.detected = True
                self.chase_enabled = False
                self.nav_cancelled = False
                self.publish_state()
                self.cancel_navigation()
        elif self.detected and not self.picking:
            self.detected = False
            self.chase_enabled = False
            self.nav_cancelled = False
            self.publish_state()

    def paused_callback(self, msg):
        self.explore_paused = msg.data
        self.maybe_enable_chase()

    def maybe_enable_chase(self):
        if (self.detected and not self.picking and self.nav_cancelled
                and self.explore_paused and not self.chase_enabled):
            self.chase_enabled = True
            self.publish_state()
            self.get_logger().info('Exploration paused and Nav2 canceled; chase enabled')

    def cancel_navigation(self):
        if self.cancel_pending:
            return
        if not self.cancel_client.service_is_ready():
            self.get_logger().warn('Nav2 cancel service unavailable; chase held')
            return
        self.cancel_pending = True
        future = self.cancel_client.call_async(CancelGoal.Request())
        future.add_done_callback(self.cancel_done)

    def cancel_done(self, future):
        self.cancel_pending = False
        try:
            response = future.result()
            if response.return_code != 0:
                self.get_logger().warn(
                    f'Nav2 cancel returned {response.return_code}; chase held')
                return
        except Exception as exc:
            self.get_logger().error(f'Nav2 cancellation failed: {exc}')
            return
        self.nav_cancelled = True
        self.maybe_enable_chase()

    def found_callback(self, msg):
        if msg.data:
            self.picking = True
            self.chase_enabled = False
            self.publish_state()

    def picked_callback(self, msg):
        if msg.data:
            self.picking = False
            self.detected = False
            self.chase_enabled = False
            self.nav_cancelled = False
            self.publish_state()
            self.get_logger().info('Pickup attempt completed; exploration resumed')


def main(args=None):
    rclpy.init(args=args)
    node = ExploreController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
